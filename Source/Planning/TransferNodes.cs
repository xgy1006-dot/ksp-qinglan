using System;
using System.Collections.Generic;

namespace QingLan.Transfers
{
    internal sealed class NodeSet
    {
        sealed class Record
        {
            public ManeuverNode Node;
            public Vector3d Dv;
            public double Time;
        }
        readonly List<Record> added=new List<Record>();
        PatchedConicSolver solver;
        internal double Error,RemainingSpeed,Height;
        internal double SecondUT,SecondDV;
        internal int Markers {get{return Math.Max(0,added.Count-2);}}
        internal Search Mission {get;private set;}
        internal Plan Route {get;private set;}
        internal Plan Preview {get;private set;}
        internal bool Intact {
            get{
                if(!Owned || solver==null || solver.maneuverNodes.Count!=added.Count)return false;
                for(int i=0;i<added.Count;i++){
                    Record r=added[i];
                    if(solver.maneuverNodes[i]!=r.Node || Math.Abs(r.Node.UT-r.Time)>.001 ||
                        (r.Node.DeltaV-r.Dv).magnitude>.0001)return false;
                }
                return true;
            }
        }
        internal bool Owned {get{return added.Count!=0;}}
        static void Check(bool ok,string msg){if(!ok)throw new InvalidOperationException(msg);}
        // All axes here are Orbit-native; do not swap y and z on just one of the vectors.
        internal static Vector3d Axes(Orbit o,State a,V3 dv)
        {
            V3 z=a.V.Unit,x=(a.R-z*a.R.Dot(z)).Unit,y=Search.Read(o.GetOrbitNormal()).Unit;
            return new Vector3d(x.Dot(dv),y.Dot(dv),z.Dot(dv));
        }
        Orbit Add(Orbit o,double time,V3 dv,bool marker=false)
        {
            State a=Search.At(o,time);
            Vector3d axes=Axes(o,a,dv);
            Check(TransferMath.Valid(axes.sqrMagnitude)&&(marker?axes.sqrMagnitude==0:axes.magnitude>.0001),"节点方向或速度无效");
            ManeuverNode n=solver.AddManeuverNode(time);
            Check(n!=null,"原版未接受节点");
            added.Add(new Record{Node=n,Dv=axes,Time=time});
            n.DeltaV=axes;
            solver.UpdateFlightPlan();
            Orbit after=n.nextPatch;
            Check(after!=null && after.referenceBody==o.referenceBody,"原版没有生成预期轨道段");
            State b=Search.At(after,time);
            Check((b.V-a.V-dv).Len<.05 && (b.R-a.R).Len<10,"原版节点回读与预期不符");
            return after;
        }
        internal int Undo(bool force=false)
        {
            int count=0;
            for(int i=added.Count-1;i>=0;i--){
                Record r=added[i];
                if(solver.maneuverNodes.Contains(r.Node) && (force ||
                    (Math.Abs(r.Node.UT-r.Time)<.001 && (r.Node.DeltaV-r.Dv).magnitude<.0001))){
                    r.Node.RemoveSelf();count++;
                }
                added.RemoveAt(i);
            }
            if(count!=0)solver.UpdateFlightPlan();
            return count;
        }
        static void Same(State saved,State now)
        {
            Check((saved.R-now.R).Len<30 && (saved.V-now.V).Len<.05,"轨道已改变，请重新计算");
        }
        internal void Create(Search s,Plan p)
        {
            Vessel v=FlightGlobals.ActiveVessel;
            Check((s.Kind!=Mode.Window || p.Patched) && s.Options.Contains(p),"此方案只供预览");
            Check(s.Current(v,FlightGlobals.fetch.VesselTarget),"载具或目标改变，请重新计算");
            Check(v.loaded&&!v.packed && v.IsControllable && TimeWarp.CurrentRateIndex==0,"请切回正常速度并确认本船可控");
            Check(GameVariables.Instance.UnlockedFlightPlanning(ScenarioUpgradeableFacilities.GetFacilityLevel(SpaceCenterFacility.MissionControl)) &&
                GameVariables.Instance.GetOrbitDisplayMode(ScenarioUpgradeableFacilities.GetFacilityLevel(SpaceCenterFacility.TrackingStation))==
                GameVariables.OrbitDisplayMode.PatchedConics,"需解锁任务控制中心和跟踪站的机动规划");
            Check(p.Depart-Planetarium.GetUniversalTime()>20 && Search.Covers(v.orbit,p.Depart),"出发临近或轨道段改变，请重算");
            p.Refresh();Same(p.Initial,Search.At(v.orbit,p.Depart));
            Plan preview=p;
            if(p.Patched){
                Plan fresh=s.Eject(p.WindowSeed,p.Depart);
                Check(fresh!=null && (fresh.Burn-p.Burn).Len<.5 && Math.Abs(fresh.Second-p.Second)<.5,
                    "离轨条件发生变化，请重新计算");
                p=fresh;
            }
            if(s.Kind==Mode.Vessel){
                Check(Search.Covers(s.Destination.orbit,p.Arrival),"目标轨道段已变");
                Same(p.Goal,Search.At(s.Destination.orbit,p.Arrival-p.Offset));
            }
            Check(!Owned && v.patchedConicSolver!=null && v.patchedConicSolver.maneuverNodes.Count==0,"请先处理已有机动节点");
            solver=v.patchedConicSolver;
            try{
                Orbit leg=Add(v.orbit,p.Depart,p.Burn);
                SecondUT=p.Arrival;
                if(p.Patched){
                    Check(leg.patchEndTransition==Orbit.PatchTransitionType.ESCAPE && leg.nextPatch!=null &&
                        leg.nextPatch.referenceBody==s.Centre,"原版未预测到预期离轨");
                    leg=leg.nextPatch;
                }
                if(s.Kind==Mode.Moon || p.Patched){
                    // Some stock FINAL patches only search the first revolution.
                    // Split the coast into sub-periods with exactly zero impulse.
                    for(int i=0;i<p.Leg.Turns && leg.patchEndTransition==Orbit.PatchTransitionType.FINAL;i++){
                        double span=p.Entry-leg.StartUT;
                        if(!(leg.period>0 && span>leg.period))break;
                        double split=leg.StartUT+span/Math.Ceiling(span/leg.period);
                        leg=Add(leg,split,new V3(),true);
                    }
                    Check(leg.patchEndTransition==Orbit.PatchTransitionType.ENCOUNTER && leg.nextPatch!=null &&
                        leg.nextPatch.referenceBody==s.Body,"原版未预测到预期目标遭遇");
                    leg=leg.nextPatch;
                    Check(Math.Abs(leg.PeA+s.Body.Radius-s.Radius)<500,"原版近地点与目标高度偏差过大");
                    double lo=leg.StartUT,hi=Math.Min(leg.EndUT,p.Arrival+600);
                    for(int i=0;i<48;i++){
                        double mid=(lo+hi)*.5;
                        State a=Search.At(leg,mid);
                        if(a.R.Dot(a.V)<0)lo=mid;else hi=mid;
                    }
                    SecondUT=(lo+hi)*.5;
                    Check(Math.Abs(SecondUT-p.Arrival)<300,"原版近地点时间偏差过大");
                }
                Check(Search.Covers(leg,SecondUT),"中途发生额外引力切换");
                State b=Search.At(leg,SecondUT);
                double mu=leg.referenceBody.gravParameter;
                V3 wanted=p.Goal.V;
                if(s.Kind!=Mode.Vessel)
                    wanted=b.R.Cross(b.V).Unit.Cross(b.R.Unit)*TransferMath.Circular(mu,b.R.Len);
                Error=(s.Kind==Mode.Moon || p.Patched)?Math.Abs(b.R.Len-s.Radius):(b.R-p.Goal.R).Len;
                Check(Error<(s.Kind==Mode.Moon || p.Patched?500:50),"原版转移终点偏差过大");
                SecondDV=(wanted-b.V).Len;
                Check(Math.Abs(SecondDV-p.Second)<2,"原版制动速度偏差过大");
                Orbit final=Add(leg,SecondUT,wanted-b.V);
                State end=Search.At(final,SecondUT);
                Height=end.R.Len-final.referenceBody.Radius;
                RemainingSpeed=(end.V-wanted).Len;
                Mission=s;Route=p;Preview=preview;
                Check(RemainingSpeed<.05 && final.PeA>final.referenceBody.atmosphereDepth &&
                    (s.Kind==Mode.Vessel || final.eccentricity<.0001),"制动后轨道校验失败");
            }catch{
                Undo(true);throw;
            }
        }
    }
}
