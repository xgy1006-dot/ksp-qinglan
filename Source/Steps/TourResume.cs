using System;
using System.Linq;
using System.Collections.Generic;

namespace QingLan.Transfers
{
    [KSPScenario(ScenarioCreationOptions.AddToAllGames,GameScenes.FLIGHT,GameScenes.SPACECENTER,GameScenes.TRACKSTATION)]
    public sealed class NavigationLog : ScenarioModule
    {
        internal static NavigationLog Current;
        readonly Dictionary<string,NavRecord> records=new Dictionary<string,NavRecord>();
        public override void OnLoad(ConfigNode node)
        {
            base.OnLoad(node);Current=this;records.Clear();
            foreach(ConfigNode n in node.GetNodes("COAST")){
                try{
                    var c=NavRecord.Unpack(string.Concat(n.GetValues("data")));
                    records[c.Vessel]=c;
                }catch(Exception ex){UnityEngine.Debug.LogWarning("[QLJ] 拒绝无效滑行断点 "+ex.Message);}
            }
        }
        public override void OnSave(ConfigNode node)
        {
            base.OnSave(node);
            foreach(var c in records.Values){
                var n=node.AddNode("COAST");string str=c.Pack();
                for(int i=0;i<str.Length;i+=480)n.AddValue("data",str.Substring(i,Math.Min(480,str.Length-i)));
            }
        }
        internal static NavRecord Find(Vessel v)
        {
            NavRecord c;
            return Current!=null&&v!=null&&Current.records.TryGetValue(v.id.ToString(),out c)?c:null;
        }
        internal static void Set(Vessel v,NavRecord c)
        {
            if(Current==null||v==null)return;
            string key=v.id.ToString();
            if(c==null)Current.records.Remove(key);else Current.records[key]=c;
        }
    }
    internal sealed partial class TransferArcStep
    {
        static bool SafeCoast(Phase p)
        {
            return p==Phase.Departure||p==Phase.Kick||p==Phase.Leaving||p==Phase.Transfer||
                   p==Phase.Approach||p==Phase.Flyby||p==Phase.Capture||p==Phase.MoonTransfer||
                   p==Phase.MoonApproach||p==Phase.MoonExit;
        }
        void Checkpoint()
        {
            NavigationLog.Set(Ship,null);
            if(Order!=null||!SafeCoast(Mode)||Burn!=null||Wake<=Now+6||NavigationLog.Current==null)return;
            State x=Search.At(Ship.orbit,Now);
            var c=new NavRecord{Vessel=Ship.id.ToString(),Body=Ship.mainBody.bodyName,Phase=Mode.ToString(),
                Control=control,Parts=count,Stage=Ship.currentStage,UT=Now,Wake=Wake,Deadline=deadline,Mass=Ship.GetTotalMass(),
                Leg=Leg,Course=course,Moon=satellite,Ascent=AscentDV,Used=Used,CentralMu=mu,LocalMu=Ship.mainBody.gravParameter,
                Split=departure!=null&&departure.Count>1,Pending=Mode==Phase.Kick?departure:null,Route=Route,Sas=sas,
                Gimbals=string.Join(",",Lease.Locks.Where(g=>g!=null).Select(g=>g.part.flightID.ToString()).ToArray()),

                Snapshot=new State(Rotate(x.R,true),Rotate(x.V,true))};
            if(c.Pending!=null&&c.Pending.Starts==null){
                c.Phase="Second";c.Second=Route.Depart+c.Pending.Burns[1].Start;c.Impulse=c.Pending.Burns[1].Impulse;
            }
            NavigationLog.Set(Ship,c);
        }
        void Resume(Vessel v,NavRecord c)
        {
            Ship=v;Route=c.Route;
            bodies=Array.ConvertAll(Route.Stops,s=>FlightGlobals.Bodies.First(b=>b.bodyName==s.Body.Name));
            home=bodies[0];centre=home.orbit.referenceBody;mu=centre.gravParameter;ValidateEnd();
            Check(v==FlightGlobals.ActiveVessel&&v.loaded&&!v.packed&&v.IsControllable&&TimeWarp.CurrentRateIndex==0&&
                !v.ActionGroups[KSPActionGroup.RCS]&&v.patchedConicSolver!=null&&v.patchedConicSolver.maneuverNodes.Count==0,
                "请回到 1 倍速，关闭 RCS，清空节点");
            State x=Search.At(v.orbit,Now);
            Check(c.Fits(v.id.ToString(),v.mainBody.bodyName,v.referenceTransformId,v.parts.Count,v.currentStage,
                v.GetTotalMass(),Now,new State(Rotate(x.R,true),Rotate(x.V,true))),"断点过期或飞船、轨道已变动");
            Check(Math.Abs(mu-c.CentralMu)<mu*1e-10&&Math.Abs(v.mainBody.gravParameter-c.LocalMu)<c.LocalMu*1e-10,"星系参数已变化");
            foreach(var p in Route.Stops.Concat(Route.Moons)){
                var body=FlightGlobals.Bodies.First(b=>b.bodyName==p.Body.Name);
                Check(Math.Abs(body.gravParameter-p.Body.Mu)<p.Body.Mu*1e-9&&
                      (Search.At(body.orbit,p.Entry).R-Move(p.Body.At(p.Entry).R)).Len<1000,"星历与断点不符");
            }
            Phase mode;
            Check(Enum.TryParse(c.Phase=="Second"?"Kick":c.Phase,out mode)&&SafeCoast(mode),"该阶段不支持续飞");
            if(mode==Phase.Kick){
                departure=c.Pending;
                Check(departure!=null&&Route.Depart+departure.Burns[departure.Index].Start>Now+40,"离轨断点无效或已过期");
            }
            if(mode==Phase.MoonTransfer||mode==Phase.MoonApproach||mode==Phase.MoonExit)
                Check(c.Moon<Route.Moons.Length,"卫星序列不完整");
            sas=c.Sas||v.ActionGroups[KSPActionGroup.SAS];control=c.Control;count=c.Parts;
            Leg=c.Leg;course=c.Course;satellite=c.Moon;Used=c.Used;AscentDV=c.Ascent;deadline=c.Deadline;

            EngageEngines();
            foreach(var g in Ship.FindPartModulesImplementing<ModuleGimbal>())
                if(c.Gimbals.Split(',').Contains(g.part.flightID.ToString()))Lease.Lock(g,true);
            if(mode==Phase.Departure){Prepare();return;}
            Wait(mode,c.Wake,"断点续飞 · "+(mode==Phase.Kick?KickName:c.Body));
        }
    }
}
