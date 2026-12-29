using System;
using System.Collections.Generic;

namespace QingLan.Transfers
{
    internal enum Mode { Radius, Vessel, Moon, Window }
    // Orbit vectors are expressed in the moving planetarium frame. Rotate saved
    // vectors by the frame change, including when entering or leaving rails warp.
    internal struct Frame
    {
        readonly double c,s;
        internal Frame(Vector3d origin){
            Vector3d right=Planetarium.right;
            c=origin.x*right.x+origin.z*right.z;
            s=origin.x*right.z-origin.z*right.x;
        }
        internal V3 Move(V3 v){return new V3(c*v.X-s*v.Y,s*v.X+c*v.Y,v.Z);}
        internal State Move(State v){return new State(Move(v.R),Move(v.V));}
    }
    internal sealed class Plan
    {
        internal double Depart,Arrival,First,Second,Miss,MinRadius,Offset,Entry,Pe,FlightEnd;
        internal State Initial,Goal;
        internal Arc Leg;
        internal Plan WindowSeed;
        Vector3d basis=Planetarium.right;
        internal void Refresh(){
            Frame f=new Frame(basis);
            Initial=f.Move(Initial);Goal=f.Move(Goal);
            Leg.Start=f.Move(Leg.Start);Leg.End=f.Move(Leg.End);Injection=f.Move(Injection);
            basis=Planetarium.right;
        }
        internal bool Patched;
        internal V3 Injection;
        internal V3 Burn {get{return (Patched?Injection:Leg.Start)-Initial.V;}}
        internal double Total {get{return First+Second;}}
        internal string Label;
        internal double Gap,RcsSeconds,RcsDelta;
    }

    // KSP state queries run on the Unity thread in short slices.
    internal sealed partial class Search
    {
        internal Vessel Source, Destination;
        internal CelestialBody Centre, Body, Home;
        internal Orbit From,To;
        internal Mode Kind;
        internal double Radius,Epoch,Progress;
        internal int Tested,Validated,MaxTurns;
        internal double RcsAccel;
        double[] gaps;
        internal string TargetName;
        internal readonly List<Plan> Options=new List<Plan>();
        readonly List<Arc> arcs=new List<Arc>();
        readonly Plan[] best=new Plan[3];
        readonly double[] weights={0,.18,.85};
        double start,window,scale,duration,minDuration,maxDuration,floor,ceiling;
        int steps;
        internal static V3 Read(Vector3d v){return new V3(v.x,v.y,v.z);}
        internal static Vector3d Write(V3 v){return new Vector3d(v.X,v.Y,v.Z);}
        internal static State At(Orbit o,double t){
            return new State(Read(o.getRelativePositionAtUT(t)),Read(o.getOrbitalVelocityAtUT(t)));
        }
        internal static bool Covers(Orbit o,double t)
        {
            return o!=null && (o.patchEndTransition==Orbit.PatchTransitionType.FINAL ||
                (o.patchEndTransition==Orbit.PatchTransitionType.INITIAL && o.nextPatch==null) || t<o.EndUT-.01);
        }
        internal static double SafeRadius(CelestialBody b){
            return b.Radius+Math.Max(b.atmosphereDepth+1000,10000);
        }
        static void Require(bool ok,string reason){if(!ok)throw new ArgumentException(reason);}
        static bool Bound(Orbit o){
            return o!=null && o.eccentricity>=0 && o.eccentricity<1 && o.period>0 && TransferMath.Valid(o.period);
        }
        internal Search(Vessel source,ITargetable target,double altitudeKm,double lead,int turns,int horizon)
        {
            Require(source!=null && source.orbit!=null,"没有可用的本船轨道");
            Source=source;Home=Centre=source.mainBody;From=source.orbit;
            Epoch=Planetarium.GetUniversalTime();
            Require(Bound(From) && From.referenceBody==Home && source.situation==Vessel.Situations.ORBITING,
                "请在稳定的椭圆或圆形轨道使用");
            Require(From.PeA>Home.atmosphereDepth,"本船轨道进入大气或地表");
            Require(lead>=30 && lead<=1e9 && turns>=0 && turns<=2 && horizon>=0 &&
                    altitudeKm>0 && altitudeKm<1e10,"规划参数超出范围");
            start=Epoch+lead;MaxTurns=turns;
            Require(Covers(From,start),"计划出发前将切换轨道段");
            if(target==null){
                Kind=Mode.Radius;
                Radius=Home.Radius+altitudeKm*1000;
                TargetName=Home.bodyName+"  "+altitudeKm.ToString("0")+" km";
                Require(Radius>=SafeRadius(Home) && Radius<Home.sphereOfInfluence,"目标高度越过安全下限或引力范围");
            }else{
                Body=target as CelestialBody;
                if(Body!=null){
                    Require(Body!=Home && Body.orbit!=null,"请选择环绕当前天体的卫星或邻近行星");
                    TargetName=Body.bodyName;To=Body.orbit;
                    Radius=Body.Radius+altitudeKm*1000;
                    Require(Radius>=SafeRadius(Body)&&Radius<Body.sphereOfInfluence*.75,"捕获高度过低或过高");
                    if(To.referenceBody==Home)Kind=Mode.Moon;
                    else{
                        Require(Home.orbit!=null && Home.orbit.referenceBody==To.referenceBody,"只支持同一中心天体或同级行星");
                        Kind=Mode.Window;From=Home.orbit;Centre=From.referenceBody;
                    }
                }else{
                    Destination=target.GetVessel();
                    Require(Destination!=null && Destination!=Source,"请选择另一艘飞船或空间站");
                    TargetName=Destination.vesselName;To=Destination.orbit;
                    Require(To!=null && To.referenceBody==Centre && Destination.situation==Vessel.Situations.ORBITING,
                        "目标飞船须在同一引力范围内稳定绕行");
                    Require(To.PeA>Centre.atmosphereDepth,"目标轨道进入大气或地表");
                    Kind=Mode.Vessel;
                    RcsAccel=VesselAnalysis.Estimate(source);
                    double minimum=RendezvousGuard.Handover(RcsAccel,Destination.loaded&&!Destination.packed?Destination.angularVelocity.magnitude:0);
                    gaps=RcsAccel<.015?new[]{minimum}:new[]{minimum,.5*(minimum+1200),1200};
                }
                Require(Bound(From)&&Bound(To),"只支持有界的出发和目标轨道");
                double syn=1/Math.Abs(1/From.period-1/To.period);
                double rotations=horizon==0?Math.Min(16,Math.Max(1.15,syn/From.period*1.08)):horizon;
                if(Kind==Mode.Window && horizon==0)rotations=Math.Min(5,rotations);
                window=rotations*From.period;
                steps=Math.Min(384,Math.Max(48,(int)Math.Ceiling(rotations*30)));
                duration=.5*TransferMath.Period(Centre.gravParameter,.5*(From.semiMajorAxis+To.semiMajorAxis));
                minDuration=.16*duration;
                maxDuration=(1.9+2*MaxTurns)*duration;
                scale=TransferMath.Circular(Centre.gravParameter,From.semiMajorAxis);
            }
            floor=SafeRadius(Centre);
            ceiling=Centre.sphereOfInfluence;
            if(!(ceiling>0))ceiling=double.PositiveInfinity;
        }
        internal double Span { get {return window;} }
        internal string ModeName {
            get {return new[]{"变轨圆化","目标伴飞","卫星捕获","行星窗口"}[(int)Kind];}
        }
        internal bool Current(Vessel v,ITargetable target)
        {
            if(v==null||v!=Source||v.mainBody!=Home||v.orbit==null||v.situation!=Vessel.Situations.ORBITING)return false;
            if(Kind==Mode.Radius)return true;
            if(Kind==Mode.Vessel)return Destination!=null && target!=null && target.GetVessel()==Destination &&
                Destination.mainBody==Home && Destination.situation==Vessel.Situations.ORBITING;
            return Body!=null && (target as CelestialBody)==Body;
        }
        double Score(Plan p,int id)
        {
            return p==null?double.PositiveInfinity:p.Total+p.RcsDelta+weights[id]*scale*(p.Arrival-start+p.RcsSeconds)/(duration+window);
        }
        void Consider(double t,double dt,int id)
        {
            if(t<start || t>start+window || dt<minDuration || dt>maxDuration)return;
            double end=t+dt;
            if(Kind!=Mode.Window && !Covers(From,t))return;
            if(Kind==Mode.Vessel && !Covers(To,end))return;
            State a=At(From,t),b=At(To,end);
            if(Kind==Mode.Vessel){
                foreach(double distance in gaps){
                    ConsiderGap(a,b,t,dt,id,distance);
                    ConsiderGap(a,b,t,dt,id,-distance);
                }
            }else ConsiderGap(a,b,t,dt,id,0);
        }
        void ConsiderGap(State a,State b,double t,double dt,int id,double distance){
            double end=t+dt;
            double lag=0;
            if(Kind==Mode.Vessel){
                lag=distance/b.V.Len;
                if(!(Math.Abs(lag)<dt&&Covers(To,end-lag)))return;
                distance=Math.Abs(distance);
                b=At(To,end-lag);
            }
            TransferMath.Solve(Centre.gravParameter,a.R,b.R,a.R.Cross(a.V),dt,MaxTurns,arcs);
            foreach(Arc arc in arcs){
                Tested++;
                if(arc.MinR<floor || arc.MaxR>=ceiling)continue;
                double dv1=(arc.Start-a.V).Len,dv2=(b.V-arc.End).Len;
                if(Kind==Mode.Window)
                    dv1=TransferMath.ExcessBurn(Home.gravParameter,Source.orbit.semiMajorAxis,dv1);
                if(Body!=null)dv2=TransferMath.ExcessBurn(Body.gravParameter,Radius,dv2);
                if(!TransferMath.Valid(dv1+dv2)||dv1<.01||dv2<.001)continue;
                double rcs=0,rcsDelta=0;
                if(Kind==Mode.Vessel&&RcsAccel>=.015){
                    var target=At(To,end);
                    double relative=(b.V-target.V).Len;
                    double accel=.55*RcsAccel-(2*Centre.gravParameter/Math.Pow(b.R.Len,3))*distance;
                    if(!(accel>0&&relative<8&&relative*relative<2*accel*(distance-RendezvousGuard.Limit)))continue;
                    double peak=Math.Min(7,Math.Sqrt(distance*accel));
                    rcs=relative/accel+distance/peak+peak/accel;
                    rcsDelta=relative+2*peak;
                }
                Validated++;
                bool cleared=false;
                for(int j=0;j<3;j++){
                    if(id>=0 && j!=id)continue;
                    double cost=dv1+dv2+rcsDelta+weights[j]*scale*(end-start+rcs)/(duration+window);
                    if(cost>=Score(best[j],j))continue;
                    if(!cleared){
                        if(Kind==Mode.Vessel&&!RendezvousGuard.Clear(new State(a.R,arc.Start),At(To,t),Centre.gravParameter,dt,floor))break;
                        cleared=true;
                    }
                    best[j]=new Plan{Depart=t,Arrival=end,FlightEnd=end,First=dv1,Second=dv2,Leg=arc,
                        Goal=b,Initial=a,MinRadius=arc.MinR,Offset=lag,Gap=distance,RcsSeconds=rcs,RcsDelta=rcsDelta};
                }
            }
        }
        void RadiusPlan(double ut,string name)
        {
            if(!Covers(From,ut))return;
            State a=At(From,ut);Arc arc;double dt;
            if(!TransferMath.ToRadius(Centre.gravParameter,a,Radius,out arc,out dt)||
                arc.MinR<floor || arc.MaxR>=ceiling)return;
            V3 r=a.R.Unit*(-Radius),v=arc.End.Unit*TransferMath.Circular(Centre.gravParameter,Radius);
            var p=new Plan{Label=name,Initial=a,Goal=new State(r,v),Depart=ut,Arrival=ut+dt,FlightEnd=ut+dt,
                First=(arc.Start-a.V).Len,Second=(v-arc.End).Len,Leg=arc,MinRadius=arc.MinR};
            if(p.First<.01 || p.Second<.001 || !Check(p))return;
            Options.Add(p);
        }
        internal Orbit Propagate(Plan p)
        {
            Orbit o=new Orbit();
            o.UpdateFromStateVectors(Write(p.Initial.R),Write(p.Leg.Start),Centre,p.Depart);
            return o;
        }
        bool Check(Plan p)
        {
            p.Refresh();
            State s=At(Propagate(p),p.FlightEnd);
            p.Miss=(s.R-p.Goal.R).Len;
            return p.Miss<Math.Max(1,p.Goal.R.Len*2e-8) && (s.V-p.Leg.End).Len<.03;
        }
        // Move the arrival aim point across the incoming asymptote, then solve entry at the SOI.
        bool Aim(Plan seed,double impact,out Plan aimed)
        {
            aimed=null;
            V3 incoming=seed.Leg.End-seed.Goal.V;
            V3 radial=incoming.Cross(seed.Goal.R.Cross(seed.Goal.V));
            if(!(radial.Len>0))return false;
            V3 end=seed.Goal.R+radial.Unit*impact;
            TransferMath.Solve(Centre.gravParameter,seed.Initial.R,end,seed.Initial.R.Cross(seed.Initial.V),
                seed.FlightEnd-seed.Depart,MaxTurns,arcs);
            Arc arc=new Arc();double diff=double.MaxValue;
            foreach(Arc a in arcs){
                if(a.Turns!=seed.Leg.Turns||a.MinR<floor||a.MaxR>=ceiling)continue;
                double score=(a.Start-seed.Leg.Start).Len;
                if(score<diff){diff=score;arc=a;}
            }
            if(diff==double.MaxValue)return false;
            Plan p=new Plan{Initial=seed.Initial,Depart=seed.Depart,FlightEnd=seed.FlightEnd,Leg=arc,
                First=(arc.Start-seed.Initial.V).Len,MinRadius=arc.MinR,Goal=new State(end,arc.End)};
            Orbit path=Propagate(p);
            double soi=Body.sphereOfInfluence;
            double hi=p.FlightEnd,step=soi/Math.Max(1,incoming.Len)*.6,lo=Math.Max(p.Depart,hi-step);
            while(lo>p.Depart && (At(path,lo).R-At(To,lo).R).Len<soi){
                step*=2;lo=Math.Max(p.Depart,hi-step);
            }
            if(!(impact*impact<soi*soi && (At(path,lo).R-At(To,lo).R).Len>soi))return false;
            for(int k=0;k<48;k++){
                double mid=(lo+hi)/2;
                if((At(path,mid).R-At(To,mid).R).Len>soi)lo=mid;else hi=mid;
            }
            State at=At(path,hi),moon=At(To,hi);
            V3 r=at.R-moon.R,v=at.V-moon.V;
            double mu=Body.gravParameter;
            if(!(r.Dot(v)<0))return false;
            double h=r.Cross(v).Len,energy=v.Dot(v)/2-mu/r.Len;
            double e=Math.Sqrt(1+2*energy*h*h/(mu*mu));
            double rp=h*h/(mu*(1+e));
            if(!(rp>0&&e>1.000001))return false;
            double aMag=mu/(2*energy),cosh=(r.Len/aMag+1)/e;
            double sinh=Math.Sqrt(Math.Max(0,cosh*cosh-1));
            double flight=(e*sinh-Math.Log(cosh+sinh))*Math.Sqrt(aMag*aMag*aMag/mu);
            p.Pe=rp;p.Entry=hi;p.Arrival=hi+flight;p.Second=h/rp-TransferMath.Circular(mu,rp);
            if(!TransferMath.Valid(p.Arrival+p.Second))return false;
            aimed=p;return true;
        }
        Plan Capture(Plan seed)
        {
            seed.Refresh();
            double speed=(seed.Leg.End-seed.Goal.V).Len;
            double estimate=Math.Sqrt(Radius*Radius+2*Body.gravParameter*Radius/(speed*speed));
            for(int pass=0;pass<4;pass++){
                double low=0,high=Body.sphereOfInfluence*.97;
                if(pass<2)high=Math.Min(high,estimate*2);
                for(int i=0;i<35;i++){
                    double impact=.5*(low+high);
                    Plan p;
                    if(!Aim(seed,(pass%2==0?1:-1)*impact,out p))break;
                    if(Math.Abs(p.Pe-Radius)<2 && p.Pe>=SafeRadius(Body)-2)return p;
                    if(p.Pe>Radius)high=impact;else low=impact;
                }
            }
            return null;
        }
        internal IEnumerable<int> Run()
        {
            Options.Clear();
            if(Kind==Mode.Radius){
                RadiusPlan(start,"按提前量");
                double pe=Epoch+From.timeToPe,ap=Epoch+From.timeToAp;
                if(pe<start)pe+=Math.Ceiling((start-pe)/From.period)*From.period;
                if(ap<start)ap+=Math.Ceiling((start-ap)/From.period)*From.period;
                if(From.eccentricity>1e-6){
                    if(TransferMath.Valid(pe))RadiusPlan(pe,"近地点出发");
                    if(TransferMath.Valid(ap))RadiusPlan(ap,"远地点出发");
                }
                Options.Sort((a,b)=>a.Total.CompareTo(b.Total));Progress=1;yield break;
            }
            int cols=32+MaxTurns*18;
            for(int i=0;i<=steps;i++){
                double t=start+window*i/steps;
                for(int j=0;j<=cols;j++){
                    double dt=minDuration+(maxDuration-minDuration)*j/cols;
                    Consider(t,dt,-1);
                    if(j%4==0)yield return 0;
                }
                Consider(t,duration,-1);
                Progress=.8*(i+1)/(steps+1);
            }
            for(int k=0;k<3;k++){
                if(best[k]==null)continue;
                double dx=window/steps,dy=(maxDuration-minDuration)/cols;
                for(int j=0;j<15;j++){
                    Plan p=best[k];
                    for(int i=-1;i<=1;i++)for(int m=-1;m<=1;m++){
                        if(i!=0 || m!=0)Consider(p.Depart+i*dx,p.FlightEnd-p.Depart+m*dy,k);
                    }
                    dx*=.62;dy*=.62;
                    Progress=.8+.19*(15*k+j+1)/45;
                    yield return 0;
                }
                Plan plan=best[k];
                if(Kind==Mode.Moon)plan=Capture(plan);
                if(plan==null||!Check(plan))continue;
                if(Kind==Mode.Window){
                    yield return 0;
                    Plan refined=Eject(plan);
                    // Near opposition an extremely narrow minimum may not admit a
                    // matched exit from the actual parking orbit. Probe both sides.
                    if(refined==null){
                        for(int axis=0;axis<2;axis++)foreach(double shift in new[]{-.002,.002,-.008,.008,-.02,.02}){
                            yield return 0;
                            best[k]=null;
                            Consider(plan.Depart+(axis==0?0:From.period*shift),
                                (plan.FlightEnd-plan.Depart)*(axis==0?1+shift:1),k);
                            Plan neighbor=best[k];best[k]=plan;
                            if(neighbor==null || neighbor.Total>plan.Total*1.1 || !Check(neighbor))continue;
                            Plan other=Eject(neighbor);
                            if(other!=null && other.Total<plan.Total*1.15 && Score(other,k)<Score(refined,k))refined=other;
                        }
                    }
                    if(refined!=null)plan=refined;
                }
                if(Options.Exists(p=>Math.Abs(p.Depart-plan.Depart)<1 && Math.Abs(p.Arrival-plan.Arrival)<1))continue;
                plan.Label=new[]{"省燃料","均衡","偏快"}[k];Options.Add(plan);
                yield return 0;
            }
            Progress=1;
        }
    }
}
