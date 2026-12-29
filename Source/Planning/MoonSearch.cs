using System;
using System.Collections.Generic;
namespace QingLan.Transfers
{
    // SI, absolute UT, one inertial frame. Upstream costs stop BEFORE the Jool burn.
    internal sealed class MoonPlan
    {
        internal string Kind;
        internal double HoldAp,Prep,Depart,Entry,Arrival,Angle,Error,MinR,MaxR;
        internal State From,In,AtPeri;
        internal V3 Injection,Brake;
        internal MoonStart Start;
        // Informational only. Never count a reference trajectory as an executable plan.
        internal double ReferenceTotal;
        internal double Total {get{return Start.Paid+Prep+Injection.Len+Brake.Len;}}
    }
    internal sealed class MoonStart
    {
        internal State At;
        internal double UT,Paid;
        internal Tour Route {get;set;}
        internal double AirPe {get;set;}
        internal double LiftUT {get;set;}
        internal double LiftDV {get;set;}
        internal State Incoming {get;set;}
        internal double InUT {get;set;}
        internal string Label;
        internal MoonStart ReferenceExit;
        // The incoming hyperbola, or the first safe periapsis after lifting out of air.
        internal static MoonStart Peri(State x,double ut,double paid,string label){
            return new MoonStart{At=x,UT=ut,Paid=paid,Label=label};
        }
        // Satellite-assisted variants retain the same solar tour until the last
        // departure. Do not compare a different launch or an unrelated solar leg.
        internal static MoonStart[] Arrivals(Tour chosen,List<Tour> candidates,bool variants)
        {
            var list=new List<MoonStart>{FromTour(chosen)};
            if(!variants)return list.ToArray();
            int n=chosen.Legs.Length;
            var tags=new HashSet<string>{list[0].Label};
            foreach(var r in candidates){
                if(r==chosen||r.Legs.Length!=n||Math.Abs(r.Depart-chosen.Depart)>.01||
                   Math.Abs(r.Stops[n].Radius-chosen.Stops[n].Radius)>1)continue;
                var a=r.Stops[n-1];var b=chosen.Stops[n-1];
                if(a.Body.Name!=b.Body.Name||Math.Abs(a.Exit-b.Exit)>.01||
                   (a.Out.R-b.Out.R).Len>1||(a.Out.V-b.Out.V).Len>.001)continue;
                var variant=FromTour(r);
                if(tags.Add(variant.Label))list.Add(variant);
                if(list.Count>=6)break;
            }
            return list.ToArray();
        }
        internal static MoonStart FromTour(Tour route)
        {
            var end=route.Stops[route.Stops.Length-1];
            State s=end.In;double t=end.Entry;
            if(route.Moons.Length!=0){
                var last=route.Moons[route.Moons.Length-1];
                t=last.Exit;State moon=last.Body.At(t);
                s=new State(moon.R+last.Out.R,moon.V+last.Out.V);
            }
            var a=new CoastArc(s,end.Body.Mu);
            if(!(a.Time<0&&Math.Abs(t-a.Time-end.Peri)<1&&Math.Abs(a.Peri-end.Radius)<2))
                throw new ArgumentException("Jool 来向未能衔接近点");
            var first=Peri(a.At(-a.Time),t-a.Time,route.First+route.Trim,route.Moons.Length==0?"动力":string.Join("→",Array.ConvertAll(route.Moons,m=>m.Body.Name))+" 借力");
            first.Route=route;
            // Assisted paths have already gone through AssistSearch.Clear at each SOI.
            if(route.Moons.Length==0){first.Incoming=s;first.InUT=t;}
            return first;
        }
        internal static MoonStart FromExit(State x,double ut,double paid,double mu,double park,double limit,string label)
        {
            var a=new CoastArc(x,mu);
            double dt=.5*a.Period-a.Time;
            if(!(a.Energy<0&&a.Time>=0&&dt>60&&dt<a.Period&&x.R.Len<limit))
                throw new ArgumentException("需要出气后飞向远点的椭圆轨道");
            var ap=a.At(dt);
            if(!(ap.R.Len>park+100&&ap.R.Len<limit))throw new ArgumentException("远点不足或跨入卫星区");
            var dv=EntryMath.AtApsis(ap,mu,park);
            var lift=new CoastArc(new State(ap.R,ap.V+dv),mu);
            double half=.5*lift.Period;
            var start=Peri(lift.At(half),ut+dt+half,paid+dv.Len,label);
            start.LiftUT=ut+dt;start.LiftDV=dv.Len;return start;
        }
    }

    internal sealed class MoonSearch
    {
        readonly double mu,floor,soi,goal,edge,cutoff;
        readonly World target;
        readonly World[] moons;
        readonly MoonStart[] starts;
        readonly List<Arc> arcs=new List<Arc>();
        internal readonly List<MoonPlan> Best=new List<MoonPlan>();
        internal volatile bool Cancel=false,Done;
        internal volatile int Progress;
        internal string Error,AirNote;
        internal Func<MoonStart> Air {get;set;}
        internal double Limit {get{return edge;}}
        internal MoonSearch(double gm,double safe,double sphere,World[] bodies,World moon,double height,
                            double latest,params MoonStart[] arrivals)
        {
            mu=gm;floor=safe;soi=sphere;moons=bodies;target=moon;cutoff=latest;starts=arrivals;
            if(!(gm>0&&safe>0&&sphere>safe&&moon!=null&&bodies!=null&&Array.IndexOf(bodies,moon)>=0&&
                 arrivals!=null&&arrivals.Length>0&&latest>0))throw new ArgumentException("卫星或来向无效");
            goal=moon.Radius+height;
            if(!(goal>=moon.Safe&&goal<.45*moon.Soi))throw new ArgumentException("卫星目标高度不安全或超出范围");
            edge=soi*.95;
            foreach(var m in moons){
                State x=m.At(m.Epoch);
                edge=Math.Min(edge,new CoastArc(x,mu).Peri-m.Soi-500000);
            }
        }
        // Use the same one-pass +/-30% corridor as the QL-J5A controller.
        // Keep the nominal exit for ranking, fuel gates and execution.
        internal MoonStart AirStart(EntryMath model,State approach,double ut,double paid,double radius,double top,double park,Tour referenceRoute=null)
        {
            var plan=model.CircularPlan(edge,.30);
            var pass=plan.Nominal;
            var aimed=new State(approach.R,approach.V+model.Aim(pass.Pe));
            var orbit=new CoastArc(aimed,mu);
            double dt=-orbit.Time-orbit.AtRadius(radius+top);
            if(!(dt>300&&plan.AeroAim<30&&pass.Duration>0&&ApproachClear(aimed,ut,orbit)))
                throw new InvalidOperationException("入气前存在卫星遭遇或改瞄余量不足");
            var result=MoonStart.FromExit(pass.Exit,ut+dt+pass.Duration,paid+plan.AeroAim,mu,park,edge,"气捕");
            result.AirPe=pass.Pe;
            // QL-J5A first pass only. The effective factor fitted in Records/VallLive/Probe.cs
            // includes model bias and targeting dispersion, not a new stock drag coefficient.
            if(referenceRoute!=null&&MatchesReference(approach,mu,radius,top,park,pass,paid)){
                try{
                    var alt=model.Predict(pass.Pe,.92261);
                    if(alt.Outcome==EntryOutcome.Captured&&alt.Duration>0&&alt.Ap+radius<edge&&alt.Ap+radius>park+100){
                        double departure=J5Departure(referenceRoute);
                        if(departure>0)result.ReferenceExit=MoonStart.FromExit(alt.Exit,ut+dt+alt.Duration,
                            departure+referenceRoute.Trim+plan.AeroAim,mu,park,edge,"实飞参考");
                    }
                }catch(ArgumentException){ /* Skip a physically invalid reference. */ }
                catch(InvalidOperationException){ /* No reference solution. */ }
            }
            return result;
        }
        // The precise parking orbit is unknown before launch. Sample phase around
        // the nominal first kick and use the median feasible departure cost.
        internal static double J5Departure(Tour route)
        {
            var h=route.Stops[0];
            if(h.Body.Name!="Kerbin"||Math.Abs(h.Radius-690000)>1||route.Moons.Length!=0)return 0;
            var engine=new Power{Mass=48.13,Thrust=250,Isp=350};
            double gm=h.Body.Mu,r=h.Radius,lead=route.SplitLead(),period=TransferMath.Period(gm,r);
            if(!TransferMath.Valid(lead))return 0;
            var start=DeparturePlan.Circular(route);
            var costs=new List<double>();
            for(int i=-2;i<=2;i++){
                string why;
                var burns=DeparturePlan.Find(route,engine,start,-lead+i*period/5,-lead-1.6*period-205,false,null,out why);
                if(burns!=null)costs.Add(burns.Cost);
            }
            costs.Sort();
            if(costs.Count<3)return 0;
            return .5*(costs[(costs.Count-1)/2]+costs[costs.Count/2]);
        }
        internal static bool MatchesReference(State x,double gm,double radius,double top,double park,EntryPass pass,double paid)
        {
            double energy=x.V.Dot(x.V)-2*gm/x.R.Len;
            return Math.Abs(radius-6000000)<1&&Math.Abs(top-200000)<1&&Math.Abs(park-6250000)<1&&
                Math.Abs(gm/282528004209995.25-1)<1e-6&&Math.Abs(energy-4323330)<50000&&
                x.R.Cross(x.V).Unit.Z>.998&&Math.Abs(paid-1491.6)<20&&
                Math.Abs(pass.Pe-166465)<150&&Math.Abs(pass.Ap-5029667)<50000;
        }
        bool ApproachClear(State x,double t,CoastArc a)
        {
            if(x.R.Len<=edge)return true;
            double dt=-a.Time-a.AtRadius(edge);
            return Clear(x,t,dt,null,edge);
        }
        // No unplanned SOI transitions. Relative speed is bounded by vis-viva
        // on this arc plus the moon's periapsis speed, including the last step.
        internal bool Clear(State x,double ut,double duration,World expected,double minR)
        {
            var orbit=new CoastArc(x,mu);
            if(!(duration>0&&duration<1e8&&minR>=floor-1))return false;
            foreach(var m in moons){
                var path=new CoastArc(m.At(m.Epoch),mu);
                double maxSpeed=Math.Sqrt(orbit.Energy+2*mu/minR)+Math.Sqrt(path.Energy+2*mu/path.Peri);
                double bound=m.Soi*(m==expected?1:1.01);
                for(double t=0;t<duration;){
                    if(Cancel)return false;
                    var p=orbit.At(t);var b=m.At(ut+t);
                    V3 r=p.R-b.R;
                    double margin=r.Len-bound;
                    if(!(margin>0&&maxSpeed>0))return false;
                    double step=.85*margin/maxSpeed;
                    if(m==expected&&duration-t<2){
                        // At the intended inward crossing the distance tends to zero.
                        // Bound relative acceleration to guarantee monotone approach.
                        double seconds=duration-t;
                        double acc=mu/(minR*minR)+mu/(path.Peri*path.Peri);
                        if(r.Unit.Dot(p.V-b.V)<-seconds*(acc+maxSpeed*maxSpeed/bound))break;
                    }
                    if(!(step>.000001))return false;
                    t+=step;
                }
            }
            return true;
        }
        sealed class OrbitChoice
        {
            internal MoonStart Start;
            internal double Cost,Span,Period,Ap;
            internal CoastArc Orbit;
            internal string Kind;
            internal bool Fixed;
            internal State From(double wait){return Fixed?Start.At:Orbit.At(wait);}
        }
        sealed class Guess
        {
            internal OrbitChoice Path;
            internal double Wait,Time,Cost;
        }
        // Iterate the SOI contact point with Lambert's actual terminal velocity.
        // Never use a trajectory through the centre of a moon as a costed solution.
        MoonPlan Patch(OrbitChoice path,double wait,double dt,double az,bool check)
        {
            double depart=path.Start.UT+wait,t=depart+dt;
            if(!path.Fixed&&path.Cost>.001&&wait<240)return null;
            if(!(wait>=0&&wait<=path.Span&&dt>100&&t<cutoff))return null;
            State s=path.From(wait),m=target.At(t);
            V3 pole=s.R.Cross(s.V),offset=new V3();
            for(int k=0;k<36&&!Cancel;k++){
                TransferMath.Solve(mu,s.R,m.R+offset,pole,dt,0,arcs);
                Arc leg=new Arc();double dv=double.PositiveInfinity;
                foreach(var a in arcs){
                    double val=(a.Start-s.V).Len;
                    if(val<dv){leg=a;dv=val;}
                }
                if(!(dv<15000))return null;
                V3 v=leg.End-m.V;
                if(!(v.Dot(v)>2*target.Mu/target.Soi+1))return null;
                State hit=AssistSearch.AimMoon(target,v,goal,az);
                double gap=(hit.R-offset).Len;
                if(gap<.025){
                    if(!(leg.MinR>=floor&&leg.MaxR<soi&&hit.R.Dot(v)<0))return null;
                    var local=new CoastArc(new State(offset,v),target.Mu);
                    if(!(local.Time<0&&t-local.Time<cutoff&&Math.Abs(local.Peri-goal)<.2))return null;
                    State pe=local.At(-local.Time);
                    var injection=leg.Start-s.V;
                    var brake=pe.V.Unit*(TransferMath.Circular(target.Mu,pe.R.Len)-pe.V.Len);
                    var launch=new State(s.R,leg.Start);
                    var actual=new CoastArc(launch,mu).At(dt);
                    double err=(actual.R-m.R-offset).Len;
                    if(!(err<.1&&(actual.V-leg.End).Len<.0001&&TransferMath.Valid(brake.Len)))return null;
                    if(check&&!Clear(launch,depart,dt,target,leg.MinR))return null;
                    return new MoonPlan{Kind=path.Kind,HoldAp=path.Ap,Start=path.Start,Prep=path.Cost,From=s,Depart=depart,
                        Injection=injection,Entry=t,In=new State(offset,v),Arrival=t-local.Time,AtPeri=pe,Brake=brake,
                        Error=err,Angle=az,MinR=leg.MinR,MaxR=leg.MaxR};
                }
                if(!(gap>=0))return null;
                offset=k==0?hit.R:offset*.17+hit.R*.83;
            }
            return null;
        }
        void Grid(OrbitChoice p,int count,List<Guess> seeds)
        {
            var s=p.Start;
            for(int i=0;i<=count&&!Cancel;i++){
                double w=count==0?0:p.Span*i/count;
                if(!p.Fixed&&p.Cost>.001&&w<240)continue;
                State x=p.From(w);
                double half=.5*TransferMath.Period(mu,(x.R.Len+target.A)*.5);
                Guess winner=null;
                for(int j=0;j<=22;j++){
                    double dt=half*(.38+.05*j),t=s.UT+w+dt;
                    if(t>=cutoff)continue;
                    var m=target.At(t);
                    TransferMath.Solve(mu,x.R,m.R,x.R.Cross(x.V),dt,0,arcs);
                    foreach(var a in arcs){
                        if(a.MinR<floor*.93||a.MaxR>=soi)continue;
                        var rel=a.End-m.V;
                        double score=(a.Start-x.V).Len+p.Cost+TransferMath.ExcessBurn(target.Mu,goal,rel.Len);
                        if(p.Fixed)seeds.Add(new Guess{Path=p,Wait=w,Time=dt,Cost=score});
                        if(winner==null||score<winner.Cost)
                            winner=new Guess{Path=p,Wait=w,Time=dt,Cost=score};
                    }
                }
                if(winner!=null&&!p.Fixed)seeds.Add(winner);
            }
        }
        MoonPlan Improve(Guess g)
        {
            var p=g.Path;
            double w=g.Wait,d=g.Time,az=0;
            MoonPlan best=null;
            for(int i=0;i<8&&!Cancel;i++){
                double a=i*Math.PI/4;
                foreach(double f in new[]{1,.91,1.09}){
                    var z=Patch(p,w,g.Time*f,a,true);
                    if(z!=null&&(best==null||z.Total<best.Total)){best=z;az=a;d=g.Time*f;}
                }
            }
            if(best==null)return null;
            double dw=p.Fixed?0:p.Period*.025,dt=d*.05,da=.65;
            for(int iter=0;iter<27&&!Cancel;iter++){
                bool changed=false;
                for(int i=p.Fixed?2:0;i<6;i++){
                    double sign=i%2==0?1:-1;
                    double wait=w+(i<2?sign*dw:0),duration=d+(i/2==1?sign*dt:0),angle=az+(i>=4?sign*da:0);
                    var z=Patch(p,wait,duration,angle,false);
                    if(z==null||z.Total>=best.Total-1e-6)continue;
                    if(!Clear(new State(z.From.R,z.From.V+z.Injection),z.Depart,duration,target,z.MinR))continue;
                    best=z;w=wait;d=duration;az=angle;changed=true;
                }
                if(!changed){dw*=.5;dt*=.5;da*=.5;}
            }
            // Changing the apoapsis changes the period; keep the same number of
            // revolutions and re-solve the lunar encounter rather than shifting UT alone.
            if(p.Kind=="椭圆调相"){
                double daRadius=(edge-p.Start.At.R.Len)/16;
                double deltaPhase=.01,deltaTime=d*.01;
                for(int j=0;j<26&&!Cancel;j++){
                    bool accepted=false;
                    for(int k=0;k<6;k++){
                        double sign=k%2==0?1:-1;
                        double ap=p.Ap+(k<2?sign*daRadius:0);
                        if(!(ap>p.Start.At.R.Len+500&&ap<edge-500))continue;
                        var next=Hold(p.Start,ap,p.Kind);
                        double wait=(w/p.Period+(k/2==1?sign*deltaPhase:0))*next.Period;
                        double duration=d+(k>=4?sign*deltaTime:0);
                        var z=Patch(next,wait,duration,az,false);
                        if(z==null||z.Total>=best.Total-1e-6)continue;
                        if(!Clear(new State(z.From.R,z.From.V+z.Injection),z.Depart,duration,target,z.MinR))continue;
                        best=z;p=next;w=wait;d=duration;accepted=true;
                    }
                    if(!accepted){daRadius*=.5;deltaPhase*=.5;deltaTime*=.5;}
                }
            }
            return best;
        }
        OrbitChoice Hold(MoonStart s,double ap,string kind)
        {
            var v=s.At.V.Unit*EntryMath.Tangent(mu,s.At.R.Len,ap);
            var a=new CoastArc(new State(s.At.R,v),mu);
            double span=Math.Min(cutoff-s.UT,Math.Max(a.Period*2,1.08*target.Period));
            return new OrbitChoice{Start=s,Ap=ap,Orbit=a,Period=a.Period,Span=span,Kind=kind,Cost=(v-s.At.V).Len};
        }
        void Family(List<Guess> list,List<MoonPlan> output)
        {
            list.Sort((a,b)=>a.Cost.CompareTo(b.Cost));
            var seen=new List<Guess>();
            var found=new List<MoonPlan>();
            foreach(var g in list){
                if(Cancel||seen.Count>=15||found.Count>=6)break;
                if(seen.Exists(k=>Math.Abs(k.Wait-g.Wait)<180&&k.Path.Kind==g.Path.Kind&&Math.Abs(k.Time-g.Time)<.12*g.Time))continue;
                seen.Add(g);
                var plan=Improve(g);
                if(plan!=null)found.Add(plan);
            }
            found.Sort((a,b)=>a.Total.CompareTo(b.Total));
            if(found.Count==0)return;
            output.Add(found[0]);
            var fast=found.FindAll(a=>a.Arrival<found[0].Arrival-900);
            fast.Sort((a,b)=>a.Arrival.CompareTo(b.Arrival));
            if(fast.Count!=0)output.Add(fast[0]);
        }
        // Display the non-dominated time/cost choices, plus a same-source circular reference.
        internal List<MoonPlan> Options(double budget)
        {
            var result=new List<MoonPlan>();
            double last=double.PositiveInfinity;
            foreach(var a in Best){
                if(a.Total>budget||a.Arrival>=last-1)continue;
                result.Add(a);last=a.Arrival;
            }
            return result;
        }
        void Explore(MoonStart s,List<MoonPlan> output)
        {
            double r=s.At.R.Len;
            if(!(r>=floor&&r<edge&&Math.Abs(s.At.R.Unit.Dot(s.At.V))<.1&&s.Paid>=0&&
                TransferMath.Valid(r+s.UT+s.Paid+s.At.V.Len)))throw new ArgumentException("近点不安全或来向异常");
            var direct=new List<Guess>();var low=new List<Guess>();var high=new List<Guess>();
            Grid(new OrbitChoice{Kind="近点直转",Start=s,Fixed=true},0,direct);
            // Sweep the intermediate apoapsis and the transfer epoch together.
            // All holding orbits are inside the innermost moon's SOI envelope.
            double cap=edge-1000;
            double natural=-2*mu/new CoastArc(s.At,mu).Energy-r;
            for(int i=-1;i<=7&&!Cancel;i++){
                double ap=i<0?natural:r+(cap-r)*i/7;
                if(!(ap>=r&&ap<edge)||i<0&&ap-r<1000)continue;
                var path=Hold(s,ap,i==0?"先圆化":i<0?"保留远点":"椭圆调相");
                if(!(path.Span>0))continue;
                int samples=(int)Math.Min(580,Math.Ceiling(path.Span/path.Period*19));
                Grid(path,samples,i==0?low:high);
            }
            Family(direct,output);Family(low,output);Family(high,output);
        }
        internal void Run()
        {
            try{
                var all=new List<MoonStart>(starts);
                if(Air!=null&&!Cancel){
                    try{var entry=Air();if(entry!=null)all.Add(entry);}
                    catch(InvalidOperationException e){AirNote=e.Message;}
                    catch(ArgumentException e){AirNote=e.Message;}
                }
                for(int i=0;i<all.Count&&!Cancel;i++){
                    var current=all[i];
                    if(current.Incoming.R.Len==0||ApproachClear(current.Incoming,current.InUT,new CoastArc(current.Incoming,mu)))
                        Explore(current,Best);
                    if(!Cancel&&current.ReferenceExit!=null){
                        var reference=new List<MoonPlan>();
                        try{Explore(current.ReferenceExit,reference);}
                        catch(ArgumentException){reference.Clear();}
                        catch(InvalidOperationException){reference.Clear();}
                        foreach(var p in Best){
                            if(p.Start!=current)continue;
                            foreach(var other in reference)
                                if(other.Kind==p.Kind&&(p.ReferenceTotal==0||other.Total<p.ReferenceTotal))
                                    p.ReferenceTotal=other.Total;
                        }
                    }
                    Progress=(i+1)*100/all.Count;
                }
                if(Cancel){Best.Clear();return;}
                Best.Sort((a,b)=>a.Total.CompareTo(b.Total));
                if(Best.Count==0)Error="未找到满足时间、近点和引力范围限制的卫星转移";
            }catch(Exception e){Best.Clear();Error=e.Message;}
            finally{Done=true;}
        }
    }
}
