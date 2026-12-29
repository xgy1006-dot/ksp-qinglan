using System;
using System.Collections.Generic;

namespace QingLan.Transfers
{
    // A snapshot in the common parent's inertial frame. No Unity calls on the worker.
    internal sealed class World
    {
        internal readonly string Name;
        internal readonly double Mu,Radius,Safe,Soi,A,Period,Epoch;
        internal readonly V3 Pole;
        readonly V3 p,q;
        readonly double e,b,n,m;
        internal World(string name,double mu,double radius,double safe,double soi,double centre,double epoch,State x)
        {
            Name=name;Mu=mu;Radius=radius;Safe=safe;Soi=soi;Epoch=epoch;
            V3 h=x.R.Cross(x.V),ev=x.V.Cross(h)/centre-x.R.Unit;
            A=1/(2/x.R.Len-x.V.Dot(x.V)/centre);e=ev.Len;
            if(!(A>0&&mu>0&&safe>radius&&radius>0&&soi>safe*2&&e<.98&&h.Len>0&&
                 TransferMath.Valid(A+soi+epoch)))throw new ArgumentException("天体轨道或引力范围无效 "+name);
            Pole=h.Unit;p=e<1e-11?x.R.Unit:ev.Unit;q=Pole.Cross(p);
            b=A*Math.Sqrt(1-e*e);Period=TransferMath.Period(centre,A);n=2*Math.PI/Period;
            double f=Math.Atan2(x.R.Dot(q)/b,x.R.Dot(p)/A+e);
            m=f-e*Math.Sin(f);
        }
        internal State At(double time)
        {
            double mean=Math.IEEERemainder(m+n*(time-Epoch),2*Math.PI);
            double f=mean+Math.Sign(mean)*.85*e;
            for(int i=0;i<14;i++){
                double delta=(f-e*Math.Sin(f)-mean)/(1-e*Math.Cos(f));f-=delta;
                if(Math.Abs(delta)<1e-13)break;
            }
            double c=Math.Cos(f),s=Math.Sin(f);
            return new State(p*(A*(c-e))+q*(b*s),(q*(b*c)-p*(A*s))*(n/(1-e*c)));
        }
    }
    internal sealed class Passage
    {
        internal World Body;
        internal double Entry,Peri,Exit,Radius,Turn;
        internal State In,Out;
    }
    internal sealed class Tour
    {
        internal Passage[] Stops,Moons=new Passage[0];
        internal Arc[] Legs;
        internal double First,Last,Trim;
        internal double CaptureAp {get;set;}
        internal Tour Elliptical(double ap)
        {
            Passage p=Stops[Stops.Length-1];
            if(!(p.Body.Name=="Jool"&&ap>1.1*p.Radius&&ap<p.Body.Soi))throw new ArgumentException("椭圆远点不可用");
            var copy=(Tour)MemberwiseClone();
            double vc=TransferMath.Circular(p.Body.Mu,p.Radius);
            copy.Last=Last+vc-vc*Math.Sqrt(2*ap/(ap+p.Radius));
            if(!(copy.Last>.1))throw new ArgumentException("已低于目标远点，无法逆向制动");
            copy.CaptureAp=ap;
            return copy;
        }
        internal V3 DepartureAxis;
        internal double Launch(double site,double rotation,double epoch,double parkMotion,bool groundJ5=false)
        {
            // Eastbound, equatorial approximation. Release after at least 180 s in parking.
            double w=2*Math.PI/rotation;
            if(!(parkMotion>w&&w>0))return double.NaN;
            double start=Depart;
            Passage h=Stops[0];
            if(groundJ5&&h.Body.Name=="Kerbin")
                start-=SplitLead();
            double phi=Math.Atan2(DepartureAxis.Y,DepartureAxis.X)-site-w*(start-210-epoch)-Math.PI/10;
            double tau=2*Math.PI;
            double coast=180+((phi-180*(parkMotion-w))%tau+tau)%tau/(parkMotion-w);
            return start-210-coast-(start<Depart?tau/(parkMotion-w):0);
        }
        DeparturePlan reference;
        bool checkedReference;
        string referenceError;
        internal DeparturePlan ReferenceDeparture(out string reason){
            if(!checkedReference){
                reference=DeparturePlan.Nominal(this,new Power{Mass=48.13,Thrust=250,Isp=350},out referenceError);
                checkedReference=true;
            }
            reason=referenceError;return reference;
        }
        internal double SplitLead(){
            string why;var plan=ReferenceDeparture(out why);
            return plan!=null?plan.Lead:double.NaN;
        }
        internal double[] Corrections;
        internal double Total {get{return First+Trim+Last;}}
        internal double Depart {get{return Stops[0].Peri;}}
        internal double Arrival {get{return Stops[Stops.Length-1].Peri;}}
        internal string Route {get{return string.Join(" → ",Array.ConvertAll(Stops,x=>x.Body.Name))+(Moons.Length==0?"":" 经 "+string.Join(" → ",Array.ConvertAll(Moons,x=>x.Body.Name)));}}
    }
    // Prograde zero-revolution transfers. Coarse scores never become displayed budgets.
    internal sealed partial class AssistSearch
    {
        internal volatile bool Cancel=false,Done;
        internal volatile int Progress;
        internal string Error;
        internal readonly List<Tour> Results=new List<Tour>();
        internal readonly double Start,End,Mu,Park,Capture,Floor,Ceiling;
        internal readonly World Home,Goal;
        readonly bool deep;
        readonly int standardCount;
        internal readonly List<World[]> Routes=new List<World[]>();
        readonly List<Arc> arcs=new List<Arc>();
        readonly double gridStart;
        readonly Random rng=new Random(41781);
        World[] path;
        readonly V3[] outgoing=new V3[4],incoming=new V3[4];
        readonly double[] dates=new double[5],scale=new double[5];
        internal AssistSearch(World home,World goal,List<World> others,double mu,double floor,double ceiling,
                              double start,double span,double park,double capture,bool continuous=false)
        {
            Start=start;End=start+span;Mu=mu;Floor=floor;Ceiling=ceiling;Home=home;Goal=goal;Park=park;Capture=capture;
            if(home==goal||!(park>=home.Safe&&park<home.Soi*.5&&capture>=goal.Safe&&capture<goal.Soi*.5))
                throw new ArgumentException("请检查停泊和捕获高度，避开大气和引力范围边界");
            if(!(mu>0&&floor>0&&ceiling>floor&&span>0&&TransferMath.Valid(start+span)))
                throw new ArgumentException("搜索窗口或中心天体无效");
            // Anchor the population to an absolute time lattice so a few seconds of UI delay
            // do not move every seed. The true departure window is checked in Patch.
            double step=Math.Min(3600,home.Period/1000);
            gridStart=Math.Floor(start/step)*step;
            Routes.Add(new[]{home,goal});
            var pool=others.FindAll(w=>w!=home&&w!=goal);
            // Favour high turning capability and modest detours.
            Func<World,double> rank=w=>w.Mu/w.Safe/(1+Math.Abs(Math.Log(w.A/home.A))+Math.Abs(Math.Log(w.A/goal.A)));
            pool.Sort((a,b)=>rank(b).CompareTo(rank(a)));
            if(pool.Count>3)pool.RemoveRange(3,pool.Count-3);
            foreach(World a in pool){
                Routes.Add(new[]{home,a,goal});
                Routes.Add(new[]{home,a,home,goal});
                Routes.Add(new[]{home,a,home,a,goal});
                foreach(World b in pool)if(a!=b) Routes.Add(new[]{home,a,b,goal});
            }
            standardCount=Routes.Count;deep=continuous;
            if(deep){
                // Try a return to a strong inner flyby via an intermediate outer body.
                // Reverse the geometry for inward destinations.
                double sense=goal.A>home.A?1:-1;
                World pivot=pool.Find(w=>sense*(w.A-home.A)<0);
                World bridge=pool.Find(w=>sense*(w.A-home.A)>0&&sense*(w.A-goal.A)<0);
                if(pivot!=null&&bridge!=null)Routes.Add(new[]{home,pivot,bridge,pivot,goal});
            }
        }
        bool Solve(V3 a,V3 b,double dt,out Arc result)
        {
            TransferMath.Solve(Mu,a,b,Home.Pole,dt,0,arcs);
            foreach(Arc arc in arcs)if(a.Cross(arc.Start).Dot(Home.Pole)>0&&arc.MinR>Floor&&arc.MaxR<Ceiling){
                result=arc;return true;
            }
            result=new Arc();return false;
        }
        static double Angle(V3 a,V3 b){return Math.Atan2(a.Cross(b).Len,a.Dot(b));}
        const double bad=1e30;
        double Seed(double[] x)
        {
            double t=gridStart+(End-Start)*x[0];
            dates[0]=t;
            State from=Home.At(t);
            double cost=0;
            for(int i=0;i<path.Length-1;i++){
                double dt=scale[i+1]*(.25+1.26*x[i+1]);
                t+=dt;dates[i+1]=t;
                State to=path[i+1].At(t);
                Arc a;
                if(!Solve(from.R,to.R,dt,out a))return bad;
                V3 v=outgoing[i]=a.Start-from.V;
                incoming[i]=a.End-to.V;
                if(i==0)cost+=TransferMath.ExcessBurn(Home.Mu,Park,v.Len);
                else{
                    V3 u=incoming[i-1];
                    double max=2*Math.Asin(1/(1+path[i].Safe*u.Dot(u)/path[i].Mu));
                    double miss=Math.Max(0,Angle(u,v)-max);
                    cost+=Math.Sqrt(Math.Max(0,u.Dot(u)+v.Dot(v)-2*u.Len*v.Len*Math.Cos(miss)));
                }
                from=to;
            }
            cost+=TransferMath.ExcessBurn(Goal.Mu,Capture,incoming[path.Length-2].Len);
            return TransferMath.Valid(cost)?cost:bad;
        }
        static V3 Side(V3 u,V3 toward,V3 pole)
        {
            V3 v=toward-u*toward.Dot(u);
            if(v.Len<1e-9)v=pole.Cross(u);
            if(v.Len<1e-9)v=new V3(1,0,0).Cross(u);
            return v.Unit;
        }
        static double HalfTime(World w,double rp,double energy)
        {
            // energy = twice positive specific energy, |a| = mu/energy.
            double a=w.Mu/energy,e=1+rp/a,c=(1+w.Soi/a)/e;
            double s=Math.Sqrt((c-1)*(c+1));
            return a/Math.Sqrt(energy)*(e*s-Math.Log(c+s));
        }
        static double Impact(World w,double rp,double speed2)
        {
            return rp*Math.Sqrt(1+2*w.Mu*(1/rp-1/w.Soi)/speed2);
        }
        static State Boundary(World w,double rp,V3 velocity,V3 target,bool entry)
        {
            V3 u=velocity.Unit,d=Side(u,target,w.Pole);
            double b=Impact(w,rp,velocity.Dot(velocity));
            return new State(u*((entry?-1:1)*Math.Sqrt(w.Soi*w.Soi-b*b))-d*b,velocity);
        }
        // Orient the hyperbola so the departure periapsis lies on the equator.
        static V3 Axis(World w,State s){return (s.V.Cross(s.R.Cross(s.V))/w.Mu-s.R.Unit).Unit;}
        bool Eject(V3 v,out State dep)
        {
            V3 z=new V3(0,0,1),u=v.Unit;
            dep=Boundary(Home,Park,v,z.Cross(v),false);
            V3 eq=z.Cross(u);
            if(!(eq.Len>1e-8))return false;
            double k=Axis(Home,dep).Dot(u)/eq.Len;
            if(!(Math.Abs(k)<1))return false;
            V3 wanted=eq.Unit.Cross(z)*k-eq.Unit*Math.Sqrt(1-k*k);
            dep=Boundary(Home,Park,v,wanted*(-1),false);
            return true;
        }
        static double Energy(World w,V3 v){return v.Dot(v)-2*w.Mu/w.Soi;}
        // Recover the actual osculating hyperbola at ingress, reflect across periapsis.
        static bool Scatter(Passage p)
        {
            World w=p.Body;V3 r=p.In.R,v=p.In.V,h=r.Cross(v),ev=v.Cross(h)/w.Mu-r.Unit;
            double energy=Energy(w,v);
            if(!(energy>1&&r.Dot(v)<0&&ev.Len>1))return false;
            double rp=h.Dot(h)/(w.Mu*(1+ev.Len));
            if(!(rp>=w.Safe&&rp<w.Soi*.75))return false;
            V3 axis=ev.Unit;
            p.Out=new State(axis*(2*r.Dot(axis))-r,v-axis*(2*v.Dot(axis)));
            p.Turn=Angle(v,p.Out.V)*180/Math.PI;p.Radius=rp;
            double dt=HalfTime(w,rp,energy);
            p.Peri=p.Entry+dt;p.Exit=p.Peri+dt;
            return TransferMath.Valid(p.Exit+p.Turn);
        }
        static double Aim(World w,V3 v,V3 next)
        {
            double energy=Energy(w,v);
            double s=Math.Max(1e-6,Math.Sin(.5*Angle(v,next)));
            return Math.Max(w.Safe+500,Math.Min(w.Soi*.45,w.Mu/Math.Max(1,energy)*(1/s-1)));
        }
        Tour Patch(double[] x,bool explicitPass=false)
        {
            if(Seed(x)>=bad)return null;
            int n=path.Length-1;
            Tour r=new Tour{Stops=new Passage[n+1],Legs=new Arc[n],Corrections=new double[n]};
            for(int i=0;i<=n;i++)r.Stops[i]=new Passage{Body=path[i]};
            Passage first=r.Stops[0];
            first.Exit=dates[0];
            V3 escape=outgoing[0].Unit*Math.Sqrt(outgoing[0].Dot(outgoing[0])+2*Home.Mu/Home.Soi);
            first.Out=Boundary(Home,Park,escape,Home.Pole.Cross(escape),false);
            first.Radius=Park;
            for(int i=0;i<n;i++){
                Passage a=r.Stops[i],b=r.Stops[i+1]; World w=b.Body;
                b.Entry=dates[i+1];
                if(!(b.Entry>a.Exit))return null;
                State from=a.Body.At(a.Exit),to=w.At(b.Entry);
                V3 v=incoming[i].Unit*Math.Sqrt(incoming[i].Dot(incoming[i])+2*w.Mu/w.Soi);
                bool fixedAim=explicitPass&&i+1<n;
                V3 aim=i+1==n?w.Pole.Cross(v):outgoing[i+1];
                int offset=path.Length+2*i;
                if(fixedAim)aim=EncounterSide(w,v,x[offset+1]);
                double wanted=i+1==n?Capture:fixedAim?(w.Safe+500)*Math.Exp(x[offset]):Aim(w,v,aim);
                b.In=Boundary(w,wanted,v,aim,true);
                Arc leg=new Arc();
                for(int j=0;j<14;j++){
                    if(!Solve(from.R+a.Out.R,to.R+b.In.R,b.Entry-a.Exit,out leg))return null;
                    v=leg.End-to.V;
                    if(!(Energy(w,v)>1))return null;
                    if(fixedAim)aim=EncounterSide(w,v,x[offset+1]);
                    else wanted=i+1==n?Capture:Aim(w,v,aim);
                    State update=Boundary(w,wanted,v,aim,true);
                    double diff=(update.R-b.In.R).Len;
                    if(i==0){
                        V3 vo=leg.Start-from.V;
                        if(!(Energy(Home,vo)>1))return null;
                        State dep;if(!Eject(vo,out dep))return null;
                        diff=Math.Max(diff,(dep.R-a.Out.R).Len);
                        if(diff>.05)a.Out=dep;
                    }
                    if(diff<=.05)break;
                    if(j==13)return null;
                    b.In=update;
                }
                b.In.V=v;
                if(!Scatter(b)||Math.Abs(wanted-b.Radius)>.2)return null;
                if(i==0){
                    double energy=Energy(Home,a.Out.V);
                    a.Peri=a.Exit-HalfTime(Home,Park,energy);
                    if(!(a.Peri>=Start&&a.Peri<=End))return null;
                    r.DepartureAxis=Axis(Home,a.Out);
                    V3 pole=a.Out.R.Cross(a.Out.V).Unit;
                    double vp=Math.Sqrt(energy+2*Home.Mu/Park),vc=TransferMath.Circular(Home.Mu,Park);
                    r.First=Math.Sqrt(vp*vp+vc*vc-2*vp*vc*pole.Z);
                }
                r.Legs[i]=leg;
                r.Trim+=r.Corrections[i]=(leg.Start-from.V-a.Out.V).Len;
                if(i+1==n)r.Last=TransferMath.ExcessBurn(w.Mu,b.Radius,Math.Sqrt(Energy(w,v)));
            }
            return TransferMath.Valid(r.Total+r.Arrival)?r:null;
        }
        // Keep several time preferences from the same population. Refine using finite SOI budgets.
        double Score(Tour r,double weight)
        {
            return r==null?bad:r.Total+Math.Abs(weight)*(r.Arrival-(weight<0?r.Depart:Start))/Home.Period;
        }
        double[] localSeed;
        double localCost;
        void Keep(double[] x,Tour z)
        {
            if(z==null)return;
            Results.Add(z);
            if(z.Total<localCost){localCost=z.Total;localSeed=(double[])x.Clone();}
        }
        // A coupled local search lets one encounter slide without moving the whole schedule.
        // Invalid boundary geometry is never admitted, including during simplex contraction.
        double Budget(double[] x)
        {
            foreach(double y in x)if(!(y>=0&&y<=1))return bad;
            Tour z=Patch(x);
            return z==null?bad:z.Total;
        }
        static double[] Step(double[] centre,double[] worst,double alpha)
        {
            var x=new double[centre.Length];
            for(int j=0;j<x.Length;j++)x[j]=centre[j]+alpha*(centre[j]-worst[j]);
            return x;
        }
        void Polish()
        {
            if(localSeed==null)return;
            int n=localSeed.Length;
            var points=new double[n+1][];var costs=new double[n+1];
            points[0]=localSeed;costs[0]=localCost;
            for(int i=1;i<=n;i++){
                double[] x=points[i]=(double[])localSeed.Clone();
                double h=.0015;
                for(int retry=0;retry<8;retry++){
                    x[i-1]=localSeed[i-1]+h;
                    costs[i]=Budget(x);
                    if(costs[i]<bad)break;
                    h*=retry%2==0?-1:-.2;
                }
            }
            for(int iter=0;iter<120&&!Cancel;iter++){
                Array.Sort(costs,points);
                if(costs[n]-costs[0]<.0002)break;
                var c=new double[n];
                for(int i=0;i<n;i++)for(int j=0;j<n;j++)c[j]+=points[i][j]/n;
                double[] trial=Step(c,points[n],1);
                double value=Budget(trial);
                if(value<costs[0]){
                    var expanded=Step(c,points[n],2);double v=Budget(expanded);
                    if(v<value){trial=expanded;value=v;}
                }else if(value>=costs[n-1]){
                    var contracted=Step(c,points[n],value<costs[n]?.5:-.5);
                    double v=Budget(contracted);
                    if(v>=Math.Min(costs[n],value)){
                        for(int i=1;i<=n;i++){
                            points[i]=Step(points[0],points[i],-.5);costs[i]=Budget(points[i]);
                        }
                        continue;
                    }
                    trial=contracted;value=v;
                }
                points[n]=trial;costs[n]=value;
            }
            Array.Sort(costs,points);
            if(costs[0]<localCost&&!Cancel)Keep(points[0],Patch(points[0]));
        }
        void Improve(double[] x,double weight)
        {
            x=(double[])x.Clone();
            Tour best=Patch(x);
            double score=Score(best,weight);
            for(double step=.018;step>2e-6&&!Cancel;step*=.52){
                for(int j=0;j<x.Length;j++){
                    double origin=x[j],take=origin;
                    for(int sign=-1;sign<=1;sign+=2){
                        x[j]=origin+sign*step;
                        if(x[j]<0||x[j]>1)continue;
                        Tour z=Patch(x);
                        double s=Score(z,weight);
                        if(s<score){score=s;best=z;take=x[j];}
                    }
                    x[j]=take;
                }
            }
            Keep(x,best);
        }
        // Cross-check the reference with an independent grid over launch phase and leg time.
        // Keep minima in each departure bin so early opportunities survive later low-cost windows.
        void DirectGrid()
        {
            for(int bin=0;bin<12&&!Cancel;bin++){
                double[] best=null;double cost=bad;
                for(int i=0;i<16;i++)for(int j=0;j<36;j++){
                    double[] x={(bin+(i+.5)/16)/12,j/35.0};
                    double value=Seed(x);
                    if(value>=bad)continue;
                    V3 u=outgoing[0];
                    double e=1+Park*u.Dot(u)/Home.Mu;
                    double sin2=u.Unit.Z*u.Unit.Z/(1-1/(e*e));
                    if(!(sin2<1))continue;
                    double vc=TransferMath.Circular(Home.Mu,Park),vp=Math.Sqrt(2*vc*vc+u.Dot(u));
                    value+=Math.Sqrt(vp*vp+vc*vc-2*vp*vc*Math.Sqrt(1-sin2))-(vp-vc);
                    if(value<cost){best=x;cost=value;}
                }
                if(best!=null){Improve(best,0);Improve(best,2000);}
            }
        }
        void Optimize()
        {
            const int size=48;
            int d=path.Length;
            localCost=bad;localSeed=null;
            for(int j=1;j<d;j++)scale[j]=.5*TransferMath.Period(Mu,.5*(path[j-1].A+path[j].A));
            if(d==2)DirectGrid();
            double[][] pop=new double[size][];
            double[] rank=new double[size];
            double[] weights={0,130,600,2200,6500,-900,-4000};
            double[] scores={bad,bad,bad,bad,bad,bad,bad};
            double[][] picks=new double[weights.Length][];
            for(int round=0;round<=48&&!Cancel;round++){
                for(int i=0;i<size;i++){
                    double[] trial=new double[d];
                    int a,b,c;
                    do{a=rng.Next(size);}while(a==i);
                    do{b=rng.Next(size);}while(b==a||b==i);
                    do{c=rng.Next(size);}while(c==a||c==b||c==i);
                    int forced=rng.Next(d);
                    for(int j=0;j<d;j++){
                        double u=round==0?rng.NextDouble():j!=forced&&rng.NextDouble()>.82?pop[i][j]:
                            pop[a][j]+.68*(pop[b][j]-pop[c][j]);
                        trial[j]=u<0?-u:u>1?2-u:u;
                    }
                    double dv=Seed(trial);
                    double elapsed=(dates[d-1]-gridStart)/Home.Period;
                    for(int k=0;k<weights.Length;k++){
                        double score=dv+(weights[k]>=0?weights[k]*elapsed:-weights[k]*(dates[d-1]-dates[0])/Home.Period);
                        if(score<scores[k]){scores[k]=score;picks[k]=trial;}
                    }
                    double val=dv+(i%4==0?600:0)*elapsed;
                    if(round==0||val<rank[i]){pop[i]=trial;rank[i]=val;}
                }
            }
            for(int k=0;k<weights.Length&&!Cancel;k++)if(picks[k]!=null)Improve(picks[k],weights[k]);
            // Recover from bad seed geometry instead of accepting an unpatched estimate.
            if(!Cancel){
                Array.Sort(rank,pop);
                int kept=0;
                for(int i=0;i<size&&kept<5&&!Cancel;i++){
                    Tour t=Patch(pop[i]);
                    if(t!=null){Keep(pop[i],t);kept++;}
                }
                if(!Cancel)Polish();
            }
        }
        internal void Run()
        {
            try{
                for(int i=0;i<Routes.Count&&!Cancel;i++){
                    path=Routes[i];int start=Results.Count;
                    int limit=Routes.Count>standardCount?40:100;
                    if(i<standardCount){
                        Optimize();
                        if(deep&&path.Length>=4&&Results.Count>start){
                            Tour best=Results[start];
                            for(int j=start+1;j<Results.Count;j++)if(Results[j].Total<best.Total)best=Results[j];
                            Ballistic(best);
                        }
                        Progress=limit*(i+1)/standardCount;
                    }else DeepReturn();
                }
                Results.Sort((a,b)=>a.Total!=b.Total?a.Total.CompareTo(b.Total):a.Arrival.CompareTo(b.Arrival));
                AddCaptures();
                if(!Cancel&&Results.Count==0)Error="没有通过边界校验的路线，请扩大搜索窗口";
            }catch(Exception e){Error="计算中止  "+e.Message;}
            finally{Done=true;}
        }
        internal static bool Matches(Tour route,int filter)
        {
            int count=route.Legs.Length-1;
            if(filter==6)return route.Moons.Length>0;
            if(filter==0)return count==0&&route.Moons.Length==0;
            if(filter==5)return count>=2&&route.Trim<.01;
            return filter<0||filter==4||(filter==2?count>=2:filter==count);
        }
        internal List<Tour> Choices(int filter,bool byFlight)
        {
            List<Tour> front=new List<Tour>();
            Func<Tour,double> time=t=>t.Arrival-(byFlight?t.Depart:Start);
            foreach(Tour r in Results){
                if(!Matches(r,filter))continue;
                if(front.Count==0||time(r)<time(front[front.Count-1])-.001)front.Add(r);
            }
            if(front.Count>1){
                List<Tour> distinct=new List<Tour>();
                foreach(Tour r in front)
                    if(distinct.Count==0||time(r)<.985*time(distinct[distinct.Count-1]))distinct.Add(r);
                front=distinct;
            }
            if(front.Count<=4)return front;
            // Retain the best bargain after the minimum, not just dense clusters of near-duplicates.
            List<Tour> rows=new List<Tour>{front[0]};
            int last=0;
            for(int j=1;j<=3;j++){
                double target=time(front[0])+(time(front[front.Count-1])-time(front[0]))*j/3;
                int k=last+1;
                while(k<front.Count-4+j&&Math.Abs(time(front[k+1])-target)<Math.Abs(time(front[k])-target))k++;
                rows.Add(front[k]);last=k;
            }
            return rows;
        }
    }
}
