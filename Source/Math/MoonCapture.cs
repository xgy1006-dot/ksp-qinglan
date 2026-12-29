using System;
using System.Collections.Generic;
namespace QingLan.Transfers
{
    internal sealed partial class AssistSearch
    {
        // Last solar leg is re-aimed from the actual exit point of the preceding flyby.
        // Each lunar encounter is ballistic and has two distinct finite SOI patches.
        internal World[] Satellites=new World[0];
        internal bool Thorough=false;
        internal void AddCaptures()
        {
            if(!deep||Goal.Name!="Jool"||Satellites.Length==0||Cancel)return;
            World tylo=Array.Find(Satellites,s=>s.Name=="Tylo");
            World laythe=Array.Find(Satellites,s=>s.Name=="Laythe");
            World vall=Array.Find(Satellites,s=>s.Name=="Vall");
            var seeds=new List<Tour>();
            foreach(Tour r in Results){
                if(r.Legs.Length>1&&r.Trim>.01)continue;
                if(!seeds.Exists(a=>(a.Legs.Length==1)==(r.Legs.Length==1)))seeds.Add(r);
            }
            int size=Thorough?1100:120;
            Progress=91;
            foreach(Tour r in seeds){
                foreach(World moon in new[]{tylo,laythe,vall}){
                    if(Cancel||moon==null)continue;
                    Tour candidate=CaptureVia(r,moon,null,size);
                    if(candidate!=null)Results.Add(candidate);
                    if(moon==tylo||tylo==null)continue;
                    candidate=CaptureVia(r,tylo,moon,3*size);
                    if(candidate!=null)Results.Add(candidate);
                }
            }
            Results.Sort((a,b)=>a.Total.CompareTo(b.Total));Progress=100;
        }
        Tour source;
        World outer,inner;
        State solar;
        double leave,epochMoon;
        Passage firstMoon,secondMoon,arrival;
        Arc solarArc;
        double finalPe,brake,retarget,endTime;
        V3 gap;
        static State Add(State a,State b){return new State(a.R+b.R,a.V+b.V);}
        static State Sub(State a,State b){return new State(a.R-b.R,a.V-b.V);}
        internal static State AimMoon(World moon,V3 v,double radius,double az)
        {
            return Boundary(moon,radius,v,EncounterSide(moon,v,az),true);
        }
        // Positive impact-parameter branch through r for fixed incoming asymptote.
        static State Approach(double gm,V3 infinity,V3 r)
        {
            V3 d=infinity.Unit;
            double u=r.Dot(d),a=gm/infinity.Dot(infinity);
            V3 side=r-d*u;
            double b=.5*(side.Len+Math.Sqrt(side.Dot(side)+4*a*(r.Len+u)));
            V3 ev=d+side.Unit*(b/a),h=side.Unit.Cross(infinity)*b;
            return new State(r,h.Cross(ev+r.Unit)*(gm/h.Dot(h)));
        }
        double[] EvaluateMoon(double[] x,double weight)
        {
            Passage old=source.Stops[source.Legs.Length];
            double t=epochMoon+x[0]*outer.Period;
            State m=outer.At(t);
            double rp=outer.Safe*Math.Exp(x[1]);
            V3 infinity=old.In.V.Unit*Math.Sqrt(Energy(Goal,old.In.V));
            State hit=AimMoon(outer,Approach(Goal.Mu,infinity,m.R).V-m.V,rp,x[2]);
            bool ok=false;
            for(int j=0;j<26;j++){
                State a=Approach(Goal.Mu,infinity,m.R+hit.R);
                if(!(a.R.Dot(a.V)<0))return null;
                var arc=new CoastArc(a,Goal.Mu);
                double dt=arc.AtRadius(Goal.Soi)+arc.Time;
                if(!(dt>0&&dt<1e8))return null;
                State entrance=arc.At(-dt),planet=Goal.At(t-dt);
                Arc leg;
                if(!Solve(solar.R,planet.R+entrance.R,t-dt-leave,out leg))return null;
                V3 diff=leg.End-planet.V-entrance.V;
                State next=AimMoon(outer,a.V-m.V,rp,x[2]);
                if(diff.Len<2e-9&&(hit.R-next.R).Len<.0002){
                    solarArc=leg;
                    arrival=new Passage{Body=Goal,Entry=t-dt,In=entrance,Radius=Capture};
                    firstMoon=new Passage{Body=outer,Entry=t,In=next};
                    ok=true;break;
                }
                infinity+=diff*(entrance.V.Len/infinity.Len);hit=next;
            }
            if(!ok||!Scatter(firstMoon))return null;
            State from=Add(firstMoon.Out,outer.At(firstMoon.Exit));
            double start=firstMoon.Exit;
            gap=new V3();secondMoon=null;
            if(inner!=null){
                double duration=x[3]*inner.Period;
                double t2=start+duration;
                var arc=new CoastArc(from,Goal.Mu);
                if(!(duration>500&&duration<arc.Period&&Math.Abs(arc.Energy)>1))return null;
                State approach=Sub(arc.At(duration),inner.At(t2));
                double r2=inner.Safe*Math.Exp(x[4]);
                secondMoon=new Passage{Body=inner,Entry=t2,In=AimMoon(inner,approach.V,r2,x[5])};
                if(!Scatter(secondMoon))return null;
                gap=approach.R-secondMoon.In.R;
                from=Add(secondMoon.Out,inner.At(secondMoon.Exit));start=secondMoon.Exit;
            }
            var finish=new CoastArc(from,Goal.Mu);
            if(!(finish.Time<0&&Math.Abs(finish.Energy)>1))return null;
            endTime=start-finish.Time;
            finalPe=finish.Peri;
            brake=Math.Sqrt(2*Goal.Mu/Capture+finish.Energy)-TransferMath.Circular(Goal.Mu,Capture);
            retarget=(solarArc.Start-solar.V).Len;
            if(!(brake>0&&retarget<400))return null;
            arrival.Peri=endTime;
            // Distances scaled to km. The continuation pass removes the cost term.
            return new[]{gap.X/1000,gap.Y/1000,gap.Z/1000,(finalPe-Capture)/1000,
                         (brake+retarget)*weight};
        }
        double[] FitMoon(double[] seed,double weight,int steps)
        {
            int n=seed.Length;
            var x=(double[])seed.Clone();
            var max=new double[n];
            max[1]=Math.Log(.45*outer.Soi/outer.Safe);
            if(n>3){max[3]=1.3;max[4]=Math.Log(.45*inner.Soi/inner.Safe);}
            var f=EvaluateMoon(x,weight);
            double best=Norm2(f),lambda=.0001;
            var jac=new double[5,n];
            for(int k=0;f!=null&&k<steps&&!Cancel&&best>1e-12;k++){
                for(int j=0;j<n;j++){
                    double save=x[j],h=j==0||j==3?1e-7:1e-6;
                    if(max[j]>0&&save+h>max[j])h=-h;
                    x[j]+=h;var g=EvaluateMoon(x,weight);x[j]=save;
                    for(int i=0;i<5;i++)jac[i,j]=g==null?0:(g[i]-f[i])/h;
                }
                bool accepted=false;
                for(int retry=0;retry<8;retry++){
                    double[] delta=Direction(jac,f,x,max,lambda);
                    if(delta==null)break;
                    double scale=1;
                    for(int j=0;j<n;j++)scale=Math.Max(scale,Math.Abs(delta[j])/(j==0?.04:j==3?.12:.5));
                    var y=new double[n];
                    for(int j=0;j<n;j++){
                        y[j]=x[j]+delta[j]/scale;
                        if(max[j]>0)y[j]=Math.Max(0,Math.Min(max[j],y[j]));
                    }
                    var g=EvaluateMoon(y,weight);
                    double cost=Norm2(g);
                    if(cost<best){
                        f=g;best=cost;accepted=true;x=y;
                        lambda=Math.Max(1e-12,lambda*.2);break;
                    }
                    lambda*=8;
                }
                if(!accepted)break;
            }
            return x;
        }
        // Adaptive clearance sampling. Bound each step by a fraction of the time
        // to traverse the separation at the maximum relative speed on this arc.
        bool Clear(State a,double start,double stop,World departing,World arriving)
        {
            var arc=new CoastArc(a,Goal.Mu);
            if(!(stop>start&&stop-start<arc.Period))return false;
            double toPe=arc.Time<=0?-arc.Time:arc.Period-arc.Time;
            if(toPe<stop-start&&arc.Peri<Goal.Safe)return false;
            if(stop-start>1e8)return false;
            for(double dt=0;dt<stop-start;){
                if(Cancel)return false;
                State s=arc.At(dt);
                if(!(s.R.Len>=Goal.Safe-1&&s.R.Len<=Goal.Soi+1))return false;
                double step=1e5;
                foreach(World moon in Satellites){
                    double dist=(s.R-moon.At(start+dt).R).Len;
                    bool expected=moon==departing||moon==arriving;
                    if(!(dist>=moon.Soi*(expected?1-1e-7:1.015)))return false;
                    step=Math.Min(step,Math.Max(.2,(dist-(expected?.98:1.01)*moon.Soi)/20000));
                }
                dt+=step;
            }
            return true;
        }
        Tour SaveMoon()
        {
            if(!(gap.Len<.1&&Math.Abs(finalPe-Capture)<.1&&retarget+brake<source.Last+source.Corrections[source.Legs.Length-1]))return null;
            if(!Clear(arrival.In,arrival.Entry,firstMoon.Entry,null,outer))return null;
            State a=Add(firstMoon.Out,outer.At(firstMoon.Exit));
            if(inner!=null){
                if(!Clear(a,firstMoon.Exit,secondMoon.Entry,outer,inner))return null;
                a=Add(secondMoon.Out,inner.At(secondMoon.Exit));
            }
            if(!Clear(a,inner==null?firstMoon.Exit:secondMoon.Exit,endTime,inner??outer,null))return null;
            var r=new Tour{First=source.First,Last=brake,DepartureAxis=source.DepartureAxis,
                Legs=(Arc[])source.Legs.Clone(),Stops=(Passage[])source.Stops.Clone(),
                Corrections=(double[])source.Corrections.Clone(),
                Moons=inner==null?new[]{firstMoon}:new[]{firstMoon,secondMoon}};
            int i=r.Legs.Length-1;
            r.Stops[i+1]=arrival;r.Legs[i]=solarArc;
            r.Trim=source.Trim-source.Corrections[i]+retarget;r.Corrections[i]=retarget;
            return r;
        }
        internal Tour CaptureVia(Tour route,World moon,World next,int trials)
        {
            source=route;outer=moon;inner=next;
            int last=route.Legs.Length;
            Passage prev=route.Stops[last-1];
            solar=Add(prev.Body.At(prev.Exit),prev.Out);leave=prev.Exit;
            epochMoon=route.Arrival;
            var rand=new Random(3280);
            Tour best=null;double[] pick=null;
            for(int trial=0;trial<trials&&!Cancel;trial++){
                double phase=rand.NextDouble()-.58,az=rand.NextDouble()*2*Math.PI;
                double alt=rand.NextDouble()*.8+.0001;
                double[] x=next==null?new[]{phase,alt,az}:new[]{phase,alt,az,.18+.33*rand.NextDouble(),.001+rand.NextDouble()*.6,rand.NextDouble()*2*Math.PI};
                if(EvaluateMoon(x,0)==null)continue;
                x=FitMoon(x,1,20);
                x=FitMoon(x,0,12);
                if(EvaluateMoon(x,0)==null||gap.Len>.1||Math.Abs(finalPe-Capture)>.1)continue;
                if(best!=null&&brake+retarget>=best.Last+best.Corrections[last-1])continue;
                Tour r=SaveMoon();if(r!=null){best=r;pick=x;}
            }
            // Tighten the best basin, projecting back onto both SOI and radius constraints.
            if(pick!=null&&!Cancel){
                foreach(double w in new[]{2.0,.4,.08}){
                    var trial=FitMoon(FitMoon(pick,w,55),0,16);
                    if(EvaluateMoon(trial,0)==null||brake+retarget>=best.Last+best.Corrections[last-1])continue;
                    Tour r=SaveMoon();if(r!=null){best=r;pick=trial;}
                }
            }
            return best;
        }
    }
}
