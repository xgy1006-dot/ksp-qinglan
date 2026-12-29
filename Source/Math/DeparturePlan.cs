using System;
using System.Collections.Generic;

namespace QingLan.Transfers
{
    // Times are relative to Tour.Depart and vectors are in the saved tour frame.
    internal sealed class DeparturePlan
    {
        internal const int MaxBurns=4;
        internal FiniteBurn[] Burns;
        internal State[] Starts;
        internal double[] Pe,Ap;
        internal int Index=0;
        internal double Lead,Cost;
        internal int Count{get{return Burns.Length;}}
        internal static double Ceiling(Passage h){return Math.Min(8000000,h.Body.Soi*.9);}
        internal static State Goal(Tour r){
            Passage h=r.Stops[0];V3 p=r.DepartureAxis;
            double speed=Math.Sqrt(h.Out.V.Dot(h.Out.V)+2*h.Body.Mu*(1/h.Radius-1/h.Body.Soi));
            return new State(p*h.Radius,h.Out.R.Cross(h.Out.V).Unit.Cross(p).Unit*speed);
        }
        internal static State Circular(Tour r){
            var h=r.Stops[0];var p=r.DepartureAxis;
            return new State(p*h.Radius,new V3(0,0,1).Cross(p).Unit*TransferMath.Circular(h.Body.Mu,h.Radius));
        }
        static double Phase(CoastArc orbit,V3 p,double t){
            for(int i=0;i<6;i++){
                State a=orbit.At(t);V3 pole=a.R.Cross(a.V);
                t+=Math.Atan2(a.R.Cross(p).Dot(pole.Unit),a.R.Dot(p))*a.R.Dot(a.R)/pole.Len;
            }
            return t;
        }
        // Fit each measured coast to the next planned ignition. Position has a
        // 300 s scale in the least-squares residual, as in the departure shooter.
        static double[] Residual(State a,Power e,double mu,V3 dv,double span,State target){
            double dt=e.Time(dv.Len);
            var end=FiniteBurn.Integrate(a,mu,e,dv.Unit,dt,96);
            var orbit=new CoastArc(end,mu);
            if(!(orbit.Energy<0&&orbit.Period<30000&&span>dt+240))return null;
            var next=orbit.At(span-dt);
            V3 dr=(next.R-target.R)/300,dv2=next.V-target.V;
            return new[]{dr.X,dr.Y,dr.Z,dv2.X,dv2.Y,dv2.Z};
        }
        static double Norm(double[] v){
            if(v==null)return double.PositiveInfinity;
            double s=0;foreach(double d in v)s+=d*d;
            return Math.Sqrt(s);
        }
        internal FiniteBurn Fit(Tour route,Power engine,State ignition,double spent,out string error){
            var h=route.Stops[0];double gm=h.Body.Mu;
            var seed=Burns[Index];
            error="实测点火轨道偏离计划";
            if(!(ignition.R.Len>h.Body.Safe&&ignition.R.Len<h.Radius*1.25))return null;
            if(Starts!=null&&((ignition.R-Starts[Index].R).Len>50000||(ignition.V-Starts[Index].V).Len>80))return null;
            FiniteBurn fit;
            if(Index==Count-1){
                error="SOI 速度复算不收敛";
                fit=SplitDeparture.Refit(ignition,engine,gm,h.Body.Soi,h.Out.V,seed.Impulse);
                if(fit==null)return null;
                fit.Start=seed.Start;
            }else{
                error="后续近点衔接超限";
                V3 cmd=seed.Impulse;
                double span=Burns[Index+1].Start-seed.Start;
                State target=Starts[Index+1];
                var f=Residual(ignition,engine,gm,cmd,span,target);
                for(int i=0;i<14&&f!=null&&Norm(f)>.01;i++){
                    var jac=new double[6,3];
                    for(int j=0;j<3;j++){
                        var d=new V3(j==0?.0001:0,j==1?.0001:0,j==2?.0001:0);
                        var trial=Residual(ignition,engine,gm,cmd+d,span,target);
                        if(trial==null)return null;
                        for(int k=0;k<6;k++)jac[k,j]=(trial[k]-f[k])*10000;
                    }
                    bool improved=false;
                    for(double lambda=1e-10;lambda<.01;lambda*=10){
                        var x=AssistSearch.Direction(jac,f,new double[3],new double[3],lambda);
                        if(x==null)continue;
                        V3 test=cmd+new V3(x[0],x[1],x[2]);
                        if(!((test-seed.Impulse).Len<40))continue;
                        var trial=Residual(ignition,engine,gm,test,span,target);
                        if(Norm(trial)<Norm(f)){cmd=test;f=trial;improved=true;break;}
                    }
                    if(!improved)break;
                }
                if(!(Norm(f)<5))return null;
                fit=new FiniteBurn{Impulse=cmd,Start=seed.Start,Duration=engine.Time(cmd.Len)};
            }
            error="燃烧弧或总 Δv 超限";
            double cost=spent+fit.Impulse.Len;
            for(int i=Index+1;i<Count;i++)cost+=Burns[i].Impulse.Len;
            if(!(fit.Duration*Math.Sqrt(gm/Math.Pow(Count==1?ignition.R.Len:h.Body.Safe,3))<.65&&cost<route.First+100))return null;
            var post=new CoastArc(FiniteBurn.Integrate(ignition,gm,engine,fit.Impulse.Unit,fit.Duration,96),gm);
            error="近远点或周期超限";
            if(!(post.Peri>h.Body.Safe))return null;
            if(Index<Count-1){
                double ap=-2*gm/post.Energy-post.Peri;
                if(!(post.Energy<0&&post.Period<30000&&ap<Ceiling(h)&&Math.Abs(ap-Ap[Index])<50000&&
                     ap>(Index==0?h.Radius:Ap[Index-1])))return null;
            }else if(!(post.Energy>0&&post.Time>0))return null;
            error=null;return fit;
        }
        internal static DeparturePlan Nominal(Tour route,Power engine,out string reason){
            var plan=Find(route,engine,Circular(route),0,-90000,true,null,out reason);
            if(plan!=null&&plan.Count>1){
                // Reserve the actual solved prefix periods, including any earlier
                // parking revolution selected to make a feasible chain.
                plan.Lead=Math.Max(plan.Lead,-plan.Burns[0].Start-engine.Lead(plan.Burns[0].Impulse.Len));
            }
            return plan;
        }
        internal static DeparturePlan Find(Tour route,Power power,State parking,double epoch,double earliest,
            bool nominal,Action<string> trace,out string reason,int limit=MaxBurns)
        {
            Passage h=route.Stops[0];double mu=h.Body.Mu,floor=h.Body.Safe;
            var goal=Goal(route);var orbit=new CoastArc(parking,mu);
            var ideal=Circular(route);V3 p=route.DepartureAxis;
            double w=Math.Sqrt(mu/Math.Pow(floor,3)),ceiling=Ceiling(h);
            reason="离轨参数无效";
            if(!(orbit.Energy<0&&orbit.Peri>floor&&power.Accel>0&&power.Ve>0&&route.First>0))return null;
            if(trace!=null)trace(string.Format("power={0:F4}t {1:F3}kN Isp={2:F3} target={3:F3} earliest={4:F3}",power.Mass,power.Thrust,power.Isp,route.First,earliest));
            double zero=nominal?0:epoch+Phase(orbit,p,-epoch);
            State at=nominal?parking:orbit.At(zero-epoch);
            V3 target=goal.R.Cross(goal.V).Unit.Cross(at.R.Unit).Unit*
                Math.Sqrt(h.Out.V.Dot(h.Out.V)+2*mu*(1/at.R.Len-1/h.Body.Soi));
            V3 dv=target-at.V;
            bool late=false;
            if(dv.Len<route.First+100&&power.Time(dv.Len)*Math.Sqrt(mu/Math.Pow(at.R.Len,3))<.65){
                try{
                    var before=new CoastArc(at,mu);var after=new CoastArc(new State(at.R,target),mu);
                    var burn=FiniteBurn.Solve(0,dv,power,mu,before.At,after.At);
                    double t=zero+burn.Start;
                    if(t<earliest){zero+=orbit.Period;t+=orbit.Period;}
                    if(t>=earliest&&Math.Abs(zero)<1.1*orbit.Period){
                        var start=before.At(burn.Start);
                        var fit=SplitDeparture.Refit(start,power,mu,h.Body.Soi,h.Out.V,burn.Impulse);
                        if(fit!=null&&fit.Impulse.Len<route.First+100){
                            fit.Start=t;
                            if(trace!=null)trace("N=1 ok dv="+fit.Impulse.Len);
                            return new DeparturePlan{Burns=new[]{fit},Starts=new[]{start},Pe=new double[0],Ap=new double[0],Cost=fit.Impulse.Len};
                        }
                        reason="单次出界复算失败";
                    }else{late=true;reason="单次离轨相位已过";}
                }catch(ArgumentException ex){reason=ex.Message;}
            }else reason="单段弧长或轨道平面超限";
            if(trace!=null)trace("N=1 arc="+power.Time(dv.Len)*Math.Sqrt(mu/Math.Pow(at.R.Len,3))+" "+reason);
            if(!(ceiling>h.Radius&&Math.Abs(goal.R.Len-h.Radius)<1))return null;
            for(int n=2;n<=Math.Min(limit,MaxBurns);n++){
                // A necessary condition independent of the split: total burn time.
                double arc=power.Time(dv.Len)*w;
                if(arc>=n*.65){
                    reason=n+" 段总燃烧弧超限";
                    if(trace!=null)trace("N="+n+" sumArc="+arc+" "+reason);
                    continue;
                }
                double equal=-power.Ve*Math.Log(1-(1-Math.Exp(-dv.Len/power.Ve))*(n-1)/n);
                double seed=n==2?650:Math.Min(770,equal);
                double minKick=n==2?380:Math.Min(380,.6*equal);
                var tried=new List<double>();
                DeparturePlan best=null;
                foreach(double k in new[]{seed,Math.Max(minKick+10,Math.Min(785,equal)),500.0}){
                    double lead=0;
                    for(int j=1;j<n;j++){
                        double cumulative=-power.Ve*Math.Log(1-(1-Math.Exp(-k/power.Ve))*j/(n-1));
                        V3 v=ideal.V+(goal.V-ideal.V).Unit*cumulative;
                        double a=1/(2/h.Radius-v.Dot(v)/mu);
                        if(!(a>h.Radius)){lead=0;break;}
                        lead+=TransferMath.Period(mu,a);
                    }
                    if(!(lead>0&&lead<(n-1)*30000))continue;
                    double offset=nominal?-lead:epoch+Phase(orbit,p,-lead-epoch);
                    foreach(int rev in new[]{0,-1,1,-2,2}){
                        double actual=offset+rev*orbit.Period;
                        if(tried.Exists(x=>Math.Abs(x-actual)<.01))continue;
                        tried.Add(actual);
                        if(best!=null&&(rev!= -1||nominal))break;
                        if(actual<earliest||actual>=-240){
                            if(actual<earliest)late=true;
                            if(trace!=null)trace("N="+n+" shift="+rev+" offset="+actual+" 时间不足");
                            continue;
                        }
                        var start=nominal?parking:orbit.At(actual-epoch);
                        var job=new SplitDeparture(mu,floor,ceiling,power,start,actual,goal,n,minKick,810);
                        // Keep the proven two-burn solution when available. Otherwise
                        // bisect the prefix energy so the periods close before Newton.
                        bool ok=false;
                        for(int pass=n==2&&k==650&&Math.Abs(rev)<=1?0:1;pass<=1;pass++){
                            ok=job.Solve(pass==1);
                            if(trace!=null)trace("N="+n+" shift="+rev+" seed="+pass+" "+job.Report());
                            if(ok)break;
                        }
                        if(!ok){reason=job.Reason;continue;}
                        if(job.First.Start<earliest){late=true;if(trace!=null)trace("首段准备时间不足");continue;}
                        double cost=0;foreach(var b in job.Burns)cost+=b.Impulse.Len;
                        if(cost>=route.First+100){reason="离轨 Δv 超限";if(trace!=null)trace(reason);continue;}
                        if(best==null||cost<best.Cost)best=new DeparturePlan{Burns=job.Burns,Starts=job.Starts,Pe=job.Pe,Ap=job.Apo,Cost=cost,Lead=lead};
                    }
                    if(best!=null)return best;
                }
            }
            if(late)reason="需要更早出发 · "+reason;
            return null;
        }
    }
}
