using System;

namespace QingLan.Transfers
{
    // Shoot finite burns separated by one elliptical revolution each. All times are
    // relative to the planned hyperbolic periapsis, avoiding loss of UT precision.
    internal sealed class SplitDeparture
    {
        internal FiniteBurn First,Second;
        internal string Reason="Newton 未收敛";
        double residual,kickValue,period;
        int iteration;
        internal string Report(){
            double w=Math.Sqrt(gm/(floor*floor*floor));
            return string.Format("offset={0:F3} iter={1} cost={2:G4} kick={3:F3} period={4:F2} Pe={5:F1} Ap={6:F1} arc={7:F5}/{8:F5} dv={9:F3} result={10}",
              phase,iteration,residual,kickValue,period,Peri,Ap,First==null?0:First.Duration*w,Second==null?0:Second.Duration*w,
              Second==null?0:kickValue+Second.Impulse.Len,Reason);
        }
        internal State AfterFirst,AfterSecond;
        internal double Peri,Ap;
        internal readonly int Count;
        internal readonly FiniteBurn[] Burns;
        internal readonly State[] Starts;
        internal readonly double[] Pe,Apo;
        readonly double lower,upper;
        readonly double gm,floor,ceiling,phase;
        readonly Power engine;
        readonly CoastArc goal,park;
        readonly V3 radial,axis,difference;
        internal static bool Needed(Power e,double mu,double radius,double dv){
            return e.Time(dv)*Math.Sqrt(mu/(radius*radius*radius))>=.60;
        }
        internal static double LeadTime(double mu,double radius,V3 delta,V3 tangent)
        {
            V3 v=tangent*TransferMath.Circular(mu,radius)+delta.Unit*650;
            double a=1/(2/radius-v.Dot(v)/mu);
            return a>radius?TransferMath.Period(mu,a):double.NaN;
        }
        internal SplitDeparture(double mu,double min,double max,Power power,State atPhase,double offset,State target,int count=2,double minKick=380,double maxKick=810)
        {
            Count=count;lower=minKick;upper=maxKick;
            Burns=new FiniteBurn[count];Starts=new State[count];Pe=new double[count-1];Apo=new double[count-1];
            gm=mu;floor=min;ceiling=max;engine=power;phase=offset;
            park=new CoastArc(atPhase,mu);goal=new CoastArc(target,mu);
            radial=atPhase.R.Unit;axis=atPhase.R.Cross(atPhase.V).Unit;
            difference=target.V-atPhase.V;
        }
        static double Cost(double[] f){
            double n=0;if(f==null)return double.PositiveInfinity;
            foreach(double v in f)n+=v*v;
            return TransferMath.Valid(n)?n:double.PositiveInfinity;
        }
        static State Fire(Power e,double mu,State start,FiniteBurn plan)
        {
            plan.Duration=e.Time(plan.Impulse.Len);
            return FiniteBurn.Integrate(start,mu,e,plan.Impulse.Unit,plan.Duration,96);
        }
        // Prefix impulses share a direction. Equal propellant increments equalise
        // their burn times. The last impulse, epoch and last coast are free variables.
        double[] Evaluate(double[] x)
        {
            double kick=650+40*x[0];kickValue=kick;
            if(!(kick>lower&&kick<upper)){Reason="抬升量超界 "+lower+".."+upper;return null;}
            V3 dir=(difference.Unit+radial*(x[1]*.06)+axis*(x[2]*.06)).Unit;
            double centre=phase+x[3]*5,used=0;
            Power e=engine;
            CoastArc drift=park;
            double epoch=phase;
            for(int i=0;i<Count-1;i++){
                double next=i==Count-2?kick:-engine.Ve*Math.Log(1-(1-Math.Exp(-kick/engine.Ve))*(i+1)/(Count-1));
                double part=next-used;
                var burn=Burns[i]=new FiniteBurn{Start=centre-e.Lead(part),Impulse=dir*part};
                Starts[i]=drift.At(burn.Start-epoch);
                var end=Fire(e,gm,Starts[i],burn);
                if(i==0){First=burn;AfterFirst=end;}
                drift=new CoastArc(end,gm);
                period=drift.Period;
                if(!(drift.Energy<0&&period<30000)){Reason=drift.Energy>=0?"提前逃逸":"周期超限";return null;}
                Peri=Pe[i]=drift.Peri;Ap=Apo[i]=-2*gm/drift.Energy-Peri;
                epoch=burn.Start+burn.Duration;
                centre+=period;
                e.Mass*=Math.Exp(-part/e.Ve);used=next;
            }
            V3 command=difference-dir*kick+new V3(x[4],x[5],x[6])*50;
            double t2=x[7]*10-e.Lead(command.Len);
            Second=Burns[Count-1]=new FiniteBurn{Start=t2,Impulse=command};
            double actual=centre-e.Lead(command.Len)+x[8]*10;
            var b=Starts[Count-1]=drift.At(actual-epoch);
            AfterSecond=Fire(e,gm,b,Second);
            State refEnd=goal.At(t2+Second.Duration);
            V3 r=(AfterSecond.R-refEnd.R)/300,v=AfterSecond.V-refEnd.V;
            return new[]{r.X,r.Y,r.Z,v.X,v.Y,v.Z,(actual-t2)*2};
        }
        string CheckPlan(){
            double w=Math.Sqrt(gm/(floor*floor*floor)),sum=0;
            for(int i=0;i<Count;i++){
                var burn=Burns[i];
                if(!(burn.Duration*w<.65))return "第 "+(i+1)+" 段燃烧弧 "+(burn.Duration*w)+" ≥ 0.65 rad";
                if(i>0&&!(burn.Start-Burns[i-1].Start-Burns[i-1].Duration>240))return "滑行不足 240 s";
                if(i<Count-1){
                    if(!(Pe[i]>floor))return "近点不足";
                    if(!(Apo[i]<ceiling&&Apo[i]>(i==0?park.Peri:Apo[i-1])))return "远点超限或未抬升";
                }
                sum+=burn.Impulse.Len;
            }
            return sum<difference.Len+100?"ok":"总 Δv 超限";
        }
        // A slightly earlier first kick may save plane-change losses. The second
        // burn still targets exactly the same departure epoch and escape state.
        internal static SplitDeparture Choose(double mu,double min,double max,Power power,State atPhase,
            double offset,State target,double earliest,Action<string> trace=null)
        {
            var orbit=new CoastArc(atPhase,mu);
            SplitDeparture best=null;
            double cost=double.PositiveInfinity;
            foreach(double shift in new[]{0.0,-orbit.Period}){
                if(offset+shift<earliest){if(trace!=null)trace("N=2 shift="+shift+" earliest="+earliest+" 时间不足");continue;}
                var job=new SplitDeparture(mu,min,max,power,atPhase,offset+shift,target);
                bool ok=job.Solve();
                if(ok&&job.First.Start<earliest){job.Reason="首段早于最早时间 "+earliest;ok=false;}
                if(trace!=null)trace("N=2 shift="+shift+" "+job.Report());
                if(!ok)continue;
                double total=job.First.Impulse.Len+job.Second.Impulse.Len;
                if(total<cost){cost=total;best=job;}
            }
            return best;
        }
        internal bool Solve(bool seed=false)
        {
            Reason="Newton 未收敛";var x=new double[9];var max=new double[9];var jac=new double[7,9];
            if(seed){
                double lo=lower+.01,hi=upper-.01;
                for(int j=0;j<23;j++){
                    double k=(lo+hi)*.5;
                    x[0]=(k-650)/40;
                    var f=Evaluate(x);
                    if(f==null||f[6]>0)hi=k;else lo=k;
                }
            }
            Reason="Newton 未收敛";double lambda=1e-5;
            for(int i=0;i<110;i++){
                iteration=i;var f=Evaluate(x);double cost=Cost(f);residual=cost;
                if(f==null)return false;
                if(cost<1e-9||(i==109&&cost<.0004)){
                    Reason=CheckPlan();
                    return Reason=="ok";
                }
                for(int k=0;k<9;k++){
                    double save=x[k];x[k]+=1e-5;
                    var next=Evaluate(x);x[k]=save;if(next==null)return false;
                    for(int j=0;j<7;j++)jac[j,k]=(next[j]-f[j])*1e5;
                }
                bool accepted=false;
                for(int k=0;k<9;k++){
                    var step=AssistSearch.Direction(jac,f,x,max,lambda);if(step==null){Reason="Newton 奇异矩阵";return false;}
                    double scale=1;
                    foreach(double d in step)scale=Math.Max(scale,Math.Abs(d)/2);
                    var y=new double[9];
                    for(int j=0;j<9;j++)y[j]=x[j]+step[j]/scale;
                    if(Cost(Evaluate(y))<cost){accepted=true;x=y;lambda=Math.Max(1e-12,lambda*.15);break;}
                    lambda*=10;
                }
                if(!accepted){Evaluate(x);Reason="Newton 无下降方向";return false;}
            }
            return false;
        }
        // Recompute from the measured ellipse immediately before the second burn.
        // Match all three outgoing velocity components at the actual SOI crossing.
        internal static FiniteBurn Refit(State ignition,Power power,double mu,double soi,V3 aim,V3 seed)
        {
            var plan=new FiniteBurn{Impulse=seed};
            for(int i=0;i<12;i++){
                var arc=new CoastArc(Fire(power,mu,ignition,plan),mu);
                if(!(arc.Energy>1&&arc.Time>0&&plan.Duration*Math.Sqrt(mu/Math.Pow(ignition.R.Len,3))<.65))return null;
                V3 error=aim-arc.At(arc.AtRadius(soi)-arc.Time).V;
                if(error.Len<.00001)return plan;
                if(!(error.Len<100))return null;
                var jac=new double[3,3];
                for(int j=0;j<3;j++){
                    V3 dv=new V3(j==0?.001:0,j==1?.001:0,j==2?.001:0);
                    var trial=new FiniteBurn{Impulse=plan.Impulse+dv};
                    var c=new CoastArc(Fire(power,mu,ignition,trial),mu);
                    V3 d=(c.At(c.AtRadius(soi)-c.Time).V-aim+error)*1000;
                    jac[0,j]=d.X;jac[1,j]=d.Y;jac[2,j]=d.Z;
                }
                var dx=AssistSearch.Direction(jac,new[]{-error.X,-error.Y,-error.Z},new double[3],new double[3],1e-11);
                if(dx==null)return null;
                plan.Impulse+=new V3(dx[0],dx[1],dx[2]);
                if(!((plan.Impulse-seed).Len<40))return null;
            }
            return null;
        }
    }
}
