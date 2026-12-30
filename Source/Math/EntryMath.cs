using System;

namespace QingLan.Transfers
{
    internal enum EntryOutcome { NoExit, Captured, Escape, BeyondSOI, Timeout }
    internal sealed class EntryPass
    {
        internal double Duration,Pe,Minimum,Q,G,Ap,Lift,HeatIndex,PeakSpeed;
        internal EntryOutcome Outcome;
        internal State Exit;
        internal double PeakArea,AtPeakG;
    }
    internal sealed class EntryPlan
    {
        internal EntryPass Nominal,Strong,Weak;
        internal double Vacuum,AeroAim,VacuumAim,Net,WorstNet;
        internal bool Bound {get{return Nominal.Outcome==EntryOutcome.Captured&&Strong.Outcome==EntryOutcome.Captured&&Weak.Outcome==EntryOutcome.Captured;}}
    }
    // Inertial SI vectors. The signed spin vector is defined by v_air = spin x r.
    // Ballistic coefficient is mass in kg divided by effective drag area in m².
    internal sealed partial class EntryMath
    {
        readonly double radius,mu,top,soi,energy,beta,safeHeight;
        readonly double[] rho;
        readonly Func<double,double,double,double> area;
        readonly V3 spin,peri,along;
        readonly State origin;
        internal readonly double CurrentPe;
        internal EntryMath(double r,double gm,double depth,double sphere,V3 rotation,double[] density,
                           double ballistic,State approach,double finalPe=0,Func<double,double,double,double> areaModel=null,bool boundPass=false)
        {
            area=areaModel;origin=approach;radius=r;mu=gm;safeHeight=Math.Max(depth+10000,finalPe);top=depth;soi=sphere;spin=rotation;rho=density;beta=ballistic;
            V3 x=approach.R,v=approach.V,h=x.Cross(v);
            energy=v.Dot(v)-2*mu/x.Len;
            if(!(radius>0&&mu>0&&top>0&&soi>radius+top&&beta>0&&rho!=null&&rho.Length>=3&&
                x.Len>=radius+top&&h.Len>1&&(boundPass?energy<0:x.Dot(v)<0&&energy>0)&&
                TransferMath.Valid(radius+mu+top+soi+beta+spin.Len+energy+h.Len)))
                throw new ArgumentException("仅供进入引力范围后、大气层外的双曲线来向使用");
            foreach(double d in rho)if(!(d>=0&&TransferMath.Valid(d)))throw new ArgumentException("大气曲线无效");
            var eccentric=v.Cross(h)/mu-x.Unit;
            peri=boundPass&&eccentric.Len<1e-10?x.Unit:eccentric.Unit;along=h.Unit.Cross(peri);
            CurrentPe=h.Dot(h)/mu/(1+eccentric.Len)-radius;
        }
        double Density(double alt)
        {
            if(alt>=top)return 0;
            double index=Math.Max(0,alt)*(rho.Length-1)/top;
            int i=Math.Min(rho.Length-2,(int)index);
            return rho[i]+(rho[i+1]-rho[i])*(index-i);
        }
        // At a common position outside the atmosphere rotate the velocity
        // without changing orbital energy. Rebuild the incoming apsidal bearing.
        internal V3 Aim(double pe)
        {
            double rp=radius+pe,r=origin.R.Len;
            if(energy<=0||r<rp||rp<=0)throw new ArgumentException("当前高度不足以改瞄该近点");
            double speed2=energy+2*mu/r,vt=Math.Sqrt(rp*(rp*energy+2*mu))/r;
            return origin.R.Cross(origin.V).Unit.Cross(origin.R.Unit)*vt
                -origin.R.Unit*Math.Sqrt(Math.Max(0,speed2-vt*vt))-origin.V;
        }
        internal State Boundary(double pe)
        {
            if(!(energy>0&&pe>-radius&&pe<top))throw new ArgumentException("近点不在可预报范围");
            double rp=radius+pe,r=radius+top,e=1+rp*energy/mu,p=rp*(1+e);
            double c=(p/r-1)/e,s=-Math.Sqrt(Math.Max(0,1-c*c));
            V3 x=peri,y=along;
            if(origin.R.Len>radius+safeHeight){
                V3 v=origin.V+Aim(pe);
                x=(v.Cross(origin.R.Cross(v))/mu-origin.R.Unit).Unit;
                y=origin.R.Cross(v).Unit.Cross(x);
            }
            return new State((x*c+y*s)*r,(y*(e+c)-x*s)*Math.Sqrt(mu/p));
        }
        V3 A(V3 x,V3 v,double k,EntryPass log)
        {
            double r=x.Len,alt=r-radius;
            V3 air=v-spin.Cross(x);
            double speed=air.Len,d=Density(alt),q=.5*d*speed*speed;
            // With a dynamic area law, beta holds mass in kg (k=scale/mass).
            double a=area==null?1:area(alt,speed,d);
            k*=a;
            if(log!=null){
                if(q*k>log.G*9.80665){log.PeakArea=a;log.AtPeakG=alt;}
                log.Q=Math.Max(log.Q,q*.001);
                log.G=Math.Max(log.G,q*k/9.80665);
                log.Minimum=Math.Min(log.Minimum,alt);
                log.PeakSpeed=Math.Max(log.PeakSpeed,speed);
                log.HeatIndex=Math.Max(log.HeatIndex,Math.Sqrt(d)*speed*speed*speed*1e-9);
            }
            return x*(-mu/(r*r*r))-air*(.5*k*d*speed);
        }
        internal EntryPass Predict(double pe,double scale=1,double step=.2)
        {
            if(!(scale>=0&&step>0&&step<=2&&TransferMath.Valid(scale)))throw new ArgumentException();
            return IntegrateAir(Boundary(pe),pe,scale,step);
        }
        internal EntryPass FromApoapsis(State ap,double pe,double scale=1,double massRatio=1,double step=.2)
        {
            double ra=ap.R.Len,rp=radius+pe,r=radius+top;
            if(!(ra>r&&rp<r&&rp>radius&&massRatio>0&&scale>0&&step>0&&step<=2))throw new ArgumentException("再次穿越参数无效");
            double e=(ra-rp)/(ra+rp),p=rp*(1+e),c=(p/r-1)/e,s=-Math.Sqrt(Math.Max(0,1-c*c));
            V3 u=ap.R.Unit*(-1),v=ap.R.Cross(ap.V).Unit.Cross(u);
            State entry=new State((u*c+v*s)*r,(v*(e+c)-u*s)*Math.Sqrt(mu/p));
            return IntegrateAir(entry,pe,scale/massRatio,step);
        }
        internal EntryPass IntegrateAir(State input,double pe,double scale,double step,Action<double,double,double> sample=null)
        {
            V3 x=input.R,v=input.V;
            var run=new EntryPass{Pe=pe,Minimum=top};
            double k=scale/beta;
            for(double t=0;t<4800;t+=step){
                double r=x.Len;
                if(sample!=null){run.Duration=t;run.Exit=new State(x,v);}
                if(r<=radius){run.Outcome=EntryOutcome.NoExit;return run;}
                if(t>0&&r>=radius+top&&x.Dot(v)>0){
                    double en=v.Dot(v)-2*mu/r;
                    if(en>=0){run.Outcome=EntryOutcome.Escape;return run;}
                    V3 h=x.Cross(v);
                    double ra=mu/(-en)*(1+(v.Cross(h)/mu-x.Unit).Len);
                    run.Duration=t;run.Exit=new State(x,v);
                    run.Ap=ra-radius;
                    if(ra>=soi){run.Outcome=EntryOutcome.BeyondSOI;return run;}
                    if(run.Ap<safeHeight){run.Outcome=EntryOutcome.NoExit;return run;}
                    run.Lift=Speed(ra,radius+safeHeight)-h.Len/ra;
                    run.Outcome=EntryOutcome.Captured;return run;
                }
                if(sample!=null)sample(Density(r-radius),(v-spin.Cross(x)).Len,step);
                V3 a=A(x,v,k,run),v2=v+a*(step*.5);
                V3 b=A(x+v*(step*.5),v2,k,null),v3=v+b*(step*.5);
                V3 c=A(x+v2*(step*.5),v3,k,null),v4=v+c*step;
                V3 d=A(x+v3*step,v4,k,null);
                x+=(v+(v2+v3)*2+v4)*(step/6);
                v+=(a+(b+c)*2+d)*(step/6);
            }
            run.Outcome=EntryOutcome.Timeout;return run;
        }
        double Speed(double r,double other){return Math.Sqrt(2*mu*other/r/(r+other));}
        internal EntryPlan Fallback(double target)
        {
            // Prefer the first smaller apoapsis within the sampled drag envelope.
            for(int i=0;i<4;i++){
                target=safeHeight+.65*(target-safeHeight);
                EntryPlan p;
                try{p=Solve(target);}catch(InvalidOperationException){continue;}
                if(p.Bound)return p;
            }
            return null;
        }
        internal EntryPlan Solve(double target)
        {
            if(!(target>safeHeight&&target+radius<soi))throw new ArgumentException("目标远点超出可计算范围");
            double lo=0,hi=top;
            EntryPass result=null;
            for(int i=0;i<32;i++){
                var run=Predict(.5*(lo+hi));
                if(run.Outcome==EntryOutcome.Timeout)throw new InvalidOperationException("穿越时间超过预报范围");
                if(run.Outcome==EntryOutcome.NoExit||run.Outcome==EntryOutcome.Captured&&run.Ap<target)lo=run.Pe;
                else hi=run.Pe;
                if(run.Outcome==EntryOutcome.Captured&&(result==null||Math.Abs(run.Ap-target)<Math.Abs(result.Ap-target)))result=run;
                if(result!=null&&Math.Abs(result.Ap-target)<1)break;
            }
            if(result==null||Math.Abs(result.Ap-target)>100)throw new InvalidOperationException("未找到能达到目标远点的弹道");
            double safe=radius+safeHeight;
            var plan=new EntryPlan{Nominal=result,Strong=Predict(result.Pe,1.10),Weak=Predict(result.Pe,.90),
                Vacuum=Math.Sqrt(energy+2*mu/safe)-Speed(safe,radius+target),Net=double.NaN,WorstNet=double.NaN};
            if(origin.R.Len>safe){
                plan.VacuumAim=Aim(safeHeight).Len;
                plan.AeroAim=Aim(result.Pe).Len;
                Func<EntryPass,double> saving=pass=>plan.Vacuum+plan.VacuumAim-plan.AeroAim-pass.Lift
                    -Math.Abs(Speed(safe,radius+pass.Ap)-Speed(safe,radius+target));
                plan.Net=saving(result);
                if(plan.Bound)plan.WorstNet=Math.Min(plan.Net,Math.Min(saving(plan.Weak),saving(plan.Strong)));
            }
            return plan;
        }
    }
}
