using System;
namespace QingLan.Transfers
{
    internal sealed class AeroConfig
    {
        internal bool ByArea {get; private set;}
        internal int Value {get; private set;}
        internal int Passes {get;private set;}
        internal AeroConfig(bool byArea,int value,int passes=0){ByArea=byArea;Value=value;Passes=passes;}
        internal double Coefficient(double tonnes)
        {
            if(!(Value>0&&tonnes>0&&TransferMath.Valid(tonnes)))throw new ArgumentException("请核对有效阻力面积或弹道系数");
            return ByArea?tonnes*1000/Value:Value;
        }
    }
    internal sealed partial class EntryMath
    {
        // Rebuild from the actual osculating exit state. Reserve time to turn before
        // the first raise. The spacecraft must not have to pass through air again.
        internal static double[] TrimCosts(State exit,double gm,double goal,Power engine)
        {
            var result=new double[4];
            for(int i=0;i<2;i++){
                var coast=new CoastArc(exit,gm);
                double dt=i==0?.5*coast.Period-coast.Time:(coast.Period-coast.Time)%coast.Period;
                if(!(coast.Energy<0&&dt>45))throw new InvalidOperationException("抬轨或圆化准备时间不够");
                State x=coast.At(dt);
                var dv=AtApsis(x,gm,i==0?goal:x.R.Len);
                var next=new CoastArc(new State(x.R,x.V+dv),gm);
                if(i==1)engine.Thrust*=PrecisionGuidance.CircularLimit(engine,dv.Len);
                var burn=FiniteBurn.Solve(dt,dv,engine,gm,t=>coast.At(t),t=>next.At(t-dt));
                if(!(burn.Start>45))throw new InvalidOperationException("抬轨或圆化点火过早");
                exit=FiniteBurn.Integrate(coast.At(burn.Start),gm,engine,burn.Impulse.Unit,burn.Duration,160);
                result[i]=burn.Impulse.Len;
                engine.Mass-=engine.Thrust*burn.Duration/engine.Ve;
            }
            var final=new CoastArc(exit,gm);
            result[2]=final.Peri-goal;
            result[3]=-2*gm/final.Energy-final.Peri-goal;
            if(!(final.Energy<0&&Math.Max(Math.Abs(result[2]),Math.Abs(result[3]))<900))
                throw new InvalidOperationException("有限推力预报无法满足圆化精度");
            return result;
        }
        internal static double Tangent(double mu,double r,double opposite)
        {
            if(!(mu>0&&r>0&&opposite>0&&TransferMath.Valid(mu+r+opposite)))
                throw new ArgumentException("目标拱点数据无效");
            return Math.Sqrt(2*mu*opposite/r/(r+opposite));
        }
        internal static V3 AtApsis(State x,double mu,double opposite)
        {
            return x.R.Cross(x.V).Unit.Cross(x.R.Unit)*Tangent(mu,x.R.Len,opposite)-x.V;
        }
        // The final orbit is circular at safeHeight. Choose the deepest admissible
        // corridor with room to raise periapsis even under 10% extra drag.
        internal EntryPlan CircularPlan(double maxRadius,double uncertainty=.10)
        {
            if(!(origin.R.Len>radius+safeHeight&&maxRadius>radius+safeHeight+10000))
                throw new InvalidOperationException("无可用大气捕获走廊");
            if(!(uncertainty>=0&&uncertainty<.8))throw new ArgumentException("阻力误差参数无效");
            double lo=0,hi=top;
            for(int i=0;i<24;i++){
                double mid=(lo+hi)*.5;
                var pass=Predict(mid,1+uncertainty);
                if(pass.Outcome==EntryOutcome.Timeout)throw new InvalidOperationException("穿越预报超时");
                if(pass.Outcome==EntryOutcome.NoExit||pass.Outcome==EntryOutcome.Captured&&pass.Ap<safeHeight+15000)
                    lo=mid;
                else hi=mid;
            }
            // Allow a few metres of targeting error in addition to the drag envelope.
            double aim=hi+Math.Min(40,top*.0004);
            if(!(aim<top))throw new InvalidOperationException("捕获高度越界");
            var plan=new EntryPlan{Nominal=Predict(aim),Strong=Predict(aim-10,1+uncertainty),Weak=Predict(aim+10,1-uncertainty),
                AeroAim=Aim(aim).Len,VacuumAim=Aim(safeHeight).Len};
            if(!plan.Bound)throw new InvalidOperationException("阻力偏差可能导致逃逸或未穿出大气");
            double r=radius+safeHeight;
            plan.Vacuum=Math.Sqrt(energy+2*mu/r)-Math.Sqrt(mu/r);
            plan.WorstNet=double.PositiveInfinity;
            foreach(var pass in new[]{plan.Nominal,plan.Strong,plan.Weak}){
                if(!(pass.Ap>=safeHeight+5000&&pass.Ap+radius<maxRadius&&pass.Lift>0&&pass.G<8&&pass.Q<70&&pass.Minimum>2000))
                    throw new InvalidOperationException("远点、过载、动压或离地余量不合适");
                double close=Tangent(mu,r,radius+pass.Ap)-Math.Sqrt(mu/r);
                double saving=plan.VacuumAim+plan.Vacuum-plan.AeroAim-pass.Lift-close;
                if(pass==plan.Nominal)plan.Net=saving;
                plan.WorstNet=Math.Min(plan.WorstNet,saving);
            }
            if(!(plan.WorstNet>0))throw new InvalidOperationException("大气捕获没有稳定的节省量");
            return plan;
        }
    }
}
