using System;
using System.Collections.Generic;

namespace QingLan.Transfers
{
    // Relative times, SI units. The aim point stays below the orbiter, even at zero phase error.
    internal sealed class ReturnWindow
    {
        internal double Delay,Duration,Cost,Insert,Match;
        // The final throttle pulse can be offset by gravity before the next physics sample.
        internal bool AtCutoff(double horizontal){return horizontal>=Speed-.01;}
        internal double Speed,Turn,Pitch,Throttle,Floor,AscentTime,StandOff,Reserve;
        internal State Local;
        internal double Elapsed;
        internal static V3 Spin(V3 p,double a){
            return new V3(p.X*Math.Cos(a)-p.Y*Math.Sin(a),p.Y*Math.Cos(a)+p.X*Math.Sin(a),p.Z);
        }
        internal State Aim(State mother){
            return new State(mother.R-mother.R.Unit*StandOff,mother.V);
        }
        internal static Arc Intercept(double mu,State ship,State target,double dt,double floor,List<Arc> arcs){
            TransferMath.Solve(mu,ship.R,target.R,ship.R.Cross(ship.V),dt,0,arcs);
            double best=double.PositiveInfinity;Arc choice=new Arc();
            foreach(var a in arcs){
                double cost=(a.Start-ship.V).Len+(a.End-target.V).Len;
                if(a.MinR>=floor&&cost<best){best=cost;choice=a;}
            }
            return choice;
        }
        // Integrate a gravity turn in a local inertial plane. The command
        // precedes the estimated actuator response by 0.4 s.
        State Preview(double radius,double mu,Power engine,double east,out double dv){
            var s=new State(new V3(radius,0,0),new V3(0,east,0));
            double t=0,m0=engine.Mass;
            engine.Thrust*=Throttle;
            while(t<600){
                V3 u=s.R.Unit,x=new V3(-u.Y,u.X,0);
                double left=Speed-s.V.Dot(x);
                if(left<.01)break;
                double angle=Math.Min(Pitch,Math.Max(0,t-Turn-.4)*.45);
                double dt=Math.Min(.1,left/engine.Accel);
                s=FiniteBurn.Integrate(s,mu,engine,u*Math.Cos(angle)+x*Math.Sin(angle),dt,1);
                engine.Mass-=engine.Thrust*dt/engine.Ve;t+=dt;
                if(s.R.Len<radius-1||engine.Mass<.02*m0)throw new InvalidOperationException("上升轨迹越界");
            }
            if(t>=600)throw new InvalidOperationException("推力不足，无法完成上升");
            AscentTime=t;Elapsed=t+40;
            dv=engine.Ve*Math.Log(m0/engine.Mass);
            return s;
        }
        internal static ReturnWindow Solve(V3 site,double spin,double mu,double surface,Power engine,State mother,double budget,
            double standOff=180,double terrain=0)
        {
            var coast=new CoastArc(mother,mu);
            double r=site.Len,g=mu/(r*r),vc=Math.Sqrt(mu/r);
            if(!(r>=surface&&mu>0&&surface>0&&engine.Accel>1.4*g&&engine.Ve>0&&
                coast.Energy<0&&coast.Peri>r+standOff+1000&&TransferMath.Valid(spin)&&budget>0))
                throw new InvalidOperationException("检查推重比、目标轨道和起飞高度");
            var pole=mother.R.Cross(mother.V).Unit;
            double east=spin*r*pole.Z;
            double a=-mu/coast.Energy,half=Math.PI*Math.Sqrt(Math.Pow((r+a)/2,3)/mu);
            double climb=coast.Peri-r;
            var q=new ReturnWindow{StandOff=standOff,
                Speed=vc*(1+.49*(Math.Sqrt(2*a/(r+a))-1)),
                Throttle=Math.Min(1,Math.Max(vc/40,3*g)/engine.Accel),
                Reserve=Math.Max(25,.09*vc)};
            q.Turn=Math.Max(2,Math.Min(45,.15*engine.Time(q.Speed-east)/q.Throttle));
            double baseCost=0;
            double low=1.05,high=1.9;
            State cut=new State();
            double targetRise=Math.Min(vc*.06,climb/160);
            for(int j=0;j<12;j++){
                q.Pitch=(low+high)*.5;
                cut=q.Preview(r,mu,engine,east,out baseCost);
                if(cut.R.Unit.Dot(cut.V)>targetRise)low=q.Pitch;else high=q.Pitch;
            }
            if(!(cut.R.Unit.Dot(cut.V)>0&&cut.R.Len>r+Math.Min(300,.01*climb)&&baseCost+q.Reserve<budget))
                throw new InvalidOperationException("无法安全关机或主推进剂不足");
            q.Local=new CoastArc(cut,mu).At(40);
            q.Floor=Math.Max(terrain+surface,r+Math.Min(.04*climb,.7*(q.Local.R.Len-r)));
            double first=Math.Max(q.Elapsed+360,half*.40),last=half*1.17;
            if(last<=first)throw new InvalidOperationException("目标过低，修正时间不足");
            var arcs=new List<Arc>();
            double best=double.PositiveInfinity;
            double horizon=Math.Min(60*coast.Period,2*Math.PI/Math.Abs(spin)+coast.Period);
            double stride=Math.Max(horizon/5200,Math.Min(30,coast.Period/135));
            Action<double,double> test=(delay,time)=>{
                if(delay<60||delay>horizon||time<first||time>last)return;
                var u=Spin(site.Unit,spin*delay);
                if(Math.Abs(u.Dot(pole))>.145)return;
                var aim=q.Aim(coast.At(delay+time));
                V3 n=u.Cross(aim.R.Unit);
                if(n.Len<.07||n.Unit.Dot(pole)<.97)return;
                V3 x=n.Unit.Cross(u);
                var local=q.Local;
                var start=new State(u*local.R.X+x*local.R.Y,u*local.V.X+x*local.V.Y);
                Arc arc=Intercept(mu,start,aim,time-q.Elapsed,q.Floor,arcs);
                if(arc.Start.Len<1)return;
                double insert=(arc.Start-start.V).Len,match=(arc.End-aim.V).Len;
                double cost=baseCost+insert+match;
                double rank=cost+delay/2400;
                if(insert>.25*vc||match>.25*vc||cost+q.Reserve>budget||rank>=best||
                    engine.Lead(insert)>20||engine.Lead(match)>65)return;
                best=rank;q.Delay=delay;q.Duration=time;q.Cost=cost;q.Insert=insert;q.Match=match;
            };
            double dtime=(last-first)/24;
            for(double delay=60;delay<=horizon;delay+=stride)
                for(int k=0;k<=24;k++)test(delay,first+k*dtime);
            if(q.Duration==0)throw new InvalidOperationException("未找到满足燃料、轨道面和净空条件的窗口");
            for(int pass=0;pass<4;pass++){
                stride/=5;dtime/=5;
                double d=q.Delay,t=q.Duration;
                for(int i=-6;i<=6;i++)for(int j=-6;j<=6;j++)test(d+i*stride,t+j*dtime);
            }
            return q;
        }
    }
}
