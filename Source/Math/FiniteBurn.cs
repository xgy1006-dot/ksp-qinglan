using System;

namespace QingLan.Transfers
{
    // All times are UT seconds, distances m, velocities m/s. Thrust kN, mass tonnes.
    public struct Power
    {
        public double Mass,Thrust,Isp;
        public double Ve {get{return Isp*9.80665;}}
        public double Accel {get{return Thrust/Mass;}}
        public double Time(double dv){return TransferMath.BurnTime(Mass,Thrust,Isp,dv);}
        public double Lead(double dv)
        {
            // Acceleration-weighted centroid of the burn measured from ignition.
            double x=dv/Ve;
            if(x<.0001)return Time(dv)*(.5+x/12);
            return Ve/Accel*(1-(1-Math.Exp(-x))/x);
        }
    }
    public sealed class FiniteBurn
    {
        public double Start,Duration,PositionMiss,SpeedMiss;
        public V3 Impulse;
        static V3 Acc(V3 r,double mu,Power power,V3 dir,double t)
        {
            double l=r.Len;
            return r*(-mu/(l*l*l))+dir*(power.Thrust/(power.Mass-power.Thrust*t/power.Ve));
        }
        public static State Integrate(State a,double mu,Power power,V3 dir,double dt,int steps)
        {
            if(!(steps>0 && dt>=0 && mu>0 && power.Mass>dt*power.Thrust/power.Ve))
                throw new ArgumentException("推进参数无效");
            double h=dt/steps;
            for(int i=0;i<steps;i++){
                double t=i*h;
                V3 r=a.R,v=a.V;
                V3 k1=Acc(r,mu,power,dir,t),w2=v+k1*(h*.5);
                V3 k2=Acc(r+v*(h*.5),mu,power,dir,t+h*.5),w3=v+k2*(h*.5);
                V3 k3=Acc(r+w2*(h*.5),mu,power,dir,t+h*.5),w4=v+k3*h;
                V3 k4=Acc(r+w3*h,mu,power,dir,t+h);
                a=new State(r+(v+w2*2+w3*2+w4)*(h/6),v+(k1+k2*2+k3*2+k4)*(h/6));
            }
            return a;
        }
        // Propagate only a fraction of a physics tick about the same ignition state.
        // This avoids subtracting two independently reconstructed distant KSP conics.
        public static State Near(State x,double mu,double dt)
        {
            double r=x.R.Len;
            if(!(r>0&&mu>0&&Math.Abs(dt)<=.021&&Math.Abs(dt)*x.V.Len/r<.001))
                throw new ArgumentException("局部轨道步长超限");
            V3 gravity=x.R*(-mu/(r*r*r));
            V3 jerk=(x.V-x.R*(3*x.R.Dot(x.V)/(r*r)))*(-mu/(r*r*r));
            return new State(x.R+x.V*dt+gravity*(dt*dt*.5),x.V+gravity*dt+jerk*(dt*dt*.5));
        }
        public static FiniteBurn Solve(double ut,V3 dv,Power power,double mu,
            Func<double,State> before,Func<double,State> after)
        {
            if(!(dv.Len>0 && power.Thrust>0 && power.Mass>0 && power.Isp>0))
                throw new ArgumentException("推力或速度增量无效");
            double lead=power.Lead(dv.Len);
            for(int i=0;i<9;i++){
                double duration=power.Time(dv.Len),t=ut-lead;
                State initial=before(t),goal=after(t+duration);
                if(!(duration>0 && duration*Math.Sqrt(mu/Math.Pow(initial.R.Len,3))<.65))
                    throw new ArgumentException("燃烧弧过长，请拆分节点或提高推力");
                State predicted=Integrate(initial,mu,power,dv.Unit,duration,48);
                V3 dr=goal.R-predicted.R,dvNext=goal.V-predicted.V;
                double shift=dr.Dot(dv.Unit)/dv.Len;
                // For sub-frame impulses, dividing sub-mm position roundoff by
                // a tiny delta-v makes the apparent time shift ill-conditioned.
                // Keep the speed check and require an absolute position bound.
                bool tiny=duration<=.02 && dv.Len<=.1 && dr.Len<.001;
                if(dvNext.Len<1e-5 && (Math.Abs(shift)<.0001 || tiny))
                    return new FiniteBurn{Start=t,Duration=duration,Impulse=dv,
                        PositionMiss=dr.Len,SpeedMiss=dvNext.Len};
                lead+=shift;
                if(!(lead>=0 && lead<=duration))break;
                dv+=dvNext;
            }
            throw new ArgumentException("有限推力迭代未收敛");
        }
    }
}
