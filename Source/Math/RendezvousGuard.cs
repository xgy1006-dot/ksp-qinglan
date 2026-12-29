using System;

namespace QingLan.Transfers
{
    internal static class RendezvousGuard
    {
        // The near-field pilot takes over separately. Keep the main engine
        // transfer outside the target's protected sphere even between samples.
        internal const double Limit=300;
        // Keep the main engine outside the protected sphere. Allow two
        // seconds for control handover and a 2 m/s terminal error budget.
        internal static double Handover(double accel,double spin){
            if(!(accel>=.015))return 1000;
            double usable=Math.Max(.005,.55*accel-spin*spin*100);
            return Math.Min(1150,Limit+100+4+2/usable);
        }
        internal static bool Clear(State ship,State other,double mu,double seconds,double floor)
        {
            if(!(seconds>0&&floor>0&&mu>0&&ship.R.Len>=floor&&other.R.Len>=floor))return false;
            var c=new CoastArc(ship,mu);var d=new CoastArc(other,mu);
            if(!(Math.Abs(c.Energy)>1e-4&&d.Energy<0&&d.Peri>=floor))return false;
            double next=c.Time>0?c.Period-c.Time:-c.Time;
            if(next<=seconds&&c.Peri<floor)return false;
            double rate=Math.Sqrt(2*mu/(floor*floor*floor));
            double t=0;
            for(int i=0;i<8192;i++){
                var a=c.At(t);var b=d.At(t);
                double r=(a.R-b.R).Len,v=(a.V-b.V).Len;
                if(!(r>Limit&&a.R.Len>=floor&&TransferMath.Valid(v)))return false;
                if(t>=seconds)return true;
                // |g1-g2| <= 2 mu / rmin^3 * |dr|. The relative excursion
                // is bounded by r(cosh(k dt)-1)+v sinh(k dt)/k.
                double gap=r-Limit;
                double dt=Math.Min(Math.Sqrt(.55*gap/r)/rate,.45*gap/Math.Max(v,1e-9));
                if(!(dt>1e-6))return false;
                t=Math.Min(seconds,t+dt);
            }
            return false;
        }
        internal static bool Brake(State start,State target,double mu,Power e,FiniteBurn burn)
        {
            var coast=new CoastArc(target,mu);
            int steps=Math.Max(20,(int)Math.Ceiling(burn.Duration));
            if(!(steps<5000&&burn.Duration>0&&burn.Impulse.Len>0))return false;
            double dt=burn.Duration/steps;
            for(int i=0;i<steps;i++){
                State b=coast.At(i*dt);
                double gap=(start.R-b.R).Len-Limit;
                double gravity=mu/Math.Pow(.95*Math.Min(start.R.Len,b.R.Len),2);
                double m=e.Mass-e.Thrust*dt/e.Ve;
                if(!(m>0&&gap>(start.V-b.V).Len*dt+(gravity+e.Thrust/m)*dt*dt))return false;
                start=FiniteBurn.Integrate(start,mu,e,burn.Impulse.Unit,dt,2);
                e.Mass=m;
            }
            State end=coast.At(burn.Duration);
            return (start.R-end.R).Len>Limit&&(start.R-end.R).Len<1500&&(start.V-end.V).Len<8;
        }
    }
}
