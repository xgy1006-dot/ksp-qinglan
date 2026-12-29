using System;

namespace QingLan.Handbook
{
    // SI except where the function name explicitly states otherwise.
    public static class MathCore
    {
        public static bool Finite(double n) {return !double.IsInfinity(n) && !double.IsNaN(n);}
        static void Require(bool ok) {if (!ok) throw new ArgumentOutOfRangeException();}
        public static double QkPa(double rho, double speed)
        {
            Require(rho>=0 && speed>=0 && Finite(rho+speed));
            return rho*speed*speed/2000.0;
        }
        // Same central body, circular coplanar prograde endpoints, instantaneous burns.
        public static void Hohmann(double mu, double r1, double r2, out double burn1,
            out double burn2, out double seconds, out double leadRadians)
        {
            Require(mu>0 && r1>0 && r2>0 && Finite(mu+r1+r2));
            double a=(r1+r2)*.5;
            burn1=Math.Sqrt(mu/r1)*(Math.Sqrt(r2/a)-1);
            burn2=Math.Sqrt(mu/r2)*(1-Math.Sqrt(r1/a));
            seconds=Math.PI*Math.Sqrt(a*a*a/mu);
            leadRadians=Math.PI-seconds*Math.Sqrt(mu/(r2*r2*r2));
        }
        // One isolated negative-to-positive zero of d(distance squared)/dt divided by 2.
        // Caller handles segment boundaries, multiple roots, endpoint zeros and flat intervals.
        public static bool RefineMinimum(Func<double,double> g, double lo, double hi,
            double secondsTolerance, out double t)
        {
            t=double.NaN;
            if (g==null || !(hi>lo && secondsTolerance>0) ||
                !Finite(lo) || !Finite(hi) || !Finite(secondsTolerance)) return false;
            double a=g(lo), b=g(hi);
            if (!Finite(a) || !Finite(b) || !(a<0 && b>0)) return false;
            for(int k=0;k<80;k++)
            {
                double m=lo+.5*(hi-lo);
                if (!Finite(m))return false;
                double f=g(m);
                if (!Finite(f))return false;
                if (hi-lo<=secondsTolerance || f==0){t=m;return true;}
                if (m==lo || m==hi)return false;
                if (f<0)lo=m;else hi=m;
            }
            return false;
        }
        public static double StopMetres(double closingSpeed,double minBrake,double delay,double reserve)
        {
            Require(closingSpeed>=0 && minBrake>0 && delay>=0 && reserve>=0 &&
                Finite(closingSpeed+minBrake+delay+reserve));
            return closingSpeed*delay+closingSpeed*closingSpeed/(2*minBrake)+reserve;
        }
    }
}
