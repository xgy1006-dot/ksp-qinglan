using System;

namespace QingLan.Transfers
{
    public static class PrecisionGuidance
    {
        // Reserve wheel authority for attitude tracking. Never request thrust
        // above the player's configured engine limit.
        public static double Cap(double momentFraction)
        {
            if(!(momentFraction>=0))return 0;
            return momentFraction<=.68?1:.68/momentFraction;
        }
        // Let the pointing loop settle during circularization without stretching
        // a high-delta-v capture by more than the short precision window.
        public static double CircularLimit(Power available,double dv)
        {
            return Math.Min(1,Math.Max(2.0/available.Accel,available.Time(dv)/30.0));
        }
        public const double StopSpeed=.000025;
        public static double Fraction(double along,double acceleration,double dt)
        {
            if(!(along>StopSpeed && acceleration>0 && dt>0))return 0;
            // Limit a physics step to 55% of the outstanding impulse in the tail.
            return Math.Min(1,.55*along/(acceleration*dt));
        }
        public static V3 Aim(V3 nominal,V3 error,double left,double accel)
        {
            V3 side=error-nominal*error.Dot(nominal);
            double denom=Math.Max(1.6*accel,.65*left);
            if(!(denom>0))return nominal;
            return (nominal+side/Math.Max(denom,side.Len/.012)).Unit;
        }
        // Predict where the remaining powered arc will finish. Compare at the
        // same UT so that normal gravity turning is not treated as pointing error.
        public static V3 Predict(State current,Power engine,V3 nominal,double seconds,
            double mu,State target,bool circular)
        {
            State predicted=FiniteBurn.Integrate(current,mu,engine,nominal,seconds,8);
            V3 wanted=target.V;
            if(circular)
                wanted=target.R.Cross(target.V).Unit.Cross(predicted.R.Unit).Unit*
                    TransferMath.Circular(mu,predicted.R.Len);
            return wanted-predicted.V;
        }
    }
}
