using System;

namespace QingLan
{
    public struct Sample
    {
        public double Alt, Agl, Speed, Climb, Heading, Pitch, Bank, Alpha, Q;
        public bool Valid
        {
            get
            {
                return !double.IsNaN(Alt+Agl+Speed+Climb+Heading+Pitch+Bank+Alpha+Q)
                    && !double.IsInfinity(Alt+Agl+Speed+Climb+Heading+Pitch+Bank+Alpha+Q)
                    && Speed >= 0 && Q >= 0 && Math.Abs(Climb) <= Speed+1;
            }
        }
    }

    // All angles are degrees. Positive pitch is nose up, positive bank is right wing down.
    public sealed class Guidance
    {
        public double TargetAlt, TargetHeading;
        public bool Turn;
        public bool Wing;
        public double PitchOut, RollOut, DesiredBank, DesiredClimb;
        double lastPitch, lastBank, pitchRate, rollRate, trim, alphaTrim;
        const double Deg = 180 / Math.PI;

        public static double Clamp(double x,double limit) {return Math.Max(-limit, Math.Min(x,limit));}
        public static double Wrap(double x) {return (x%360 + 360)%360;}
        public static double Delta(double x) {return Wrap(x+180)-180;}
        public static bool Manual(float pitch, float roll, float yaw)
        {
            return Math.Abs(pitch)>.055 || Math.Abs(roll)>.055 || Math.Abs(yaw)>.055;
        }

        public Guidance(Sample x, bool turn, bool wing=false)
        {
            lastPitch=x.Pitch;
            lastBank=x.Bank;
            TargetAlt=x.Alt;
            TargetHeading=x.Heading;
            Turn=turn;
            Wing=wing;
            if(Wing)trim=.235;
            alphaTrim=Clamp(x.Alpha,7);
        }

        public void Step(Sample x, double dt)
        {
            if (!x.Valid || x.Speed<=0 || !(dt>0 && dt<=0.1)) throw new ArgumentException("Invalid flight sample");
            double blend=dt/(.07+dt);
            pitchRate+=blend*((x.Pitch-lastPitch)/dt-pitchRate);
            rollRate+=blend*(Delta(x.Bank-lastBank)/dt-rollRate);
            lastPitch=x.Pitch;
            lastBank=x.Bank;

            // Heading error drives bank. Limit both roll demand and turn steepness.
            double bank=Turn?Clamp(Delta(TargetHeading-x.Heading)*Math.Min(4,x.Speed*.013),24):0;
            DesiredBank+=Clamp(bank-DesiredBank,12*dt);
            double roll=Clamp(.017*(DesiredBank-x.Bank)-.0025*rollRate,.70);
            RollOut+=Clamp(roll-RollOut,3.5*dt);

            // Height -> climb rate -> flight path -> attitude. Trim adapts to lift and balance.
            DesiredClimb=Clamp((TargetAlt-x.Alt)*.115,Math.Min(35,x.Speed*.145));
            double gamma=Deg*Math.Asin(Clamp(x.Climb/x.Speed,1));
            double path=Deg*Math.Asin(Clamp(DesiredClimb/x.Speed,1));
            double error=path-gamma;
            double pitch=Clamp(path+alphaTrim+.24*error,18);
            double e=pitch-x.Pitch;
            if (Math.Abs(PitchOut)<.65)
            {
                alphaTrim=Clamp(alphaTrim+(Wing?.04:.32)*Clamp(error,4)*dt,10);
                trim=Clamp(trim+(Wing?.005:.004)*Clamp(e,4)*dt,.40);
            }
            double command=(Wing?.043:.020)*e-(Wing?.009:.003)*pitchRate+trim;
            if (x.Alpha>10) command=Math.Min(command,-.05*(x.Alpha-10));
            PitchOut+=Clamp(Clamp(command,.70)-PitchOut,2.8*dt);
        }
    }
}
