using System;

namespace QingLan.Transfers
{
    internal struct LandingSample
    {
        internal V3 Up,Velocity,ToSite;
        internal double Gravity,Available,Height,TargetHeight;
    }
    internal struct Descent
    {
        internal V3 Demand;
        internal double Horizontal,Range,Down,BrakeHeight,GoalSpeed;
        internal bool Late,Terminal;
    }
    internal static class LandingMath
    {
        static V3 Cap(V3 x,double max){return x.Len>max?x.Unit*max:x;}
        // Last safe height with fixed full thrust and changing mass. Integrate the
        // rocket equation analytically to zero vertical speed. Constant g and
        // available thrust assume a short upright braking arc with no lag.
        internal static double StopHeight(double down,double g,double thrustPerMass,double isp)
        {
            if(!(g>0&&thrustPerMass>g&&isp>0&&TransferMath.Valid(down)))return double.PositiveInfinity;
            if(down<=0)return 0;
            double ve=isp*9.80665,scale=ve/thrustPerMass,lo=0,hi=scale*.999999;
            for(int i=0;i<48;i++){
                double t=.5*(hi+lo);
                if(down+g*t+ve*Math.Log(1-t/scale)>0)lo=t;else hi=t;
            }
            double z=hi/scale;
            double integral=z<.0001?z*z*(.5+z*(1.0/6+z/12)):z+(1-z)*Math.Log(1-z);
            return Math.Max(0,down*hi+.5*g*hi*hi-ve*scale*integral);
        }
        internal static Descent Guide(LandingSample s)
        {
            double g=s.Gravity,a=s.Available;
            if(!(s.Up.Len>.98&&s.Up.Len<1.02&&g>0&&a>1.12*g&&s.Height>=-1&&
                TransferMath.Valid(a+g+s.Velocity.Len+s.ToSite.Len+s.Height+s.TargetHeight)))
                throw new ArgumentException("推重比不足或高度信息失效");
            V3 n=s.Up.Unit;
            double down=-s.Velocity.Dot(n);
            V3 v=s.Velocity+n*down,offset=s.ToSite-n*s.ToSite.Dot(n);
            double distance=offset.Len,h=Math.Max(0,s.Height);
            double lateral=Math.Min(.45*a,1.25*g);
            double vertical=Math.Sqrt(.88*.88*a*a-lateral*lateral);
            double brake=Math.Max(.05*g,.63*(vertical-g));
            double stop=Math.Max(0,down)*Math.Max(0,down)/(2*Math.Max(.01,a-g));
            bool late=down>1&&h<stop+down*.35;
            // Maintain clearance over terrain until the horizontal stopping
            // distance fits inside the terminal approach area.
            double surface=Math.Max(0,Math.Min(s.TargetHeight,h));
            double hold=Math.Min(1500,Math.Max(0,distance-1.5)*.38+Math.Max(0,v.Len*v.Len-.04)/(2*lateral)*.3);
            double remaining=Math.Max(0,surface-hold);
            double sink=Math.Min(Math.Sqrt(2*brake*remaining+.26*.26),.26+.23*Math.Max(0,remaining-.65));
            if(hold>0)sink=Math.Min(sink,Math.Max(-4,(surface-hold)*.15));
            double horizontalMax=Math.Min(.30*distance,Math.Sqrt(1.1*lateral*distance));
            V3 target=distance>.000001?offset.Unit*horizontalMax:new V3();
            double gain=Math.Min(1.35,.65+1.5/(1+v.Len));
            V3 side=Cap((target-v)*gain,lateral);
            double thrust;
            if(late){thrust=a;side=new V3();}
            else{
                double tilt=Math.Min(1.55,.13+Math.Max(0,h-1)*.08);
                thrust=Math.Max(Math.Min(.12*g,side.Len),Math.Min(g,side.Len/tilt));
                thrust=Math.Max(thrust,g+(down-sink)*(remaining>20?.82:remaining>4?1.55:2.45));
                thrust=Math.Min(a,thrust);
                side=Cap(side,Math.Min(thrust*tilt,Math.Sqrt(Math.Max(0,a*a-thrust*thrust))));
            }
            return new Descent{Demand=n*thrust+side,Down=down,Horizontal=v.Len,Range=distance,
                Late=late,BrakeHeight=stop,GoalSpeed=sink,Terminal=h<10};
        }
        internal static bool CanStart(LandingSample s)
        {
            Descent d=Guide(s);
            double g=s.Gravity,h=Math.Min(s.Height,s.TargetHeight);
            return h>=75&&s.Height<=5500&&s.Available>=1.9*g&&
                d.Down>=0&&d.Down<=.66*Math.Sqrt(2*g*h)&&
                d.Horizontal<=Math.Min(60,.7*Math.Sqrt(g*h))&&
                d.Range<=.32*h&&!d.Late;
        }
        internal static double Throttle(Descent d,double a,double cosine)
        {
            if(!(a>0&&TransferMath.Valid(cosine+a+d.Demand.Len)))throw new ArgumentException("推力数据失效");
            return Math.Min(1,d.Demand.Len/a)*(cosine<.9004471?.4:1);
        }
        // Four cardinal and four diagonal probes, at +/- spacing in the local plane.
        internal static double SurfaceScore(double center,double[] rim,double spacing,out double slope)
        {
            slope=Slope(rim[0],rim[1],rim[2],rim[3],spacing);
            double n=.5*(rim[0]-rim[1]),e=.5*(rim[2]-rim[3]);
            double rough=0;
            for(int i=0;i<8;i++){
                double height=i==0?n:i==1?-n:i==2?e:i==3?-e:
                    (i<6?n:-n)+(i%2==0?e:-e);
                rough=Math.Max(rough,Math.Abs(rim[i]-center-height));
            }
            return slope<=5&&rough<=.35?slope+10*rough:double.PositiveInfinity;
        }
        internal static double Slope(double north,double south,double east,double west,double spacing)
        {
            if(!(spacing>0))return double.PositiveInfinity;
            double dx=(east-west)/(2*spacing),dy=(north-south)/(2*spacing);
            return Math.Atan(Math.Sqrt(dx*dx+dy*dy))*180/Math.PI;
        }
    }
}
