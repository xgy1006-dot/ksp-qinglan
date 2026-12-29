using System;

namespace QingLan.Transfers
{
    // Only the first phase follows the line of sight. Once stable, freeze
    // the direction in the inertial frame so lateral corrections do not
    // steer the receiving vehicle during final approach.
    internal sealed class DockTurn
    {
        internal bool Locked;
        internal double Error,Stable,Age,Spin;
        internal V3 Heading;
        internal string Fault;
        internal static double Margin(double distance,double sweep,double speed,double authority,double gravity){
            double net=.55*authority-gravity;
            return net>0?distance-sweep-6-speed*.75-speed*speed/(2*net):double.NegativeInfinity;
        }
        internal static V3 Brake(V3 velocity,V3 gravity,double authority){
            V3 force=velocity*(-1.4)-gravity;
            return force.Len>authority?force.Unit*authority:force;
        }
        internal V3 Update(V3 normal,V3 sight,V3 omega,V3 fallback,double speed,double dt){
            if(Fault!=null)return new V3();
            if(!(dt>0&&dt<.11&&normal.Len>.9&&(Locked||sight.Len>.1)&&omega.Len<.23&&speed>=0&&speed<9)){
                Fault="目标姿态、角速度或相对速度异常";return new V3();
            }
            Age+=dt;
            if(!Locked)Heading=sight.Unit;
            V3 axis=normal.Unit.Cross(Heading);
            Error=Math.Atan2(axis.Len,normal.Unit.Dot(Heading));
            Spin=omega.Len;
            if(!Locked){
                Stable=Error<.006&&Spin<.0015&&speed<.06?Stable+dt:0;
                if(Stable>=2)Locked=true;
                else if(Age>150)Fault="目标转向或伴飞制动超时";
            }else if(Error>.026||Spin>.009)Fault="目标未能保持已锁定朝向";
            if(axis.Len<1e-6&&Error>3)axis=fallback;
            return axis.Len>1e-10?axis.Unit*Error:new V3();
        }
        // Negative inputs produce positive angular acceleration in the
        // KSP control frame. Limit slew rate and brake before alignment.
        internal static float Axis(double angle,double speed,double accel){
            double goal=Math.Sign(angle)*Math.Min(.095,Math.Min(Math.Abs(angle)*1.25,Math.Sqrt(.7*accel*Math.Abs(angle))));
            return (float)Math.Max(-1,Math.Min(1,6*(speed-goal)/accel));
        }
    }
}

