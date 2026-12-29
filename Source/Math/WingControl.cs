using System;
namespace QingLan
{
    internal struct WingLeaf
    {
        internal double X,Y,Z;
        internal string Type;
        internal bool Invert;
        internal int Slot {get{return (X>0?2:0)+(Invert?1:0);}}
    }
    internal sealed class WingControl
    {
        internal static bool Matched(WingLeaf[] leaves)
        {
            if(leaves==null||leaves.Length!=4)return false;
            for(int i=0;i<4;i++){
                var a=leaves[i];var b=leaves[i^1];var c=leaves[i^2];
                if(!(a.Slot==i&&Math.Abs(a.X)>2&&a.Type!=null&&a.Type==b.Type&&a.Type==c.Type
                    &&Math.Abs(a.X-b.X)<.25&&Math.Abs(a.Y-b.Y)<.3&&Math.Abs(a.Z-b.Z)<.55
                    &&Math.Abs(a.X+c.X)<.25&&Math.Abs(a.Y-c.Y)<.25&&Math.Abs(a.Z-c.Z)<.25))return false;
            }
            return true;
        }
        internal double Left,Right,Beta,Rate;
        bool fresh=true;
        internal void Reset(){Left=Right=Beta=Rate=0;fresh=true;}
        internal bool Step(double slip,double yaw,double q,double dt)
        {
            if(!(dt>0&&dt<=.1&&Math.Abs(slip)<=40&&q>0&&Math.Abs(yaw)<=1.01)
               ||double.IsInfinity(q)){Reset();return false;}
            if(!fresh)Rate+=dt/(.08+dt)*((slip-Beta)/dt-Rate);
            fresh=false;Beta=slip;
            // Positive slip means motion to the right of the nose.
            double demand=Beta+.72*Rate+Guidance.Clamp(yaw,1)*2.2;
            double qGain=Math.Min(1.8,Math.Sqrt(21/Math.Max(3,q)));
            double angle=Math.Abs(demand)<.055?0:Math.Sign(demand)*Math.Min(8,3*qGain*Math.Sqrt(Math.Abs(demand)));
            Left=Math.Max(-angle,0);Right=Math.Max(angle,0);return true;
        }
    }
}
