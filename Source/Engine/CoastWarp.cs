using System;

namespace QingLan.Transfers
{
    // Leave at least half a second of wall time at each candidate rate plus
    // two game seconds for unpacking. SetRate still applies KSP's orbit rules.
    internal static class CoastWarp
    {
        internal static int Select(double left,float[] rates,int active,double actual)
        {
            if(!(left>2)||double.IsInfinity(left)||rates==null)return 0;
            int best=0;
            for(int i=1;i<rates.Length;i++){
                double speed=rates[i];
                if(!(speed>1)||speed<=rates[best])continue;
                double observed=i==active?Math.Max(speed,actual):speed;
                if(left>2+.55*observed)best=i;
            }
            return best;
        }
    }
}
