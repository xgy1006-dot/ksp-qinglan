using System;
namespace QingLan.Transfers
{
    internal sealed partial class EntryMath
    {
        internal EntryPass NextPass(State ap,double massRatio,double band)
        {
            if(!(ap.R.Len>radius+safeHeight+80000&&band>0&&band<=.5))return null;
            double lo=.4*top,hi=top;
            for(int i=0;i<20;i++){
                double mid=(lo+hi)/2;
                var pass=FromApoapsis(ap,mid,1+band,massRatio);
                if(pass.Outcome!=EntryOutcome.Captured||pass.Ap<safeHeight+18000)lo=mid;
                else hi=mid;
            }
            double pe=hi+55;
            if(pe>=top-50)return null;
            var best=FromApoapsis(ap,pe,1,massRatio);
            foreach(var p in new[]{best,FromApoapsis(ap,pe-20,1+band,massRatio),FromApoapsis(ap,pe+20,1-band,massRatio)}){
                if(p.Outcome!=EntryOutcome.Captured||p.Minimum<2000||p.G>=8||p.Q>=70||
                    p.Ap<=safeHeight+8000||p.Ap+radius>ap.R.Len-20000)return null;
            }
            return best;
        }
    }
}
