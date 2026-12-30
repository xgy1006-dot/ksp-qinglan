using System;
using System.Collections.Generic;
namespace QingLan.Transfers {
    internal sealed partial class AeroFeasibility {
        // Scenarios are coherent entire flights, not independent maxima spliced together.
        // Recalculate using the measured orbit each time. Stop when the mission is achievable.
        internal IEnumerable<BrakePath> Profiles(double pre,double offset,int cap,bool details,double later=-1){
            yield return Evaluate(pre,offset,0,0,1,false,cap,details,later);
            foreach(int d in new[]{-1,1})foreach(int v0 in new[]{-1,1})foreach(int a in new[]{-1,1})
                yield return Evaluate(pre,offset,v0*l.SpeedError,a*l.PeError,1+d*l.Drag,false,cap,details,later);
            foreach(int d in new[]{-1,1})
                yield return Evaluate(pre,offset,0,-d*l.PeError,1+d*l.Drag,true,cap,details,later);
        }
        IEnumerable<double> Later(double offset){
            yield return offset;
            foreach(double f in l.LaterOffsets)if(f!=offset)yield return f;
        }
        internal BrakeResult Solve(){
            var result=new BrakeResult();
            try{result.Vacuum=Vacuum(Begin(0));}catch(ArgumentException){}catch(Invalid){}
            var starts=new List<double>();
            if(!hyper||l.Direct)starts.Add(0);
            if(hyper)starts.AddRange(l.CaptureAps);
            foreach(double pre in starts)foreach(double offset in l.Offsets){
                // Identical first passes are independent of all later settings.
                foreach(double later in Later(offset)){
                    string mode=!hyper?"bound":pre==0?"direct":"pre";
                    var opt=new BrakeOption{Mode=mode,Offset=offset,Later=later,CaptureAp=pre};
                    int cap=result.Minimum==null?l.MaxPasses:Math.Min(l.MaxPasses,result.Minimum.N+1);
                    bool ok=true;
                    foreach(var path in Profiles(pre,offset,cap,false,later)){
                        opt.Paths.Add(path);
                        if(!path.Passed){
                            string key=mode+"/"+(path.Legs.Count<=1?"first":"later")+"/"+path.Reason;
                            int count;result.Reject.TryGetValue(key,out count);
                            result.Reject[key]=count+1;result.Failures.Add(path);ok=false;break;
                        }
                        opt.N=Math.Max(opt.N,path.Legs.Count);opt.Heat=Math.Max(opt.Heat,path.Heat);
                        opt.Risk=Math.Max(opt.Risk,path.Risk);opt.WorstDV=Math.Max(opt.WorstDV,path.Spent);
                        opt.WorstQ=Math.Max(opt.WorstQ,path.Q);opt.WorstG=Math.Max(opt.WorstG,path.G);
                        opt.Speed=Math.Max(opt.Speed,path.V);opt.WorstSeconds=Math.Max(opt.WorstSeconds,path.Seconds);
                        opt.WorstAir=Math.Max(opt.WorstAir,path.Air);opt.LeastSaving=Math.Min(opt.LeastSaving,path.Saving);
                        opt.Remaining=Math.Min(path.Remaining,opt.Remaining);
                    }
                    if(!ok){
                        var last=opt.Paths[opt.Paths.Count-1];
                        if(last.Legs.Count==0||last.Legs.Count==1&&last.Legs[0].Reason==null)break;
                        continue;
                    }
                    BrakeOption old;
                    if(!result.ByCount.TryGetValue(opt.N,out old)||opt.Risk<old.Risk-1e-6||
                        Math.Abs(opt.Risk-old.Risk)<=1e-6&&opt.LeastSaving>old.LeastSaving)result.ByCount[opt.N]=opt;
                    if(result.Minimum==null||opt.N<=result.Minimum.N)result.Minimum=result.ByCount[opt.N];
                    if(opt.N==1)break;
                }
            }
            if(result.Minimum!=null){
                var best=result.Minimum;
                BrakeOption alt;
                if(best.N>=l.MaxPasses)result.Extra="cap";
                else if(!result.ByCount.TryGetValue(best.N+1,out alt))result.Extra="no-feasible-extra";
                else if(alt.Risk>best.Risk-.005||alt.Heat>best.Heat+.00001)result.Extra="no-risk-gain";
                else{result.Conservative=alt;result.Extra="improved";}
            }else result.Extra="rejected";
            return result;
        }
    }
}
