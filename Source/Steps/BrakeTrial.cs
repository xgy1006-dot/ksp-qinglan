using System;
namespace QingLan.Transfers
{
    // Single-pass experiment. The host provides live feed, part and recording checks.
    // No commands, input callbacks, or sequencing live here.
    internal sealed class BrakeTrial
    {
        internal Func<string> Health=null, Recorder=null;
        internal Func<double> Budget=null;
        internal Func<Power> Engine=null;
        internal Func<double,double,double> Temperature=null;
        internal const double CaptureAp=2500000, Target=250000, Reserve=50;
        internal double ExitBudget;
        internal string Fault;
        internal void Reject(string reason){if(Fault==null)Fault=reason;}
        internal void Fuel(double needed){
            BurnControl.Require(Budget()>needed+Reserve,"单圈试验可用推进剂不足，无法保证动力退出");
        }
        EntryMath Air(CelestialBody body,V3 spin,State ap,double kg,bool cold){
            double top=body.atmosphereDepth;
            var temp=new double[2001];
            var rho=new double[2001];
            for(int i=0;i<=2000;i++){
                double h=top*i/2000;
                temp[i]=Temperature(h,cold?14.85:44.85);
                if(i<2000)rho[i]=body.GetDensity(Math.Max(0,body.GetPressure(h)),temp[i]);
            }
            return new EntryMath(body.Radius,body.gravParameter,top,body.sphereOfInfluence,spin,rho,kg,ap,
                Target,J5Drag.Profile(temp,top,cold?Math.PI/180:0),true);
        }
        internal double Select(CelestialBody body,V3 spin,State ap,Power engine){
            double r=body.Radius,mu=body.gravParameter;
            var cold=Air(body,spin,ap,engine.Mass*1000,true);
            var warm=Air(body,spin,ap,engine.Mass*1000,false);
            var next=cold.NextPass(ap,1,.30);
            BurnControl.Require(next!=null,"冷侧无安全单圈气刹走廊");
            double pe=next.Pe+100;
            BurnControl.Require(pe>=185000&&pe<=187000,"单圈瞄准超出研究区间");
            double lower=EntryMath.AtApsis(ap,mu,r+pe).Len;
            BurnControl.Require(lower>.0001&&lower<30,"试验降轨量异常");
            double ratio=Math.Exp(-lower/engine.Ve);
            engine.Mass*=ratio;
            // Reserve enough to exit even if atmospheric deceleration is negligible.
            var raw=new State(ap.R,ap.V+EntryMath.AtApsis(ap,mu,r+pe));
            var coast=new CoastArc(raw,mu);
            var outbound=coast.At(coast.Period/2+coast.AtRadius(r+body.atmosphereDepth));
            var coastCost=EntryMath.TrimCosts(outbound,mu,r+Target,engine);
            ExitBudget=coastCost[0]+coastCost[1];
            foreach(var m in new[]{cold,warm})foreach(int side in new[]{-1,1}){
                var pass=m.FromApoapsis(ap,pe-side*10,1+side*.30,ratio);
                BurnControl.Require(pass.Outcome==EntryOutcome.Captured&&pass.Ap>=268000&&pass.Ap+r<ap.R.Len-20000&&
                    pass.G<8&&pass.Q<70&&pass.Minimum>180000,"单圈偏差包络越界");
                var cost=EntryMath.TrimCosts(pass.Exit,mu,r+Target,engine);
                ExitBudget=Math.Max(ExitBudget,cost[0]+cost[1]);
            }
            Fuel(lower+ExitBudget);
            return pe;
        }
    }
}
