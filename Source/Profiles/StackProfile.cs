using System;
using System.Linq;
using UnityEngine;
using KSP.UI.Screens;
namespace QingLan.Transfers
{
    // A dedicated ascent program. Stage events are allowed only for this exact stack.
    internal static class StackProfile
    {
        internal static readonly string[] Stack={"probeStackLarge","rtg","rocketNoseCone.v3","batteryBankLarge",
            "asasmodule1-2","Rockomax16.BW","Rockomax64.BW","asasmodule1-2","liquidEngine2-2.v2",
            "Decoupler.2","Rockomax64.BW","Rockomax32.BW","liquidEngineMainsail.v2","Decoupler.2",
            "Size3To2Adapter.v2","Size3LargeTank","Size3LargeTank","Size3EngineCluster"};
        internal static bool Fits(Vessel v){
            return v.mainBody.bodyName=="Kerbin"&&(v.situation==Vessel.Situations.PRELAUNCH||(v.Landed&&v.landedAt=="LaunchPad"))&&v.currentStage==5&&
                (v.parts.Select(p=>p.name.Split(' ')[0]).SequenceEqual(Stack)||v.parts.Count==25&&J5Vehicle.Matches(v)&&!J5Vehicle.Ready(v))&&
                new[]{8,9,12,13,17}.Select(i=>v.parts[i+v.parts.Count-18].inverseStage).SequenceEqual(new[]{0,1,2,3,4})&&
                Math.Abs(v.GetTotalMass()-302.325)<.05;
        }
        internal static bool Original(Vessel v){
            return (v.parts.Count==9||v.parts.Count==13||v.parts.Count==18)&&
                v.parts.Select(p=>p.name.Split(' ')[0]).SequenceEqual(Stack.Take(v.parts.Count));
        }
        internal static double UpperBudget(Vessel v){return J5Vehicle.Matches(v)?5157.85:5700;}
        internal static void Validate(Vessel v,Tour route,double launch,double estimate){
            double now=Planetarium.GetUniversalTime();
            string why;var plan=route.ReferenceDeparture(out why);
            BurnControl.Require(plan!=null,"离轨预检失败 · "+why);
            BurnControl.Require(launch>now+5&&Math.Abs(route.Stops[0].Radius-690000)<1&&
                route.Depart-launch>plan.Lead+(plan.Count>1?600:510),"需要更早出发或调整 90 km 停泊高度");
            BurnControl.Require(estimate+Math.Max(0,plan.Cost-route.First)<(J5Vehicle.Matches(v)?5000:5700),"超过 QL-J5 上面级执行预算");
        }
    }
}
