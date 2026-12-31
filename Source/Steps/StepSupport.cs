using System;
using System.Linq;
namespace QingLan.Transfers
{
    internal static class Telemetry
    {
        internal static string Preview(Vessel ship,Plan p){
                BurnControl burn=new BurnControl(ship,p.Depart,p.Burn);
                return string.Format("首段 {0:F1} s   提前 {1:F1} s   限推 {2:P1}",burn.Program.Duration,
                    p.Depart-burn.Program.Start,burn.Limit);
        }
        internal static void Motor(FlightSnapshot f,BurnControl burn){
            if(burn==null||burn.Finished)return;
            f.Firing=burn.Firing;f.Angle=burn.Angle;f.Along=burn.Along;
            f.Residual=burn.Residual;f.Throttle=burn.Command;
            f.Countdown=Math.Max(0,burn.Program.Start-Planetarium.GetUniversalTime());
            f.Add("点火 {0:F1} s    燃烧 {1:F2} s    偏角 {2:F3}°",f.Countdown,burn.Program.Duration,burn.Angle*180/Math.PI);
            f.Add("速度残差 {0:F5} m/s   限推 {1:P2}",burn.Residual,burn.Limit);
        }
    }
    internal abstract class PoweredStep : FlightStep
    {
        ModuleEngines[] engines;
        int count;
        double last,cost;
        internal override double Expense {get{return cost;}}
        protected void BeginPower(){
            var ship=Lease.Ship;
            count=ship.parts.Count;
            engines=ship.FindPartModulesImplementing<ModuleEngines>().Where(e=>e.EngineIgnited&&e.isEnabled).ToArray();
            BurnControl.Require(engines.Length>0&&ship.ctrlState.mainThrottle<.001,"请启用发动机并归零油门");
            Lease.Engines();
        }
        protected bool SamplePower(){
            var v=Lease.Ship;
            if(v.packed||TimeWarp.CurrentRateIndex!=0)return false;
            BurnControl.Require(v.parts.Count==count&&!v.ActionGroups[KSPActionGroup.RCS]&&!v.ActionGroups[KSPActionGroup.SAS]&&
                v.patchedConicSolver.maneuverNodes.Count==0,"构型或控制条件变化");
            double t=Planetarium.GetUniversalTime();
            if(last!=t){foreach(var e in engines)cost+=e.finalThrust*TimeWarp.fixedDeltaTime/v.GetTotalMass();last=t;}
            return true;
        }
    }
    internal sealed class PadRequest {internal PadSurvey Analysis;internal double Liftoff,Lead;}
    internal abstract class AscentStep : FlightStep
    {
        protected double Liftoff,Used;
        double wake;
        internal override bool Ascent {get{return true;}}
        internal override double Expense {get{return Used;}}
        protected void Prepare(double launch,double lead){
            var v=Lease.Ship;
            BurnControl.Require(!v.ActionGroups[KSPActionGroup.RCS]&&v.patchedConicSolver.maneuverNodes.Count==0,"请关闭 RCS 并清空节点");
            Lease.Group(v,KSPActionGroup.SAS,false);
            Liftoff=launch;wake=launch-lead;Status="等待发射";
        }
        protected bool Waiting(double now){
            var v=Lease.Ship;
            BurnControl.Require(!v.ActionGroups[KSPActionGroup.RCS]&&!v.ActionGroups[KSPActionGroup.SAS]&&v.patchedConicSolver.maneuverNodes.Count==0,"控制条件改变");
            if(now<Liftoff){Lease.Coast(wake-now,true,true);return true;}
            string fault=AscentMath.Interlock(v.packed,TimeWarp.CurrentRateIndex,v.IsControllable);
            if(fault!=null)throw new InvalidOperationException(fault+" rate="+TimeWarp.CurrentRate+
                " mode="+TimeWarp.WarpMode+" level="+v.CurrentControlLevel+" map="+MapView.MapIsEnabled);
            return false;
        }
        internal override void Describe(FlightSnapshot f){
            f.Countdown=Math.Max(0,Liftoff-Planetarium.GetUniversalTime());
            f.Add("发射倒计时 {0:F1} s    动压 {1:F2} kPa",f.Countdown,Lease.Ship.dynamicPressurekPa);
        }
    }
}