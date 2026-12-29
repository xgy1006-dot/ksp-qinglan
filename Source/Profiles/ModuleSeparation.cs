using System;
using System.Linq;
using System.Collections;
using UnityEngine;
using QingLan.Transfers;

namespace QingLan.Transfers
{
    // Require an explicit second confirmation and re-read the structural joint.
    internal static class ModuleSeparation
    {
        internal static void Release(Vessel v,ModuleDockingNode port)
        {
            BurnControl.Require(port!=null&&port==VesselAnalysis.Coupling(v)&&v==FlightGlobals.ActiveVessel&&v.IsControllable&&
                !v.packed&&v.loaded&&TimeWarp.CurrentRateIndex==0&&!FlightDriver.Pause,"请常速控制完整的双舱飞船");
            var peer=port.otherNode;
            BurnControl.Require(peer!=null&&peer.otherNode==port&&peer.vessel==v&&!peer.crossfeed&&!port.crossfeed,
                "请确认两接口已连接且都关闭了跨舱供油");
            BurnControl.Require(v.situation==Vessel.Situations.ORBITING&&FlightLimits.Supported(v)&&
                v.orbit.PeA>=10000&&v.orbit.ApA-v.orbit.PeA<300&&v.orbit.ApA<v.mainBody.Radius*.5&&
                v.orbit.ApA<=(v.mainBody.bodyName=="Vall"?101000:80000),"请先进入无大气卫星的安全低圆轨道");
            BurnControl.Require(v.ctrlState.mainThrottle<.001&&FlightInputHandler.state.mainThrottle<.001&&
                !v.ActionGroups[KSPActionGroup.RCS]&&!v.ActionGroups[KSPActionGroup.SAS]&&
                v.angularVelocity.magnitude<.015&&v.patchedConicSolver!=null&&v.patchedConicSolver.maneuverNodes.Count==0&&
                v.FindPartModulesImplementing<ModuleEngines>().All(e=>!e.EngineIgnited&&e.finalThrust<.001),
                "请关发动机、SAS 和 RCS，清空节点，归零油门并稳定姿态");
            if(port.state=="PreAttached"&&peer.state=="PreAttached")port.Decouple();
            else if(port.state=="Docked (docker)"&&peer.state=="Docked (dockee)")port.Undock();
            else if(peer.state=="Docked (docker)"&&port.state=="Docked (dockee)")peer.Undock();
            else throw new InvalidOperationException("对接口尚未稳定锁定");
        }
    }
}
