using System;
using System.Collections.Generic;
using System.Linq;
using UnityEngine;

namespace QingLan.Transfers
{
    internal sealed class ReturnSurvey
    {
        internal uint Control;
        internal double Mass;
        internal bool Cooperate;
        internal readonly Vessel Ship,Mother;
        internal readonly ReturnWindow Plan;
        internal readonly double LaunchUT,MeetUT,Budget;
        readonly ModuleEngines[] engines;
        
        readonly Power power;
        readonly CelestialBody body;
        readonly uint control;
        readonly double mu,startMass;
        static double Now{get{return Planetarium.GetUniversalTime();}}
        static void Need(bool ok,string why){BurnControl.Require(ok,why);}
        static V3 Pos(Vector3d v){return Search.Read(v.xzy);}
        internal static bool Orbiter(Vessel v){
            return v!=null&&v.situation==Vessel.Situations.ORBITING&&v.orbit!=null&&
                v.orbit.eccentricity<1&&v.orbit.PeA>v.mainBody.atmosphereDepth;
        }
        internal static Vessel FindMother(Vessel v){
            var current=FlightGlobals.fetch.VesselTarget;
            if(current!=null){
                var o=current.GetVessel();
                Need(o!=v&&Orbiter(o)&&o.mainBody==v.mainBody,"请选同一天体轨道上的飞船或空间站");
                return o;
            }
            var list=FlightGlobals.Vessels.Where(o=>o!=v&&Orbiter(o)&&o.mainBody==v.mainBody&&
                (o.loaded?o.FindPartModulesImplementing<ModuleDockingNode>().Count>0:
                 o.protoVessel!=null&&o.protoVessel.protoPartSnapshots.Any(p=>p.modules.Any(m=>m.moduleName=="ModuleDockingNode")))).ToList();
            Need(list.Count==1,"请在地图中指定要交会的飞船或空间站");
            return list[0];
        }
        bool MotorsReady(){
            return engines.All(e=>e!=null&&e.EngineIgnited&&!e.flameout&&e.isOperational)&&
                Math.Abs(engines.Sum(e=>e.maxThrust*e.thrustPercentage*.01)-power.Thrust)<.001&&
                Ship.FindPartModulesImplementing<ModuleEngines>().Count(e=>e.EngineIgnited&&e.isEnabled)==engines.Length;
        }
        V3 Site{get{return Pos(Ship.CoMD-body.position);}}
        void Idle(){
            Need(Ship==FlightGlobals.ActiveVessel&&Ship.Landed&&Ship.IsControllable&&!Ship.packed&&
                TimeWarp.CurrentRateIndex==0&&Ship.referenceTransformId==control&&Ship.patchedConicSolver!=null&&
                Ship.patchedConicSolver.maneuverNodes.Count==0&&Ship.ctrlState.mainThrottle<.001&&FlightInputHandler.state.mainThrottle<.001,
                "需要在地面常速、可控、零油门且无机动节点");
            Need(!Ship.ActionGroups[KSPActionGroup.RCS]&&!Ship.ActionGroups[KSPActionGroup.SAS],"请关闭 SAS 和 RCS");
            Need(Vector3.Dot(Ship.ReferenceTransform.up,Ship.upAxis)>.97&&Ship.srfSpeed<.15,"着陆器需直立并停稳");
            Need(MotorsReady(),"发动机未就绪或推力已改变");
        }
        internal ReturnSurvey(Vessel v){
            Ship=v;body=v.mainBody;control=v.referenceTransformId;mu=body.gravParameter;
            Need(!body.atmosphere&&v.Landed&&mu>0,"请在无大气天体表面准备起飞");
            Mother=FindMother(v);
            
            var vehicle=new VesselAnalysis(v);
            vehicle.RequireVertical(true);
            engines=vehicle.Active;
            power=vehicle.Drive.Power;
            startMass=power.Mass;
            Idle();
            Budget=vehicle.Drive.Budget;
            Mass=startMass;Control=control;
            double rcs=VesselAnalysis.Estimate(v);
            Need(rcs>=.015,"对接需可用的六向 RCS 和三轴反作用轮");
            double now=Now;
            double spin=body.rotates?(body.inverseRotation?-1:1)*2*Math.PI/body.rotationPeriod:0;
            double gap=RendezvousGuard.Handover(rcs,0);
            Plan=ReturnWindow.Solve(Site,spin,mu,body.Radius,power,Search.At(Mother.orbit,now),Budget,gap);
            Need(Search.Covers(Mother.orbit,now+Plan.Delay+Plan.Duration),"目标将在交会前切换引力范围");
            LaunchUT=now+Plan.Delay;MeetUT=LaunchUT+Plan.Duration;
        }
    }
}
