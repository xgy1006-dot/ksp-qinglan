using System;
using System.Linq;
using System.Collections.Generic;
using UnityEngine;
using KSP.UI.Screens;

namespace QingLan.Transfers
{
    internal sealed class PadSurvey
    {
        internal readonly LaunchStack Stack;
        internal readonly ClimbPlan Plan;
        internal readonly Vessel Ship;
        internal readonly Part[] parts;
        internal readonly PadPart[] snapshot;
        static double Now {get{return Planetarium.GetUniversalTime();}}
        static void Require(bool ok,string why){BurnControl.Require(ok,why);}
        internal static bool AtPad(Vessel v)
        {
            return v!=null&&v.mainBody.bodyName=="Kerbin"&&Math.Abs(v.latitude)<.5&&
                (v.situation==Vessel.Situations.PRELAUNCH||v.Landed&&v.landedAt=="LaunchPad");
        }
        internal readonly ClimbResult Forecast;
        internal PadSurvey(Vessel v,double altitude):this(v,altitude,false){}
        internal PadSurvey(Vessel v,double altitude,bool optimize)
        {
            Require(AtPad(v)&&v.loaded&&!v.packed&&v==FlightGlobals.ActiveVessel&&v.IsControllable,
                "请在 Kerbin 赤道发射台准备可控火箭");
            Require(Vector3.Dot(v.ReferenceTransform.up,v.upAxis)>.99,"控制点未竖直向上");
            Require(v.FindPartModulesImplementing<ModuleReactionWheel>().Count>0,"圆化需要三轴反作用轮");
            Ship=v;parts=v.parts.ToArray();
            int next=v.currentStage-1;
            Stack=VesselAnalysis.Stages(v,parts,out snapshot);
            double mass=v.GetTotalMass();
            Require(Math.Abs(mass-Stack.Stages[0].Start)<Math.Max(.2,.005*mass),"零件质量与整船质量不符");
            if(optimize){
                Forecast=new ClimbOptimizer(ClimbSurvey.Read(this)).Solve(altitude);
                Plan=Forecast.Plan;
            }else Plan=AscentMath.Optimize(Stack,altitude);
        }
        internal void Validate()
        {
            Require(AtPad(Ship)&&Ship.currentStage==Stack.First+1&&Ship.parts.SequenceEqual(parts),"构型已变，请重新分析");
            Require(Ship.IsControllable&&Ship==FlightGlobals.ActiveVessel&&!Ship.packed&&TimeWarp.CurrentRateIndex==0,"需可控飞船和 1 倍速");
            Require(!Ship.ActionGroups[KSPActionGroup.RCS]&&Ship.patchedConicSolver!=null&&
                Ship.patchedConicSolver.maneuverNodes.Count==0,"请关闭 RCS 并清空机动节点");
            for(int i=0;i<parts.Length;i++){
                var a=VesselAnalysis.Read(parts[i],parts,Ship);var b=snapshot[i];
                Require(a.Stage==b.Stage&&a.Action==b.Action&&a.Parent==b.Parent&&
                    Math.Abs(a.Thrust-b.Thrust)+Math.Abs(a.Mass-b.Mass)+Math.Abs(a.Fuel-b.Fuel)+Math.Abs(a.Ox-b.Ox)<.001,
                    "分级、燃料或推力已改变");
            }
        }
    }
}
