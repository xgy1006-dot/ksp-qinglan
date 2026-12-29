using System;
using System.Linq;
using System.Collections.Generic;
using UnityEngine;

namespace QingLan.Transfers
{
    internal sealed class MissionDraft
    {
        internal readonly MissionBook Book;
        internal readonly Vessel Ship;
        internal readonly Tour Route;
        internal readonly MoonOrder Order;
        internal readonly Vessel Rendezvous;
        internal bool Warp=true,Fast;
        internal int AeroIndex=-1,AeroValue;
        internal bool ByArea=true;
        internal readonly bool OriginalStack,J5A;
        internal int Passes=1;
        internal int NextAero(int after)
        {
            for(int i=after+1;i<Book.Count;i++){
                var b=FlightGlobals.Bodies.FirstOrDefault(x=>x.bodyName==Book[i].To);
                if(b!=null&&(!J5A||b.bodyName=="Jool")&&b.atmosphere&&Book[i].CanAerocapture(b.atmosphereDepth,Route!=null&&Route.Moons.Length!=0))return i;
            }
            return -1;
        }
        internal AeroConfig Setting {get{return AeroIndex==Book.Index?new AeroConfig(ByArea,AeroValue,J5A?Passes:0):null;}}
        internal double Spent,Available,Ready;
        internal readonly double[] Costs=new double[6];
        internal readonly double launch;
        internal NodeSet Nodes;
        int parts,stage;
        uint control;
        static double Now {get{return Planetarium.GetUniversalTime();}}
        static void Check(bool ok,string reason){BurnControl.Require(ok,reason);}
        internal MissionDraft(Vessel v,Tour route=null,double liftoff=0,MoonOrder order=null)
        {
            Ship=v;Route=route;launch=liftoff;Order=order;
            J5A=J5Vehicle.Matches(v);
            OriginalStack=StackProfile.Original(v);
            Book=new MissionBook(v.mainBody.bodyName,PadSurvey.AtPad(v));
            var t=FlightGlobals.fetch.VesselTarget;
            if(t!=null&&!(t is CelestialBody))Rendezvous=t.GetVessel();
            if(order!=null){
                Check(order.Choice.Start.Route==route&&((route==null&&v.mainBody.bodyName=="Jool")||
                    (route!=null&&route.Stops.Last().Body.Name=="Jool")),"卫星来向不匹配");
                Check(!order.Air||J5A&&route!=null&&route.Moons.Length==0,"气捕需要 QL-J5A 及无卫星飞掠的来向");
                Book.Add(Job.Joint,order.Name,order.Height);
            }else if(route!=null){
                var last=route.Stops.Last();
                Book.Add(Job.Tour,last.Body.Name,last.Radius-last.Body.Radius,
                    route.CaptureAp>0?route.CaptureAp-last.Body.Radius:0);
            }else if(PadSurvey.AtPad(v))Book.Add(Job.Launch,v.mainBody.bodyName,90000);
            Snapshot();
        }
        internal void Snapshot(){parts=Ship.parts.Count;stage=Ship.currentStage;control=Ship.referenceTransformId;}
        internal void Stable()
        {
            Check(Ship!=null&&Ship==FlightGlobals.ActiveVessel&&Ship.IsControllable&&Ship.loaded&&!Ship.packed&&
                !Ship.HoldPhysics&&TimeWarp.CurrentRateIndex==0,"需要常速、可控且已加载的载具");
            Check(parts==Ship.parts.Count&&stage==Ship.currentStage&&control==Ship.referenceTransformId,"结构、分级或控制点已变");
            Check(Ship.patchedConicSolver!=null&&Ship.patchedConicSolver.maneuverNodes.Count==0,"请先处理已有机动节点");
            Check(!Ship.ActionGroups[KSPActionGroup.RCS]&&Ship.ctrlState.mainThrottle<.001&&
                FlightInputHandler.state.mainThrottle<.001,"请关闭 RCS 并归零油门");
        }
        internal double Reserve {
            get{return Book.Count>0&&Book[Book.Count-1].Kind==Job.Land?MissionBook.LandingReserve(Book.End):0;}
        }
        internal FlightPlan Build(){
            Stable();
            Check(AeroIndex<0||!OriginalStack&&(J5A||AeroValue>0)&&NextAero(AeroIndex-1)==AeroIndex,"大气捕获目标已改变");
            Book.Begin(Ship.mainBody.bodyName);
            var plan=new FlightPlan("多阶段任务");
            for(int i=0;i<Book.Count;i++){
                plan.Steps.Add(new StepSpec("航段重算",this));
                plan.Steps.Add(new StepSpec("航段验收",this));
            }
            plan.OnEnd=ok=>{
                if(!ok){Book.Abort();if(Nodes!=null&&Nodes.Owned)Nodes.Undo();}
            };
            return plan;
        }
        internal double Propulsion()
        {
            var vehicle=new VesselAnalysis(Ship);
            vehicle.RequireDrive(.965);
            return vehicle.Drive.Budget;
        }
    }
}
