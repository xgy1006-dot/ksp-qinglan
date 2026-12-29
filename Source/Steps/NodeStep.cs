using System;
using System.Collections.Generic;
using UnityEngine;

namespace QingLan.Transfers
{
    // A flight-scene-only transaction. No automatic restart on load or switch.
    internal sealed class NodeRequest{
        internal NodeSet Nodes;internal bool Warp;internal AeroConfig Aero;
        internal Search Mission;internal Plan Route;
    }
    internal sealed class NodeStep : FlightStep
    {
        internal BurnControl Burn;
        internal AeroConfig Aero;
        internal double Before,After,Correction,TargetUT,Used;
        double lastSample;
        internal int Stage;
        internal Vessel Ship;
        Search mission;
        Plan plan;
        NodeSet nodes;
        ManeuverNode single;
        uint control;
        int parts;
        bool autoWarp;
        double wake,arrive,depart,midUT,settle;
        bool consumed,warping;
        Vector3d original;
        static void Check(bool ok,string msg){BurnControl.Require(ok,msg);}
        static double Now {get{return Planetarium.GetUniversalTime();}}
        static void Log(string line){Debug.Log("[QLBurn] "+Now.ToString("F3")+" "+line);}
        internal override double Expense {get{return Used;}}
        internal override void Describe(FlightSnapshot f){
            f.Stage=Stage;f.Correction=Correction;f.Before=Before;f.After=After;
            f.Phase=Name;f.Countdown=Countdown;
            f.Add("距下次操作 {0:F1} s   中途修正 {1:F4} m/s",Countdown,Correction);
            if(Stage==2)f.Add("瞄准点偏差 {0:F2} → {1:F2} m",Before,After);
            if(Burn!=null)f.Add("点火提前 {0:F2} s   油门上限 {1:P2}",TargetUT-Burn.Program.Start,Burn.Limit);
            Telemetry.Motor(f,Burn);
        }
        internal override void Enter(object data)
        {
            var arg=(NodeRequest)data;var v=Lease.Ship;var group=arg.Nodes;bool warp=arg.Warp;Aero=arg.Aero;
            Ship=v;nodes=group;parts=v.parts.Count;control=v.referenceTransformId;

            autoWarp=warp;
            Check(v==FlightGlobals.ActiveVessel && v.IsControllable && v.loaded && !v.packed &&
                v.altitude>v.mainBody.atmosphereDepth && TimeWarp.CurrentRateIndex==0,"需要可控、真空飞行和正常速度");
            Check(v.ctrlState.mainThrottle<.001 && FlightInputHandler.state.mainThrottle<.001,"请先归零油门");
            Check(!v.ActionGroups[KSPActionGroup.RCS],"请关闭 RCS 后再执行");
            if(arg.Mission!=null){
                mission=arg.Mission;plan=arg.Route;consumed=true;
                Lease.Engines();Arrive();return;
            }
            var solver=v.patchedConicSolver;
            Check(solver!=null && solver.maneuverNodes.Count>0,"请先创建机动节点");
            ManeuverNode first=solver.maneuverNodes[0];
            depart=first.UT;original=first.DeltaV;
            if(group!=null){
                Check(group.Intact,"节点已修改，请重新规划");
                mission=group.Mission;plan=group.Route;
                Check(mission.Current(v,FlightGlobals.fetch.VesselTarget),"载具或目标已改变");
                arrive=group.SecondUT;
            }else single=first;
            Check(first.patch==v.orbit && first.nextPatch!=null && first.nextPatch.referenceBody==v.mainBody,
                "只支持当前轨道段上的首个节点");
            Check(original.magnitude>.005 && depart>Now+4,"节点过近或无需点火");
            {
                Lease.Engines();
                Arm(0,depart,Departure());
                if(plan!=null){
                    Power arrival=Burn.Engine;
                    if(mission.Kind!=Mode.Vessel)arrival.Thrust*=PrecisionGuidance.CircularLimit(arrival,plan.Second);
                    brakeLead=arrival.Lead(plan.Second)*1.2;
                }
            }
        }
        V3 Departure()
        {
            State a=Search.At(Ship.orbit,depart);
            if(plan!=null){
                plan.Refresh();
                Check((a.R-plan.Initial.R).Len<100 && (a.V-plan.Initial.V).Len<.3,"出发轨道已改变");
                return plan.Burn;
            }
            V3 z=a.V.Unit,x=(a.R-z*a.R.Dot(z)).Unit,y=Search.Read(Ship.orbit.GetOrbitNormal()).Unit;
            return x*original.x+y*original.y+z*original.z;
        }
        string Name {get{return Stage==0?"节点点火":Stage==1?"中途修正":"到达制动";}}
        void Arm(int stage,double ut,V3 dv)
        {
            Stage=stage;TargetUT=ut;
            Burn=new BurnControl(Ship,ut,dv,stage==2 && mission!=null && mission.Kind!=Mode.Vessel);
            Check(Burn.Program.Start>Now+3,"距离点火太近，请增加提前量");
            Status=Name+" · 对准";
            wake=Burn.Program.Start-30;warping=false;
            Log(Name+" ut="+ut.ToString("F3")+" ignition="+Burn.Program.Start.ToString("F3")+
                " duration="+Burn.Program.Duration.ToString("F4")+" impulse="+dv.Len.ToString("F6")+
                " cap="+Burn.Limit.ToString("F5")+" model_m="+Burn.Program.PositionMiss.ToString("F4"));
        }
        void Done(string result){Log(result);Finish(result);}
        void PauseFor(int stage,double when)
        {
            Burn=null;Stage=stage;wake=when;warping=false;settle=Now+1;
            Status="滑行 · 等待"+Name;
        }
        internal double Countdown {get{return Math.Max(0,(Burn==null?wake:Burn.Program.Start)-Now);}}
        internal override void Tick()
        {
            if(!Active||FlightDriver.Pause)return;
            try{
                double t=Now;
                Check(Ship==FlightGlobals.ActiveVessel && Ship.parts.Count==parts && Ship.referenceTransformId==control,
                    "载具或控制点改变");
                Check(!Ship.ActionGroups[KSPActionGroup.SAS] && !Ship.ActionGroups[KSPActionGroup.RCS],"SAS 或 RCS 已接通");
                Check(Ship.altitude>Ship.mainBody.atmosphereDepth,"进入大气层");

                if(mission!=null && mission.Kind!=Mode.Radius){
                    var target=FlightGlobals.fetch.VesselTarget;
                    // Stock KSP clears the celestial target when it becomes the
                    // reference body. Keep rejecting any replacement target.
                    bool entered=mission.Body!=null && Ship.mainBody==mission.Body &&
                        consumed && Stage==2;
                    Check(target==null ? entered : (mission.Body!=null ?
                        (target as CelestialBody)==mission.Body : target.GetVessel()==mission.Destination),
                        "目标已改变");
                }
                var currentNodes=Ship.patchedConicSolver.maneuverNodes;
                if(consumed)Check(currentNodes.Count==0,"出现新节点");
                else if(nodes!=null)Check(nodes.Intact,"节点已改变");
                else Check(currentNodes.Count>0 && currentNodes[0]==single &&
                    (Burn.Firing || (Math.Abs(single.UT-depart)<.001 && (single.DeltaV-original).magnitude<.0001)),
                    "节点已改变");
                if(Burn!=null && Burn.Firing){
                    Check(!Ship.packed && TimeWarp.CurrentRateIndex==0,"点火时禁止加速");
                    if(Burn.Finished)Complete();
                    return;
                }
                if(t<settle)return;
                if(autoWarp){
                    warping=Lease.Coast(wake-t);
                    if(warping)return;
                }else if(TimeWarp.CurrentRateIndex>0||Ship.packed){
                    if(t>=wake)Lease.Rate(0);
                    return;
                }
                Check(Ship.IsControllable,"失去控制权限");
                if(Burn==null && t>=wake){
                    if(Stage==1)Correct();
                    else if(Stage==2)Arrive();
                }
            }catch(Exception e){Fail(e.Message);}
        }
        internal override void Fly(FlightCtrlState input)
        {
            if(!Active)return;
            input.mainThrottle=0;
            if((Burn==null) || Ship.packed || TimeWarp.CurrentRateIndex!=0 || FlightDriver.Pause)return;

            // A warp transition can report index zero before the physics
            // step returns to normal. Leave commands neutral until settled.
            if(warping&&Burn!=null&&!Burn.Firing&&Now<Burn.Program.Start-2)return;
            try{
                Check(Ship.IsControllable && Ship==FlightGlobals.ActiveVessel,"飞船不可控");
                Check(Ship.parts.Count==parts && Ship.referenceTransformId==control,"载具或控制点改变");
                if(lastSample!=Now){
                    foreach(var engine in Ship.FindPartModulesImplementing<ModuleEngines>())
                        if(engine.EngineIgnited)Used+=engine.finalThrust*TimeWarp.fixedDeltaTime/Ship.GetTotalMass();
                    lastSample=Now;
                }
                Check(Burn.Firing || Now<Burn.Program.Start+.4,"已错过点火时刻");
                bool started=Burn.Firing;
                Burn.Step(input,Now);
                if(Burn.Firing && !started){
                    if(!consumed && nodes!=null){
                        Check(nodes.Intact,"出发节点已改变");
                        nodes.Undo();consumed=true;
                    }
                    Status=Name+" · 燃烧";Log(Status+" mass="+Ship.GetTotalMass());
                }
            }catch(Exception e){input.mainThrottle=0;Fail(e.Message);}
        }
        double Miss()
        {
            plan.Refresh();
            return (Search.At(Ship.orbit,plan.FlightEnd).R-plan.Goal.R).Len;
        }
        void Complete()
        {
            Log(Name+" off="+Burn.End.ToString("F3")+" actual_s="+(Burn.End-Burn.Start).ToString("F3")+
                " residual="+Burn.Residual.ToString("F6")+" transverse="+Burn.CrossSpeed.ToString("F6")+" pe="+Ship.orbit.PeA.ToString("F3")+
                " ap="+Ship.orbit.ApA.ToString("F3")+" mass="+Ship.GetTotalMass());
            if(single!=null){
                Check(Burn.Residual<.2,"速度残差过大，请复核节点");
                single.RemoveSelf();Ship.patchedConicSolver.UpdateFlightPlan();
                Done("节点已执行 · 速度残差 "+Burn.Residual.ToString("F5")+" m/s");return;
            }
            if(Stage==0){
                midUT=depart+(plan.FlightEnd-depart)*.48;
                if(Ship.mainBody==mission.Centre){
                    Before=Miss();Log("pre-correction miss_m="+Before.ToString("F3"));
                }
                Check(midUT>Now+45,"转移时间不足以修正");
                PauseFor(1,midUT-40);
            }else if(Stage==1){
                After=Miss();Log("post-correction miss_m="+After.ToString("F3"));
                ScheduleArrival();
            }else{
                if(mission.Kind==Mode.Vessel){
                    State a=Search.At(Ship.orbit,Now),b=Search.At(mission.Destination.orbit,Now);
                    Check((a.R-b.R).Len>RendezvousGuard.Limit&&(a.R-b.R).Len<1500&&(a.V-b.V).Len<8,
                        "伴飞位置或速度超限，需重新规划");
                    Done("伴飞段结束 · 相距 "+(a.R-b.R).Len.ToString("F0")+" m  相对 "+(a.V-b.V).Len.ToString("F2")+" m/s");
                }else{
                    double r=mission.Radius-Ship.mainBody.Radius;
                    Done("圆化结束 · 近远点差 "+(Ship.orbit.PeA-r).ToString("F2")+" / "+(Ship.orbit.ApA-r).ToString("F2")+" m");
                }
            }
        }
        double brakeLead;
        void Correct()
        {
            Check(Ship.mainBody==mission.Centre && Search.Covers(Ship.orbit,midUT),"中途修正前发生引力切换");
            plan.Refresh();
            State a=Search.At(Ship.orbit,midUT);
            if(mission.Kind==Mode.Vessel){
                State actual=Search.At(mission.Destination.orbit,plan.Arrival-plan.Offset);
                Check((actual.R-plan.Goal.R).Len<1000,"目标轨道已改变");
                plan.Goal=actual;
            }
            Before=Miss();
            var arcs=new List<Arc>();
            TransferMath.Solve(mission.Centre.gravParameter,a.R,plan.Goal.R,a.R.Cross(a.V),
                plan.FlightEnd-midUT,plan.Leg.Turns,arcs);
            double best=double.PositiveInfinity;V3 correction=new V3();
            foreach(Arc arc in arcs){
                if(arc.MinR<Search.SafeRadius(mission.Centre) || (mission.Centre.sphereOfInfluence>0 && arc.MaxR>=mission.Centre.sphereOfInfluence))continue;
                V3 dv=arc.Start-a.V;
                if(dv.Len<best){
                    if(mission.Kind==Mode.Vessel&&!RendezvousGuard.Clear(new State(a.R,arc.Start),
                        Search.At(mission.Destination.orbit,midUT),mission.Centre.gravParameter,
                        plan.FlightEnd-midUT,Search.SafeRadius(mission.Centre)))continue;
                    best=dv.Len;correction=dv;
                }
            }
            Check(best<=Math.Min(40,Math.Max(2,plan.First*.12)),"所需修正过大，请重算");
            Log("midcourse miss_m="+Before.ToString("F3")+" dv="+best.ToString("F6"));
            if(best<.00010 || Before<.10){
                After=Before;ScheduleArrival();return;
            }
            Correction=best;Arm(1,midUT,correction);
        }
        void ScheduleArrival()
        {
            if(mission.Kind==Mode.Vessel)
                Check(RendezvousGuard.Clear(Search.At(Ship.orbit,Now),Search.At(mission.Destination.orbit,Now),
                    mission.Centre.gravParameter,arrive-Now,Search.SafeRadius(mission.Centre)),"伴飞轨道接近保护范围");
            double wakeAt=arrive-brakeLead-45;
            if(mission.Body!=null){
                Check(plan.Entry< wakeAt,"目标引力范围内制动时间不足");
                wakeAt=plan.Entry+8;
            }
            Check(wakeAt>Now,"制动窗口不足");
            PauseFor(2,wakeAt);
        }
        void Arrive()
        {
            Check(Ship.mainBody==(mission.Body??mission.Home),"未进入目标引力范围，请手动重算");
            if(mission.Body!=null){
                Check(Math.Abs(Ship.orbit.PeA+Ship.mainBody.Radius-mission.Radius)<5000 &&
                    Ship.orbit.PeA>Ship.mainBody.atmosphereDepth,"实际捕获高度不安全");
                if(Aero!=null){
                    var fallback=new StepSpec("节点机动",new NodeRequest{Mission=mission,Route=plan,Warp=autoWarp});
                    Finish("复核入气条件",new StepSpec("大气捕获",new AeroRequest{
                        Radius=mission.Radius,Config=Aero,Warp=autoWarp,Fallback=fallback}));return;
                }
                arrive=Now+Ship.orbit.timeToPe;
            }
            State a=Search.At(Ship.orbit,arrive);
            V3 goal;
            if(mission.Kind==Mode.Vessel){
                State target=Search.At(mission.Destination.orbit,arrive-plan.Offset);
                Check((a.R-target.R).Len<450,"伴飞等待点偏差过大");
                goal=target.V;
            }else{
                Check(Math.Abs(a.R.Len-mission.Radius)<5000,"到达半径偏差过大");
                goal=a.R.Cross(a.V).Unit.Cross(a.R.Unit)*TransferMath.Circular(Ship.mainBody.gravParameter,a.R.Len);
            }
            V3 dv=goal-a.V;
            Check(Math.Abs(dv.Len-plan.Second)<Math.Max(4,.15*plan.Second),"到达速度偏差过大");
            Arm(2,arrive,dv);
            if(mission.Kind==Mode.Vessel){
                double t=Burn.Program.Start;
                Check(RendezvousGuard.Brake(Search.At(Ship.orbit,t),Search.At(mission.Destination.orbit,t),
                    mission.Centre.gravParameter,Burn.Engine,Burn.Program),"主发动机制动接近目标或超出交会范围");
            }
        }
    }
}
