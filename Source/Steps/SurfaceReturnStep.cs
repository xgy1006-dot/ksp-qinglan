using System;
using System.Collections.Generic;
using System.Linq;
using UnityEngine;

namespace QingLan.Transfers
{
    internal sealed class SurfaceReturnStep : FlightStep
    {
        internal Vessel Ship,Mother;
        internal ReturnWindow Plan;
        internal double LaunchUT,MeetUT,Budget;
        internal double Cost,Wake;
        internal enum Stage { Wait, Rise, Insert, Trim, Match, Approach, End }
        internal Stage Mode;
        ModuleEngines[] engines;
        int parts;
        Power power;
        CelestialBody body;
        uint control;
        double mu,startMass;
        List<Arc> arcs=new List<Arc>();
        double launch,cut,ready;
        BurnControl motor;
        int trims;
        internal BurnControl Burn{get{return motor;}}
        internal int TrimNumber{get{return trims;}}
        internal double PitchCommand;
        internal double MonoUsed{get{return initialMono-Mono();}}
        double initialMono;
        double Mono(){return Ship.parts.Sum(p=>p.Resources.Contains("MonoPropellant")&&p.Resources["MonoPropellant"].flowState?
                p.Resources["MonoPropellant"].amount:0);}
        static double Now{get{return Planetarium.GetUniversalTime();}}
        static void Need(bool ok,string why){BurnControl.Require(ok,why);}
        static V3 Pos(Vector3d v){return Search.Read(v.xzy);}
        void Say(string s){Status=s;Debug.Log("[QLR] "+Now.ToString("F3")+" "+s+" dv="+Cost.ToString("F4"));}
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
        internal override double Expense {get{return Cost;}}
        internal override void Describe(FlightSnapshot f){
            f.Phase=Mode.ToString();f.Budget=Budget;
            f.Countdown=Math.Max(0,(Mode==Stage.Wait?LaunchUT:MeetUT)-Now);
            f.Add("目标 {0}    主机预计 {1:F2} m/s",Mother.vesselName,Plan.Cost);
            f.Add("目标水平速度 {0:F1} m/s    修正 {1} 次",Plan.Speed,trims);
            f.Add("距{0} {1:F1} s    俯仰指令 {2:F1}°",Mode==Stage.Wait?"发射":"匹配",f.Countdown,PitchCommand);
            f.Add("单组元已用 {0:F2}    高度 {1:F2} km",MonoUsed,Ship.altitude/1000);
            Telemetry.Motor(f,motor);
        }
        internal override void Enter(object data){
            var request=(ReturnSurvey)data;
            var v=Lease.Ship;
            Ship=v;body=v.mainBody;control=v.referenceTransformId;mu=body.gravParameter;
            Need(!body.atmosphere&&v.Landed&&mu>0,"请在无大气天体表面准备起飞");
            Mother=ReturnSurvey.FindMother(v);
            parts=v.parts.Count;
            var vehicle=new VesselAnalysis(v);
            vehicle.RequireVertical(true);
            engines=vehicle.Active;
            power=vehicle.Drive.Power;
            startMass=power.Mass;
            Idle();
            Budget=vehicle.Drive.Budget;
            initialMono=Mono();
            Need(request.Mother==Mother,"目标改变");
            Plan=request.Plan;LaunchUT=request.LaunchUT;MeetUT=request.MeetUT;Wake=LaunchUT;
            Need(Math.Abs(request.Mass-startMass)<.001&&request.Control==control,"质量或控制点变化");
            Begin();
        }
        internal void Begin(){
            Idle();Need(Mode==Stage.Wait&&LaunchUT>Now+8&&Math.Abs(Ship.GetTotalMass()-startMass)<.001,"发射窗口已过或构型改变");
            Need(ReturnSurvey.FindMother(Ship)==Mother,"母船目标已改变，请重新计算");
            Active=true;Say("等待母船发射窗口");
        }
        void Fault(string reason){
            if(!Active)return;
            Active=false;Mode=Stage.End;
            Say(reason);
        }
        void BeginAscent(){
            Idle();
            Need(ReturnSurvey.FindMother(Ship)==Mother&&Math.Abs(Ship.GetTotalMass()-startMass)<.001,"母船或起飞质量已改变");
            Need(Now<LaunchUT+.6,"错过发射窗口");
            var dest=Search.At(Mother.orbit,MeetUT);
            Need(Site.Cross(dest.R).Unit.Dot(dest.R.Cross(dest.V).Unit)>.96,"实际发射平面不符");
            Lease.Engines();
            Mode=Stage.Rise;launch=Now;Say("离地与转弯");
        }
        void Rise(FlightCtrlState input){
            double t=Now-launch;
            Need(t<Plan.AscentTime*1.25+5&&(!Ship.Landed||t<2),"未能离地或上升超时");
            var u=Site.Unit;
            var hit=Search.At(Mother.orbit,MeetUT).R;
            var x=u.Cross(hit.Unit).Unit.Cross(u);
            var v=Pos(Ship.obt_velocity);
            double horizontal=v.Dot(x);
            if(Plan.AtCutoff(horizontal)){
                Debug.Log("[QLR] cutoff residual m/s "+(Plan.Speed-horizontal));
                Need(v.Dot(u)>0&&Ship.radarAltitude>Math.Min(500,.4*(Plan.Floor-body.Radius)),"上升净空或径向速度不足");
                cut=Now;Mode=Stage.Insert;ready=cut+.6;Say("重新求解交会轨道");return;
            }
            double angle=Math.Min(Plan.Pitch,Math.Max(0,t-Plan.Turn)*.45);
            PitchCommand=90-angle*180/Math.PI;
            var desired=Search.Write(u*Math.Cos(angle)+x*Math.Sin(angle)).xzy;
            var frame=Ship.ReferenceTransform;
            Vector3 axis=frame.InverseTransformDirection(Vector3.Cross(frame.up,desired)),w=Ship.angularVelocity;
            float err=Vector3.Angle(frame.up,desired)*Mathf.Deg2Rad;
            if(axis.sqrMagnitude>1e-12)axis=axis.normalized*err;
            input.pitch=Mathf.Clamp(-axis.x*7+w.x*3,-1,1);
            input.yaw=Mathf.Clamp(-axis.z*7+w.z*3,-1,1);
            input.roll=Mathf.Clamp(w.y*2,-1,1);
            Need(err<.75,"上升姿态超限");
            input.mainThrottle=(float)Math.Min(Plan.Throttle,Math.Max(.005,(Plan.Speed-horizontal)/(power.Thrust/Ship.GetTotalMass()*TimeWarp.fixedDeltaTime)));
        }
        void Fire(double t,V3 dv,string label){
            Need(dv.Len>0&&dv.Len+Cost+10<Budget&&Search.Covers(Ship.orbit,t),"机动超出剩余推进剂或轨道");
            var b=new BurnControl(Ship,t,dv);
            Need(b.Program.Start>Now+16&&b.Program.Impulse.Len+Cost+10<Budget,"调姿时间或推进剂不足");
            motor=b;Wake=b.Program.Start;
            Say(label+" "+OrbitBounds.DeltaText(dv.Len));
        }
        void Inject(){
            double time=Mode==Stage.Insert?cut+40:Now+30;
            var s=Search.At(Ship.orbit,time);var goal=Plan.Aim(Search.At(Mother.orbit,MeetUT));
            var a=ReturnWindow.Intercept(mu,s,goal,MeetUT-time,Plan.Floor,arcs);
            V3 dv=a.Start-s.V;
            double match=(a.End-goal.V).Len;
            Need(a.Start.Len>1&&match<Plan.Speed*.32&&Cost+dv.Len+match+30<Budget&&
                dv.Len<(Mode==Stage.Insert?Plan.Speed*.32:Math.Max(25,Plan.Speed*.06)),"实测交会成本或航路净空超限");
            Need(RendezvousGuard.Clear(new State(s.R,a.Start),Search.At(Mother.orbit,time),mu,MeetUT-time,Plan.Floor),
                "交会弧侵入保护区或低于安全高度");
            if(dv.Len<.0003){AfterBurn();return;}
            Fire(time,dv,Mode==Stage.Insert?"转入交会轨道":"中途修正");
        }
        void Match(){
            var here=Search.At(Ship.orbit,MeetUT);
            var there=Search.At(Mother.orbit,MeetUT);
            Need((here.R-Plan.Aim(there).R).Len<55,"母船等待点偏差过大");
            var dv=there.V-here.V;
            Need(dv.Len<Plan.Speed*.32,"交会速度偏差过大");
            Fire(MeetUT,dv,"匹配母船速度");
            double t=motor.Program.Start;
            Need(RendezvousGuard.Brake(Search.At(Ship.orbit,t),Search.At(Mother.orbit,t),mu,motor.Engine,motor.Program),
                "制动轨迹侵入保护区或无法安全交接");
        }
        void AfterBurn(){
            motor=null;ready=Now+.65;
            if(Mode==Stage.Insert||Mode==Stage.Trim&&trims<2){
                Mode=Stage.Trim;trims++;
                Wake=trims==1?Now+3:MeetUT-235;
                Say("滑行至修正点");
            }else if(Mode==Stage.Trim){
                Mode=Stage.Match;Wake=MeetUT-90;Say("接近母船");
            }else if(Mode==Stage.Match){
                Mode=Stage.Approach;Wake=Now+2;Say("复核相对运动");
            }
        }
        void HandOff(){
            Need(Mother.loaded&&Ship.orbit.PeA>0&&Ship.orbit.ApA>0,"目标未加载或伴飞轨道超差");
            double gap=(Ship.CoMD-Mother.CoMD).magnitude,rel=(Ship.obt_velocity-Mother.obt_velocity).magnitude;
            Need(Math.Abs(gap-Plan.StandOff)<80&&rel<1,"伴飞位置或相对速度超差");
            foreach(var engine in engines)engine.Shutdown();
            Say(string.Format("交会完成 {0:F2} m  {1:F3} m/s",gap,rel));
            Finish(Status);
        }
        void Guard(){
            Need(Ship!=null&&Ship==FlightGlobals.ActiveVessel&&Mother!=null&&Ship.mainBody==body&&Mother.mainBody==body&&
                Ship.parts.Count==parts&&Ship.referenceTransformId==control&&Ship.IsControllable&&
                !Ship.ActionGroups[KSPActionGroup.RCS]&&!Ship.ActionGroups[KSPActionGroup.SAS]&&
                Ship.patchedConicSolver!=null&&Ship.patchedConicSolver.maneuverNodes.Count==0,"载具、控制或目标状态改变");
            Need(MotorsReady(),"发动机状态变化");
        }
        internal override void Tick(){
            if(!Active||FlightDriver.Pause)return;
            try{
                if(Mode==Stage.Wait){
                    Need(Ship!=null&&Ship==FlightGlobals.ActiveVessel&&Mother!=null,"起飞条件改变");
                    bool waiting=Lease.Coast(LaunchUT-Now-14,true,true);
                    Need(Now<LaunchUT+.6,"发射窗口已过");
                    if(waiting||Now<LaunchUT)return;
                    BeginAscent();return;
                }
                Guard();
                Need(!Ship.packed&&TimeWarp.CurrentRateIndex==0,"上升和交会期间请保持常速");
                if(Mode==Stage.Rise||Now<ready)return;
                if(motor!=null){
                    if(motor.Finished)AfterBurn();
                    else Need(motor.Firing||Now<motor.Program.Start+.4,"错过点火");
                    return;
                }
                if(Mode==Stage.Insert){Inject();return;}
                if(Now<Wake)return;
                if(Mode==Stage.Trim)Inject();
                else if(Mode==Stage.Match)Match();
                else if(Mode==Stage.Approach)HandOff();
            }catch(Exception e){Fault(e.Message);}
        }
        internal override void Fly(FlightCtrlState input){
            if(!Active||FlightDriver.Pause)return;
            input.mainThrottle=0;
            if(Mode==Stage.Wait)return;
            try{
                Guard();Need(!Ship.packed&&TimeWarp.CurrentRateIndex==0,"检测到加速");
                Cost=power.Ve*Math.Log(startMass/Ship.GetTotalMass());
                if(Mode==Stage.Rise)Rise(input);
                else if(motor!=null&&!motor.Finished)motor.Step(input,Now);
            }catch(Exception e){Fault(e.Message);}
        }
    }
}
