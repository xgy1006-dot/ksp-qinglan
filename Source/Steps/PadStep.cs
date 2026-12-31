using System;
using System.Linq;
using System.Collections.Generic;
using UnityEngine;
using KSP.UI.Screens;

namespace QingLan.Transfers
{
    internal sealed class PadStep : AscentStep
    {
        internal LaunchStack Stack;
        internal ClimbPlan Plan;
        internal Vessel Ship;
        internal BurnControl Circular;
        internal double PeakQ,PeakG;
        internal bool Done;
        Part[] parts;
        PadPart[] snapshot;
        ModuleEngines[] firing=new ModuleEngines[0];
        double stamp,last,checkAt,nextHeat;
        int index,next;
        bool separating,started,coast,coastStage;
        float throttle;
        static double Now {get{return Planetarium.GetUniversalTime();}}
        static void Require(bool ok,string why){BurnControl.Require(ok,why);}
        PadSurvey survey;
        internal override void Enter(object data){
            var req=(PadRequest)data;survey=req.Analysis;
            Stack=survey.Stack;Plan=survey.Plan;Ship=survey.Ship;parts=survey.parts;snapshot=survey.snapshot;
            next=Ship.currentStage-1;survey.Validate();
            Prepare(req.Liftoff,req.Lead);
        }
        internal override void Describe(FlightSnapshot f){
            base.Describe(f);
            f.Add("峰值动压 {0:F1} kPa   峰值加速度 {1:F2} g",PeakQ,PeakG);
            if(Plan.Optimized)f.Add("优化上升 · 预计 Δv {0:F0}   阻力 {1:F0}   已用 {2:F0}",Plan.DV,survey.Forecast.Drag,Used);
            Telemetry.Motor(f,Circular);
        }
        void Activate(PadStage upcoming)
        {
            Require(next>=upcoming.Index&&Ship.currentStage==next+1&&StageManager.CanSeparate,"分级不同步或仍在冷却");
            var expected=new List<Part>();
            for(int i=0;i<snapshot.Length;i++){
                var s=snapshot[i];
                if(s.Stage!=next||s.Action==PadAction.None||s.Action==PadAction.Control)continue;
                bool engine=next==upcoming.Index&&upcoming.Motors.Contains(i);
                bool cut=next>upcoming.Index&&i==Stack.Stages[index].Cut;
                bool fairing=next>upcoming.Index&&s.Action==PadAction.Fairing;
                Require(engine||cut||fairing,"出现未授权的分级动作");
                if(fairing)Require(Ship.altitude>30000&&Ship.dynamicPressurekPa<5,"整流罩分离条件不足");
                Require(parts[i]!=null&&parts[i].vessel==Ship&&parts[i].inverseStage==next,"待分离零件已变动");
                expected.Add(parts[i]);
            }
            Require(expected.Count>0,"分级为空");
            foreach(var p in Ship.parts){
                if(p.inverseStage!=next)continue;
                int staged=0;
                foreach(PartModule module in p.Modules)if(module.stagingEnabled&&module.IsStageable()&&!VesselAnalysis.EngineShroud(module))staged++;
                Require(staged==(expected.Contains(p)?1:0),"检测到分级动作变动");
            }
            bool light=next==upcoming.Index;
            if(light){
                firing=upcoming.Motors.Select(i=>parts[i].FindModuleImplementing<ModuleEngines>()).ToArray();
                Require(firing.All(e=>e!=null&&!e.EngineIgnited),"发动机状态异常");
                Require(Math.Abs(Ship.GetTotalMass()-upcoming.Start)<Math.Max(.25,.01*upcoming.Start),"分离后质量异常");
            }
            StageManager.ActivateNextStage();next--;stamp=Now;started=true;
            if(light){
                index=Stack.Stages.IndexOf(upcoming);separating=false;
                Status="第 "+(index+1)+" 级上升";throttle=coastStage?0:1;
            }else{Status="安全分级";firing=new ModuleEngines[0];throttle=0;}
            Debug.Log("[QLP] "+stamp+" "+Status+" expected stage="+(next+1)+" mass="+Ship.GetTotalMass());
        }
        double Remaining(PadStage s)
        {
            double lf=0,ox=0;
            foreach(int i in s.Tanks){
                Require(parts[i]!=null&&parts[i].vessel==Ship,"油箱已脱离");
                lf+=VesselAnalysis.Resource(parts[i],"LiquidFuel");ox+=VesselAnalysis.Resource(parts[i],"Oxidizer");
            }
            return Math.Min(lf/.45,ox/.55);
        }
        void Separate(bool forCircle)
        {
            Require(index+1<Stack.Stages.Count&&index<Math.Max(Plan.Final,Plan.LastAuthorized),"当前级燃料不足，禁止进入载荷分级");
            separating=true;coastStage=forCircle;throttle=0;checkAt=Now+.12;
        }
        internal override void Tick()
        {
            double t=Now;
            if(Waiting(t))return;
            Require(t-Liftoff<1400&&Ship.altitude>0&&Ship.IsControllable,"上升超时或失控");
            if(!started){survey.Validate();Activate(Stack.Stages[0]);return;}

            if(Plan.Optimized&&Ship.altitude<70000){
                if(t>=nextHeat){
                    nextHeat=t+.25;
                    foreach(var part in Ship.parts)
                        Require(part.temperature<.8*part.maxTemp&&part.skinTemperature<.8*part.skinMaxTemp,
                            "优化上升部件温度已达温限 80%");
                }
                Require(Ship.dynamicPressurekPa<=40&&PeakG<=3.5,"优化上升动压或推力加速度超限");
                Require(Ship.dynamicPressurekPa<=5||Vector3.Angle(Ship.ReferenceTransform.up,Ship.srf_velocity)<=8,"优化上升攻角超过 8°");
                Require(Ship.srfSpeed<=2700&&Math.Sqrt(Math.Max(0,Ship.atmDensity))*Math.Pow(Ship.srfSpeed,3)<=650e6,
                    "优化上升空速或热流代理超限");
            }
            if(t-stamp<1.4)return;
            Require(Ship.currentStage==next+1,"分级未执行");
            if(separating){
                if(t>=checkAt)Activate(Stack.Stages[index+1]);
                return;
            }
            Require(firing.Length>0&&firing.All(e=>e!=null&&e.EngineIgnited&&e.part.vessel==Ship&&!e.flameout),"发动机未启动或意外熄火");
            if(Circular!=null){
                if(Circular.Finished){
                    Require(Math.Abs(Ship.orbit.PeA-Plan.Target)<2000&&Math.Abs(Ship.orbit.ApA-Plan.Target)<2000,"停泊轨道偏差超过 2 km");
                    Done=true;Finish("已完成停泊");
                }
                return;
            }
            var motor=Stack.Stages[index];
            double left=Remaining(motor),ap=Ship.orbit.ApA;
            if(ap>=Plan.Target)coast=true;
            if(coast&&ap<Plan.Target-65&&!coastStage)coast=false;
            if(!coast){
                if(left<motor.Reserve){Separate(false);return;}
                Require(Ship.verticalSpeed>-8&&Ship.dynamicPressurekPa<52,"上升速度或动压超限");
                return;
            }
            Status="滑行到圆化点";throttle=0;
            if(Ship.altitude<70500){
                Require(Ship.verticalSpeed>0,"未能穿过大气层");return;
            }
            double ut=t+Ship.orbit.timeToAp;
            State x=Search.At(Ship.orbit,ut);
            V3 impulse=x.R.Cross(x.V).Unit.Cross(x.R.Unit)*TransferMath.Circular(Ship.mainBody.gravParameter,x.R.Len)-x.V;
            double need=Ship.GetTotalMass()*(1-Math.Exp(-(impulse.Len+20)/(motor.Isp*9.80665)));
            if(need+motor.Reserve>left){Separate(true);return;}
            Require(Math.Abs(ap-Plan.Target)<2000&&Ship.orbit.timeToAp>15,"已错过圆化位置");
                Lease.Engines();
            double cap=AscentMath.MaxG*9.81*(Ship.GetTotalMass()-need)/motor.Thrust;
            Circular=new BurnControl(Ship,ut,impulse,true,null,cap);
            Require(Circular.Program.Start>t+12,"圆化对准时间不足");
            Status="远点圆化";
        }
        internal override void Fly(FlightCtrlState input)
        {
            input.mainThrottle=0;
            if(!started||Done)return;
            double t=Now;
            if(last!=t){
                double a=firing.Where(e=>e!=null).Sum(e=>e.finalThrust)/Ship.GetTotalMass();
                Used+=a*TimeWarp.fixedDeltaTime;last=t;
                PeakQ=Math.Max(PeakQ,Ship.dynamicPressurekPa);PeakG=Math.Max(PeakG,a/9.81);
            }
            if(Circular!=null){
                if(t>=Circular.Program.Start-35){
                    Require(Circular.Firing||t<Circular.Program.Start+.45,"错过圆化点火");
                    Circular.Step(input,t);
                }
                return;
            }
            double q=Ship.dynamicPressurekPa;
            double pitch=(Plan.Optimized?ClimbModel.Pitch(Plan,Ship.srfSpeed,Ship.verticalSpeed,q):
                AscentMath.Pitch(Plan,Ship.srfSpeed,Ship.verticalSpeed,q))*Math.PI/180;
            if(coast)pitch=Math.Atan2(Ship.verticalSpeed,Math.Max(1,Ship.srfSpeed));
            Transform tr=Ship.ReferenceTransform;
            Vector3 aim=Ship.upAxis*Math.Sin(pitch)+Ship.east*Math.Cos(pitch);
            Vector3 error=tr.InverseTransformDirection(Vector3.Cross(tr.up,aim));
            Vector3 w=Ship.angularVelocity;
            input.pitch=Mathf.Clamp(-error.x*5+w.x*6,-1,1);
            input.yaw=Mathf.Clamp(-error.z*5+w.z*6,-1,1);
            input.roll=Mathf.Clamp(w.y*3,-1,1);
            if(separating||coast||Ship.orbit.ApA>=Plan.Target)return;
            Require(Vector3.Dot(tr.up,aim)>.80,"上升方向偏离");
            double accel=Stack.Stages[index].ThrustAt(Ship.staticPressurekPa/101.325)/Ship.GetTotalMass();
            throttle=(float)(Plan.Optimized?ClimbModel.Throttle(Plan,q,accel,Ship.srfSpeed,Ship.verticalSpeed,Ship.altitude):
                AscentMath.Throttle(q,accel,Ship.verticalSpeed,Ship.altitude));
            input.mainThrottle=throttle;
        }
    }
}
