using System;
using System.Linq;
using UnityEngine;
using KSP.UI.Screens;
namespace QingLan.Transfers
{
    // A dedicated ascent program. Stage events are allowed only for this exact stack.
    internal sealed class CalibratedLaunchStep : AscentStep
    {
        internal Vessel V;
        int extra;
        internal bool Done;
        internal BurnControl Circular;
        int step;
        double last,stamp,next;
        ModuleEngines motor;
        float throttle;
        static double Now {get{return Planetarium.GetUniversalTime();}}
        void Log(string msg){Debug.Log("[QLA] "+Now.ToString("F3")+" "+msg+" m="+V.GetTotalMass().ToString("F4")+" dv="+Used.ToString("F3"));}
        internal override void Enter(object data)
        {
            Vessel v=Lease.Ship;double launch=(double)data;
            Prepare(launch,4);
            BurnControl.Require(StackProfile.Fits(v),"需要原始装载的 QL-J5 或 QL-J5A");
            V=v;Liftoff=launch;extra=v.parts.Count-18;
        }
        internal override void Describe(FlightSnapshot f){base.Describe(f);Telemetry.Motor(f,Circular);}
        void Stage(string msg,int expected,int index)
        {
            BurnControl.Require(V.currentStage==expected,"分级顺序已改变");
            Status=msg;Log(msg);
            StageManager.ActivateNextStage();stamp=Now;step++;
            motor=index<0?null:V.parts[index+extra].FindModuleImplementing<ModuleEngines>();
        }
        internal override void Tick()
        {
            double t=Now;
            if(Waiting(t))return;
            if(t>=next){
                next=t+5;
                Log("step="+step+" h="+V.altitude.ToString("F1")+" ap="+V.orbit.ApA.ToString("F1")+" speed="+V.srfSpeed.ToString("F1")+
                    " pitch="+(Math.Asin(Math.Min(1,Vector3d.Dot(V.upAxis,V.ReferenceTransform.up)))*57.29578).ToString("F1")+
                    " rate="+V.angularVelocity.magnitude.ToString("F3")+" throttle="+throttle.ToString("F2")+" parts="+V.parts.Count+" stage="+V.currentStage);
            }
            if(step==0){Stage("一级起飞",5,17);throttle=1;return;}
            if(t-stamp<1.35)return;
            BurnControl.Require(V.currentStage==(step<=3?5-step:step<=5?2:7-step),"分级未执行");
            if(step==1){
                BurnControl.Require(motor!=null&&motor.EngineIgnited,"一级未点火");
                BurnControl.Require(V.parts.Count==18+extra,"一级结构异常");
                if(V.GetTotalMass()<143.85||motor.flameout){
                    throttle=0;Stage("抛离一级",4,-1);
                }
            }else if(step==2){
                BurnControl.Require(V.parts.Count==13+extra,"一级分离异常");
                Stage("二级加速",3,12);throttle=1;
            }else if(step==3){
                BurnControl.Require(V.parts.Count==13+extra&&!motor.flameout,"二级推进异常");
                if(V.orbit.ApA>=90200){
                    throttle=0;step=4;stamp=t;Status="等待圆化";Log(Status);
                }
            }else if(step==4&&V.altitude>70200){
                Lease.Engines();
                double ut=t+V.orbit.timeToAp;
                State x=Search.At(V.orbit,ut);
                V3 impulse=x.R.Cross(x.V).Unit.Cross(x.R.Unit)*TransferMath.Circular(V.mainBody.gravParameter,x.R.Len)-x.V;
                Circular=new BurnControl(V,ut,impulse,true);
                BurnControl.Require(Circular.Program.Start>t+9,"圆化时间不足");
                step=5;Status="二级圆化";Log(Status+" start="+Circular.Program.Start+" dvCmd="+impulse.Len);
            }else if(step==5&&Circular.Finished){
                BurnControl.Require(V.orbit.PeA>75000&&V.orbit.ApA<110000,"停泊轨道超差");
                Log("parking pe="+V.orbit.PeA+" ap="+V.orbit.ApA);
                Stage("抛离二级",2,-1);
            }else if(step==6){
                BurnControl.Require(V.parts.Count==9+extra,"二级分离异常");
                Stage("上面级待命",1,8);
            }else if(step==7&&t-stamp>2){
                BurnControl.Require(motor.EngineIgnited&&V.parts.Count==9+extra,"上面级异常");
                Done=true;Finish("上面级就绪");Log("complete pe="+V.orbit.PeA+" ap="+V.orbit.ApA);

            }
            BurnControl.Require(t-Liftoff<650&&V.altitude>0,"上升超时或高度异常");
        }
        static float Axis(float a){return Mathf.Clamp(a,-1,1);}
        internal override void Fly(FlightCtrlState input)
        {
            input.mainThrottle=0;
            if(step==0||V.packed||TimeWarp.CurrentRateIndex>0)return;
            double t=Now;
            if(motor!=null&&t!=last)Used+=motor.finalThrust*TimeWarp.fixedDeltaTime/V.GetTotalMass();
            last=t;
            if(step==5){Circular.Step(input,t);return;}
            if(step>=4)return;
            double speed=V.srfSpeed;
            double pitch=Math.Max(0,90*Math.Exp(-Math.Max(0,speed-65)/740)-.004*speed);
            if(speed<65)pitch=90;
            double ang=pitch*Math.PI/180;
            Transform tr=V.ReferenceTransform;
            Vector3 aim=V.upAxis*Math.Sin(ang)+V.east*Math.Cos(ang);
            Vector3 error=tr.InverseTransformDirection(Vector3.Cross(tr.up,aim));
            Vector3 w=V.angularVelocity;
            input.pitch=Axis(-error.x*5+w.x*6);
            input.yaw=Axis(-error.z*5+w.z*6);
            input.roll=Axis(w.y*3);
            BurnControl.Require(Vector3.Dot(tr.up,aim)>.75,"上升姿态偏离");
            input.mainThrottle=throttle;
        }
    }
}
