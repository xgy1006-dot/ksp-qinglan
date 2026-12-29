using System;
using UnityEngine;
namespace QingLan.Transfers {
    internal static class WingSensors {
        const double Rad=180/Math.PI;
        internal static Sample Read(Vessel v)
        {
            Transform t=v.ReferenceTransform;
            Vector3 f=t.up, right=t.right, down=t.forward, up=v.upAxis, vel=v.srf_velocity;
            return new Sample {
                Alt=v.altitude, Agl=v.radarAltitude, Speed=v.srfSpeed, Climb=v.verticalSpeed,
                Q=v.dynamicPressurekPa,
                Heading=Guidance.Wrap(Rad*Math.Atan2(Vector3.Dot(f,v.east),Vector3.Dot(f,v.north))),
                Pitch=Rad*Math.Asin(Guidance.Clamp(Vector3.Dot(f,up),1)),
                Bank=Rad*Math.Atan2(-Vector3.Dot(right,up),-Vector3.Dot(down,up)),
                Alpha=v.srfSpeed<5?0:Rad*Math.Atan2(Vector3.Dot(vel,down),Vector3.Dot(vel,f))
            };
        }
        internal static bool InAir(Vessel v){return v!=null&&v.mainBody!=null&&v.mainBody.atmosphere&&v.altitude<v.mainBody.atmosphereDepth;}
        internal static string Block(Vessel v,Sample s,bool active)
        {
            if (v==null || v!=FlightGlobals.ActiveVessel || !FlightGlobals.ready || !v.loaded
                || v.packed || v.HoldPhysics || !v.IsControllable || v.isEVA) return "载具不可控";
            if (!InAir(v) || v.LandedOrSplashed || v.situation!=Vessel.Situations.FLYING) return "需在大气层内飞行";
            if (TimeWarp.CurrentRateIndex!=0) return "请回到 1 倍速";
            if (v.ActionGroups[KSPActionGroup.SAS]) return "请关闭 SAS";
            if (!s.Valid) return "遥测无效";
            if (s.Agl<(active?35:100)) return "离地高度不足";
            if (s.Speed<(active?35:50) || s.Q<(active?.45:.8)) return "速度或动压过低";
            if (Math.Abs(s.Pitch)>(active?40:22) || Math.Abs(s.Bank)>(active?60:35)
                || Math.Abs(s.Alpha)>(active?18:12)) return "请先稳定姿态";
            return null;
        }
    }
    internal sealed class WingOptions {
        internal bool AssistOnly,Turn,Rudder;
    }
    internal sealed class WingStep : FlightStep {
        Guidance controller;
        Vessel ship;
        SplitRudder split;
        bool rudderEnabled,stickHold;
        internal override bool ManualAxes {get{return true;}}
        internal override void Describe(FlightSnapshot f){
            f.Wing=true;f.Stabilized=stickHold;f.Rudder=rudderEnabled;
            if(split!=null){f.Left=split.Left;f.Right=split.Right;f.Beta=split.Beta;}
            if(controller!=null){f.Holding=true;f.TargetAlt=controller.TargetAlt;f.TargetHeading=controller.TargetHeading;f.Turn=controller.Turn;}
        }
        internal override void Enter(object data){
            ship=Lease.Ship;split=SplitRudder.Detect(ship);
            var opt=(WingOptions)data;
            rudderEnabled=opt.Rudder&&split!=null;
            Status="手飞增稳";
            if(!opt.AssistOnly)Hold(opt.Turn);
        }
        void Hold(bool turn){
            var x=WingSensors.Read(ship);
            var issue=WingSensors.Block(ship,x,false);
            if(issue!=null)throw new InvalidOperationException(issue);
            controller=new Guidance(x,turn,rudderEnabled&&split.Preset);
            Status=turn?"定高 · 航向保持":"定高 · 机翼改平";
        }
        internal override void Command(string action,double value){
            if(action=="hold")Hold(value>0);
            if(action=="rudder")rudderEnabled=true;
            if(controller==null)return;
            if(action=="alt")controller.TargetAlt=Math.Max(100,controller.TargetAlt+value);
            if(action=="heading")controller.TargetHeading=Guidance.Wrap(controller.TargetHeading+value);
        }
        internal override void Exit(){if(split!=null)split.Close();}
        internal override void Tick(){
            if(controller==null)return;
            var why=WingSensors.Block(ship,WingSensors.Read(ship),true);
            if(why!=null)Fail(why);
        }
        double pitchAim, bankAim, oldPitch, oldBank, pr, br, neutral;
        void Assist(FlightCtrlState input)
        {
            if (ship.situation!=Vessel.Situations.FLYING || ship.dynamicPressurekPa<1.5 ||
                ship.srfSpeed<55 || !rudderEnabled || ship.ActionGroups[KSPActionGroup.SAS])
            {stickHold=false;return;}
            Sample x=WingSensors.Read(ship);
            double dt=TimeWarp.fixedDeltaTime;
            if(!x.Valid || Math.Abs(x.Pitch)>50 || Math.Abs(x.Bank)>70 || !(dt>0 && dt<=.10))
            {stickHold=false;return;}
            if(!stickHold)
            {
                oldPitch=pitchAim=x.Pitch;oldBank=bankAim=x.Bank;pr=br=0;
                neutral=Math.Min(.48,3.6/(x.Q+1)+.043);stickHold=true;
            }
            double weight=dt/(.07+dt);
            pr+=weight*((x.Pitch-oldPitch)/dt-pr);
            br+=weight*((x.Bank-oldBank)/dt-br);
            oldPitch=x.Pitch;oldBank=x.Bank;
            pitchAim=Guidance.Clamp(pitchAim+input.pitch*13*dt,25);
            bankAim=Guidance.Clamp(bankAim+input.roll*35*dt,42);
            double e=pitchAim-x.Pitch;
            neutral=Guidance.Clamp(neutral+.012*Guidance.Clamp(e,3)*dt,.53);
            input.pitch=(float)Guidance.Clamp(neutral+.071*e-.009*pr,.85);
            input.roll=(float)Guidance.Clamp(.026*(bankAim-x.Bank)-.004*br,.8);
        }
        internal override void Fly(FlightCtrlState state){
            if(split!=null){
                try{
                    if(!split.Intact(ship)) {
                        split.Close();split=null;stickHold=false;Fail("控制点或阻力舵改变");return;
                    }
                    if (WingSensors.InAir(ship) && rudderEnabled && ship==FlightGlobals.ActiveVessel && ship.IsControllable && !ship.packed &&
                        ship.ReferenceTransform!=null && !ship.Splashed && ship.srfSpeed>38 && TimeWarp.CurrentRateIndex==0
                        && !ship.ActionGroups[KSPActionGroup.SAS])
                    {
                        split.Step(ship,state.yaw,TimeWarp.fixedDeltaTime);
                        if(controller==null) {
                            if(split.Preset)Assist(state);
                            return;
                        }
                        if(Guidance.Manual(0,0,state.yaw)){
                            controller.Turn=false;
                            Status="定高改平 · 航向锁定已解除";
                        }
                    }
                    else {stickHold=false;split.Close();}
                }catch(Exception ex){split.Close();split=null;Fail("阻力舵故障");Debug.LogException(ex);}
            }
            if(controller==null)return;
            try
            {
                if(ship==null || ship.ReferenceTransform==null)
                {Fail("控制点改变");return;}
                Sample x=WingSensors.Read(ship);
                string reason=WingSensors.Block(ship,x,true);
                if(reason!=null){Fail(reason);return;}
                if(Guidance.Manual(state.pitch,state.roll,split!=null && rudderEnabled?0:state.yaw))
                {Fail("手动输入");return;}
                controller.Step(x,TimeWarp.fixedDeltaTime);
                state.pitch=(float)controller.PitchOut;
                state.roll=(float)controller.RollOut;
            }
            catch(Exception ex){Fail("计算异常");Debug.LogException(ex);}
        }
    }
}
