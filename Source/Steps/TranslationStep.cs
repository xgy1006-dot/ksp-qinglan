using System;
using UnityEngine;
using System.Linq;

namespace QingLan.Transfers
{
    internal sealed class DockRequest {
        internal Vessel Target;
        internal bool Auto,Cooperate,Shutdown;
    }
    internal abstract class TranslationStep : FlightStep
    {
        internal Vessel Ship,Other;
        protected uint control;
        protected int ourParts,theirParts;
        protected ModuleRCS[] jets;
        internal DockGuidance Guide=new DockGuidance();
        internal double Distance,Authority;
        protected double lastScan,lastDrive;
        protected DockRequest options;
        protected RcsAllocator mixer;
        protected RcsPulse pulses=new RcsPulse();
        protected static V3 Vec(Vector3 x){return new V3(x.x,x.y,x.z);}
        protected static Vector3 Live(V3 x){return new Vector3((float)x.X,(float)x.Y,(float)x.Z);}
        protected static void Check(bool ok,string message){BurnControl.Require(ok,message);}
        protected static double Now {get{return Planetarium.GetUniversalTime();}}
        protected double wheel;
        protected void Capacity(){
            mixer=VesselAnalysis.Scan(Ship,jets,out wheel);
            Check(wheel>0,"需要可用的三轴反作用轮");
            
            Authority=mixer.Capability(wheel);
            Check(Authority>=.015,"六向制动不足，请检查 RCS 燃料、喷口偏心和反作用轮");
        }

        protected void Open(object data){
            options=(DockRequest)data;
            Ship=Lease.Ship;Other=options.Target;
            Check(Other!=null&&Other!=Ship&&Other.loaded&&Other.mainBody==Ship.mainBody&&!Ship.packed,"目标未进入物理范围");
            var selected=FlightGlobals.fetch.VesselTarget;
            Check(selected==null||selected.GetVessel()==Other,"目标已更改");
            Lease.Group(Ship,KSPActionGroup.SAS,false);
            Lease.Group(Ship,KSPActionGroup.RCS,true);
        }
        internal override void Describe(FlightSnapshot f){
            f.Add("距离 {0:F2} m    相对速度 {1:F3} m/s",Distance,Guide.Speed);
            f.Add("可用加速度 {0:F3} m/s²   制动 {1:F2} m / {2:F1} s",Authority,Guide.Window.BrakeDistance,Guide.Window.BrakeTime);
        }
    }
    internal sealed class RcsApproachStep : TranslationStep
    {
        double checkRange,bestRange,progressUT;
        internal override void Enter(object data){
            Open(data);
            Vessel v=Ship,target=Other;
            if(options.Shutdown)foreach(var e in Ship.FindPartModulesImplementing<ModuleEngines>())if(e.EngineIgnited)e.Shutdown();
            if(!target.packed){Finish("接口已加载");return;}
            if(FlightGlobals.fetch.VesselTarget==null)Lease.Target(target);
            Check(v.IsControllable&&TimeWarp.CurrentRateIndex==0&&v.altitude>v.mainBody.atmosphereDepth&&
                v.situation==Vessel.Situations.ORBITING&&target.situation==Vessel.Situations.ORBITING&&
                v.ctrlState.mainThrottle<.001&&FlightInputHandler.state.mainThrottle<.001&&
                v.patchedConicSolver!=null&&v.patchedConicSolver.maneuverNodes.Count==0,"先在真空轨道清空节点并归零油门");
            control=v.referenceTransformId;ourParts=v.parts.Count;theirParts=target.parts.Count;
            jets=v.FindPartModulesImplementing<ModuleRCS>().ToArray();
            Capacity();
            Distance=(v.CoMD-target.CoMD).magnitude;
            double speed=(v.obt_velocity-target.obt_velocity).magnitude;
            checkRange=Math.Min(175,Other.vesselRanges.orbit.unpack-15);
            Check(checkRange>50&&Distance>checkRange&&Distance<1500&&speed<8&&speed*speed<Authority*(Distance-checkRange),
                "超出 RCS 制动范围，请先匹配速度");
            bestRange=Distance;progressUT=Now;
            Status="RCS 接近 · 等待接口加载";Active=true;
        }
        internal override void Tick(){
            Check(Ship!=null&&Other!=null&&Ship==FlightGlobals.ActiveVessel&&Ship.IsControllable&&TimeWarp.CurrentRateIndex==0&&
                Ship.referenceTransformId==control&&Ship.mainBody==Other.mainBody&&Ship.parts.Count==ourParts&&
                !Ship.packed&&Other.loaded&&Ship.patchedConicSolver.maneuverNodes.Count==0&&
                Ship.ActionGroups[KSPActionGroup.RCS]&&!Ship.ActionGroups[KSPActionGroup.SAS],"RCS 接近条件改变");
            var target=FlightGlobals.fetch.VesselTarget;
            Check(target!=null&&target.GetVessel()==Other,"目标已改变");
            if(!Other.packed&&Now>lastDrive+.35){
                Finish("转入接口对准");
                return;
            }
            if(Other.packed)lastDrive=Now;
            if(Now-lastScan>.6){Capacity();lastScan=Now;}
            if(Distance<bestRange-.5){bestRange=Distance;progressUT=Now;}
            Check(Now-progressUT<45,"接近停滞或目标接口未加载");
        }
        internal override void Fly(FlightCtrlState input){
            input.mainThrottle=input.X=input.Y=input.Z=0;
            var tr=Ship.ReferenceTransform;
            // Packed and unpacked transforms can be one physics tick apart.
            // Evaluate both osculating states at one UT before differencing.
            double t=Now;
            var ownState=Search.At(Ship.orbit,t);
            var targetState=Search.At(Other.orbit,t);
            Vector3d r=Search.Write(ownState.R-targetState.R).xzy,v=Search.Write(ownState.V-targetState.V).xzy;
            Distance=r.magnitude;Guide.Speed=v.magnitude;
            Check(Distance>checkRange-15&&Distance<1550&&Guide.Speed<9,"接近位置或速度超差");
            double gap=Math.Max(0,Distance-checkRange);
            double a=.55*Authority,closing=Math.Max(0,-Vector3d.Dot(v,r.normalized));
            double speed=Math.Min(6,Math.Min(gap*.25,Math.Sqrt(a*gap)));
            Guide.Window=new DockWindow{Reserve=a,BrakeDistance=closing*closing/(2*a),BrakeTime=closing/a,
                Delay=closing>.01?Math.Max(0,gap/closing-closing/(2*a)):double.PositiveInfinity};
            Vector3d ra=Search.Write(ownState.R).xzy,rb=Search.Write(targetState.R).xzy;
            var gravity=(rb/Math.Pow(rb.magnitude,3)-ra/Math.Pow(ra.magnitude,3))*Ship.mainBody.gravParameter;
            var force=(-r.normalized*speed-v)*.9-gravity;
            if(force.magnitude>Authority)force=force.normalized*Authority;
            var local=Vec(tr.InverseTransformDirection((Vector3)force));
            var keys=pulses.Step(RcsAllocator.Inputs(mixer.Balanced(mixer.Mix(local),wheel)),TimeWarp.fixedDeltaTime);
            input.X=(float)keys.X;input.Y=(float)keys.Y;input.Z=(float)keys.Z;
            Vector3 w=Ship.angularVelocity;
            input.pitch=Mathf.Clamp(w.x*3,-1,1);input.yaw=Mathf.Clamp(w.z*3,-1,1);input.roll=Mathf.Clamp(w.y*3,-1,1);
        }
    }
}
