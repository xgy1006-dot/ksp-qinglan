using System;
using System.Linq;
using UnityEngine;

namespace QingLan.Transfers
{
    internal sealed partial class PortStep
    {
        bool cooperative,attached;
        Part oldReference;
        uint partnerControl;
        double sweep,lastPartner;
        DockTurn turn;
        internal string PartnerNote;
        internal bool Turning {get{return turn!=null&&!turn.Locked;}}
        internal string PartnerInfo {
            get {
                if(turn==null)return PartnerNote;
                return string.Format("目标{0}    误差 {1:F2}°    角速 {2:F2}°/s",
                    turn.Locked?"已定向":"转向中",turn.Error*180/Math.PI,turn.Spin*180/Math.PI);
            }
        }
        V3 CenterVelocity(){
            return Vec(own.part.rb.GetPointVelocity((Vector3)Ship.CoMD)-
                port.part.rb.GetPointVelocity((Vector3)Other.CoMD));
        }
        double Margin(double speed,double gravity){
            return DockTurn.Margin((Ship.CoMD-Other.CoMD).magnitude,sweep,speed,Authority,gravity);
        }
        static Vector3 Acceleration(Vessel v){
            var w=VesselAnalysis.WheelTorque(v);var m=v.MOI;
            if(!(m.x>0&&m.y>0&&m.z>0))return Vector3.zero;
            return new Vector3(w.x/m.x,w.y/m.y,w.z/m.z);
        }
        static bool CanSteer(Vector3 a){
            return a.x>.001f&&a.y>.001f&&a.z>.001f&&TransferMath.Valid(a.magnitude);
        }
        string PartnerIssue(DockSample s){
            if(!Other.IsControllable||Other.HoldPhysics||Other.situation!=Vessel.Situations.ORBITING||
                Other.altitude<=Other.mainBody.atmosphereDepth||Other.isEVA)return "目标不可控或未在真空轨道";
            if(Other.ctrlState.mainThrottle>.0001f||Other.FindPartModulesImplementing<ModuleEngines>().Any(e=>e.finalThrust>.001f)||
                Other.patchedConicSolver!=null&&Other.patchedConicSolver.maneuverNodes.Count!=0)return "目标有推力或机动节点";
            if(Other.ActionGroups[KSPActionGroup.SAS]&&Other.Autopilot.Mode!=VesselAutopilot.AutopilotMode.StabilityAssist)
                return "目标已指定 SAS 朝向";
            if(!CanSteer(Acceleration(Other)))return "目标反作用轮不足";
            oldReference=Other.GetReferenceTransformPart();
            if(oldReference==null)return "无法保存目标控制点";
            // Each port sweeps about its own centre of mass. Reserve this
            // extra reach even for a side-mounted or aft-facing receiver.
            sweep=radius+Guide.PortArm+(Ship.CoMD-(Vector3d)own.nodeTransform.position).magnitude;
            if(!(Margin(CenterVelocity().Len,s.Gravity.Len)>0))return "距离不足以安全转向";
            return null;
        }
        void BeginPartner(DockSample s){
            if(!cooperative)return;
            PartnerNote=PartnerIssue(s);
            if(PartnerNote!=null){PartnerNote="单船接近 · "+PartnerNote;return;}
            turn=new DockTurn();partnerControl=port.part.flightID;
            lastPartner=Now;
            Lease.Group(Other,KSPActionGroup.SAS,false);
            Lease.Group(Other,KSPActionGroup.RCS,false);
            Lease.Reference(Other,port.part);
            Check(Other.GetReferenceTransformPart()==port.part&&Vector3.Dot(Other.ReferenceTransform.up,port.nodeTransform.forward)>.999f,
                "目标接口控制轴不符");
            Lease.Partner(Other);attached=true;
            Distance=(Ship.CoMD-Other.CoMD).magnitude;Guide.Speed=CenterVelocity().Len;
            Status="双船协同 · 制动并转向";
        }
        void PartnerGuard(){
            Check(Other!=null&&Other!=Ship&&Other.loaded&&!Other.packed&&!Other.HoldPhysics&&Other.IsControllable&&
                Other.referenceTransformId==partnerControl&&Other.parts.Count==theirParts&&port.part.vessel==Other&&
                !Other.ActionGroups[KSPActionGroup.SAS]&&!Other.ActionGroups[KSPActionGroup.RCS]&&
                Other.ctrlState.mainThrottle<.001f&&Ship==FlightGlobals.ActiveVessel&&TimeWarp.CurrentRateIndex==0&&
                FlightGlobals.fetch.VesselTarget as ModuleDockingNode==port,"目标控制状态改变，已停止协同");
            Check(Now-lastPartner<1,"未收到目标船姿态控制响应");
        }
        internal override void Partner(FlightCtrlState input){
            if(!Active||!attached||FlightDriver.Pause)return;
            try{
                if(own.part.vessel==port.part.vessel)return;
                PartnerGuard();
                lastPartner=Now;
                // The two stock ports may enter Acquire on different ticks.
                if(!Turning&&(own.otherNode==port||port.otherNode==own)&&
                    (own.otherNode==null||own.otherNode==port)&&(port.otherNode==null||port.otherNode==own)){
                    input.pitch=input.yaw=input.roll=0;return;
                }
                Check(FlightLimits.Ready(port)&&FlightLimits.Ready(own),"协同接口状态改变");
                var f=Other.ReferenceTransform;
                var omega=port.part.rb.angularVelocity;
                var a=Acceleration(Other);
                Check(CanSteer(a),"目标反作用轮不可用");
                V3 sight=Vec((Vector3)(Ship.CoMD-(Vector3d)port.nodeTransform.position));
                V3 delta=turn.Update(Vec(port.nodeTransform.forward),sight,Vec(omega),Vec(f.right),
                    CenterVelocity().Len,TimeWarp.fixedDeltaTime);
                Check(turn.Fault==null,turn.Fault);
                var axis=f.InverseTransformDirection(Live(delta));
                var w=f.InverseTransformDirection(omega);
                input.pitch=DockTurn.Axis(axis.x,w.x,a.x);
                input.yaw=DockTurn.Axis(axis.z,w.z,a.z);
                input.roll=DockTurn.Axis(0,w.y,a.y);
            }catch(Exception e){Fail(e.Message);}
        }
        // Brake using centre velocities. A rotating receiver's port velocity
        // contains omega cross arm and is not a translation to cancel.
        void WaitForPartner(FlightCtrlState input,DockSample s){
            V3 v=CenterVelocity();
            Check(Margin(v.Len,s.Gravity.Len)>0,"双船转向安全距离不足");
            V3 demand=DockTurn.Brake(v,s.Gravity,Authority);
            var frame=Ship.ReferenceTransform;
            var cmd=Vec(frame.InverseTransformDirection(Live(demand)));
            var keys=pulses.Step(RcsAllocator.Inputs(mixer.Balanced(mixer.Mix(cmd),wheel)),s.Dt);
            input.X=(float)keys.X;input.Y=(float)keys.Y;input.Z=(float)keys.Z;
            Vector3 w=frame.InverseTransformDirection(own.part.rb.angularVelocity);
            input.pitch=Mathf.Clamp(w.x*3,-1,1);input.yaw=Mathf.Clamp(w.z*3,-1,1);input.roll=Mathf.Clamp(w.y*3,-1,1);
            Distance=(Ship.CoMD-Other.CoMD).magnitude;Guide.Speed=v.Len;
            Status="双船协同 · "+(turn.Stable>0?"等待稳定":"制动并转向");
        }
    }
}
