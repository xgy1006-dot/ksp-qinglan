using System;
using UnityEngine;
using System.Linq;

namespace QingLan.Transfers
{
    internal sealed partial class PortStep : TranslationStep
    {
        ModuleDockingNode own,port;
        double radius,width,unresponsive,alignTime,acquireStart;
        V3 lastV,lastDemand;
        double exitRange,hulls,ownHull,nextProbe;
        const string Separating="退出保护范围并重新对准";
        internal override string ExternalResult {get{return own!=null&&port!=null&&own.part!=null&&port.part!=null&&own.part.vessel!=null&&own.part.vessel==port.part.vessel?"已确认两船合并":null;}}
        internal override void Command(string action,double value){
            if(action=="confirm"&&Guide.Step==DockStep.Hold)Guide.Commit=true;
            if(action=="back"){options.Auto=false;Guide.BackAway();}
        }
        internal override void Describe(FlightSnapshot f){
            base.Describe(f);f.Phase=Turning?"Turning":Guide.Step.ToString();
            if(Guide.Step==DockStep.Separate)f.Add("先径向外退并稳船 · 保护半径 {0:F1} m · 目标质心距 {1:F1} m",radius,exitRange);
            if(PartnerInfo!=null)f.Add(PartnerInfo);
            if(!Turning)f.Add("轴向 {0:F3} m    横向 {1:F3} m    夹角 {2:F2}°",Guide.Axial,Guide.Side,Guide.Angle*180/Math.PI);
            f.Add("检查接近通道和突出部，避障仅为近似估算");
            if(Guide.Step==DockStep.Hold&&!Guide.Commit)f.Confirm="确认通道畅通 · 执行最后 8 m 对接";
            if(Guide.Commit)f.Alternative="后撤至等待点";
        }
        static double Extent(Vessel v,Transform face,out double lateral){
            double envelope=1;lateral=.3;
            foreach(var p in v.parts){
                Vector3 delta=p.transform.position-face.position;
                double reach=.5;
                if(p.collider!=null){
                    Bounds b=p.collider.bounds;delta=b.center-face.position;reach=b.extents.magnitude;
                }
                envelope=Math.Max(envelope,delta.magnitude+reach);
                lateral=Math.Max(lateral,Vector3.ProjectOnPlane(delta,face.forward).magnitude+reach);
            }
            return envelope;
        }
        // Probe a swept corridor at the centre and around the chaser's envelope.
        // Keep the other vessel's own port out of the obstruction test.
        bool Obstacle()
        {
            Transform f=port.nodeTransform;
            foreach(Part p in Other.parts){
                if(p==port.part||p.collider==null||!p.collider.enabled||p.collider.isTrigger)continue;
                for(int i=-1;i<16;i++){
                    double angle=i*Math.PI*.25;
                    float ring=i<0?0:(float)(width*(i<8?.45:.9));
                    Vector3 point=f.position+f.forward*.12f+ring*(f.up*(float)Math.Sin(angle)+f.right*(float)Math.Cos(angle));
                    RaycastHit hit;
                    if(p.collider.Raycast(new Ray(point,f.forward),out hit,(float)radius)||
                       p.collider.Raycast(new Ray(point+f.forward*(float)radius,-f.forward),out hit,(float)radius))return true;
                }
            }
            return false;
        }
        // Bound all attitudes about the mass centre. Include secondary colliders
        // (e.g. deployed panels), not just each part's primary collider.
        static double Hull(Vessel v){
            Vector3 center=(Vector3)v.CoMD;
            double reach=0;
            foreach(var p in v.parts){
                reach=Math.Max(reach,(p.transform.position-center).magnitude+.5);
                foreach(var c in p.GetComponentsInChildren<Collider>()){
                    if(c==null||!c.enabled||c.isTrigger)continue;
                    Bounds box=c.bounds;
                    reach=Math.Max(reach,(box.center-center).magnitude+box.extents.magnitude);
                }
            }
            return reach;
        }
        void ProbeExit(ref DockSample s){
            s.Centers=Vec((Vector3)(Ship.CoMD-Other.CoMD));s.Drift=CenterVelocity();
            if(Now>=nextProbe||exitRange==0){
                nextProbe=Now+.5;
                ownHull=Hull(Ship);hulls=ownHull+Hull(Other);
                double arms=Guide.PortArm+(Ship.CoMD-(Vector3d)own.nodeTransform.position).magnitude;
                exitRange=radius+arms+(cooperative?9:3);
                bool power=false;
                foreach(var p in Ship.parts)foreach(PartResource a in p.Resources)
                    if(a.resourceName=="ElectricCharge"&&a.flowState&&a.amount>0)power=true;
                Check(power,"退避需要供电，请恢复电量后重试");
                if(s.Centers.Len>0){
                    // Check the swept chaser envelope against third-party parts.
                    // The two ships themselves are checked separately by guidance.
                    Vector3 from=(Vector3)Ship.CoMD;
                    double coast=s.Drift.Len*.75+s.Drift.Len*s.Drift.Len/Math.Max(.002,1.1*s.Accel-2*s.Gravity.Len);
                    Vector3 end=from+Live(s.Centers.Unit)*(float)(Math.Max(0,exitRange-s.Centers.Len)+coast+1);
                    foreach(var c in Physics.OverlapCapsule(from,end,(float)(ownHull+.6+coast),~0,QueryTriggerInteraction.Ignore)){
                        var part=c.GetComponentInParent<Part>();
                        if(part!=null&&part.vessel!=Ship&&part.vessel!=Other){s.ExitBlocked=true;break;}
                    }
                }
            }
            s.Hulls=hulls;s.ExitRange=exitRange;
        }
        static bool Compatible(ModuleDockingNode a,ModuleDockingNode b){
            return (a.nodeType==b.nodeType||a.nodeTypes!=null&&b.nodeTypes!=null&&a.nodeTypes.Overlaps(b.nodeTypes))&&
                !a.snapRotation&&!b.snapRotation&&a.gendered==b.gendered&&(!a.gendered||a.genderFemale!=b.genderFemale);
        }
        internal override void Enter(object data){
            Open(data);
            var v=Ship;var target=Other;
            var selected=FlightGlobals.fetch.VesselTarget;
            var chosen=selected as ModuleDockingNode;
            var root=v.GetReferenceTransformPart();
            var chosenOwn=root==null?null:root.FindModuleImplementing<ModuleDockingNode>();
            var pairs=(from a in v.FindPartModulesImplementing<ModuleDockingNode>()
                       where (chosenOwn==null||chosenOwn==a)&&FlightLimits.Ready(a)
                       from b in target.FindPartModulesImplementing<ModuleDockingNode>()
                       where (chosen==null||chosen==b)&&FlightLimits.Ready(b)&&Compatible(a,b)
                       select new {a,b}).Take(2).ToArray();
            Check(pairs.Length>0,"无可用兼容接口，请检查保护盖、规格和占用状态");
            Check(pairs.Length==1,"多个接口可用，请指定目标接口并从本船接口控制");
            Lease.Reference(v,pairs[0].a.part);
            Lease.Target(pairs[0].b);
            port=pairs[0].b;cooperative=options.Cooperate;
            Check(v!=null&&v==FlightGlobals.ActiveVessel&&v.loaded&&!v.packed&&v.IsControllable&&
                TimeWarp.CurrentRateIndex==0&&v.altitude>v.mainBody.atmosphereDepth&&!v.LandedOrSplashed,"需真空、可控和 1 倍速");
            Check(v.ctrlState.mainThrottle<.001&&FlightInputHandler.state.mainThrottle<.001&&
                v.patchedConicSolver!=null&&v.patchedConicSolver.maneuverNodes.Count==0,"清空节点并归零油门");
            Check(FlightLimits.Ready(port),"请将已加载且空闲的对接口设为目标");
            Other=port.GetVessel();
            Check(Other!=null&&Other!=v&&Other.loaded&&!Other.packed&&Other.mainBody==v.mainBody,"目标未加载或处于其他引力范围");
            root=v.GetReferenceTransformPart();
            Check(root!=null,"请切换到本船对接口控制");
            own=root.FindModuleImplementing<ModuleDockingNode>();
            Check(FlightLimits.Ready(own)&&Vector3.Dot(own.nodeTransform.forward,v.ReferenceTransform.up)>.99f,
                "请在本船空闲对接口选择从这里控制");
            Check(Compatible(own,port),
                "对接口规格不兼容或需要指定滚转角");
            Check(v.FindPartModulesImplementing<ModuleReactionWheel>().Count>0,"需要工作中的反作用轮");
            control=v.referenceTransformId;ourParts=v.parts.Count;theirParts=Other.parts.Count;
            jets=v.FindPartModulesImplementing<ModuleRCS>().ToArray();
            Capacity();
            double otherWidth,ourWidth;
            radius=Extent(v,own.nodeTransform,out ourWidth)+Extent(Other,port.nodeTransform,out otherWidth)+4;
            width=ourWidth;
            Guide.PortArm=(Other.CoMD-(Vector3d)port.nodeTransform.position).magnitude;
            var sample=Read(TimeWarp.fixedDeltaTime);
            Check(sample.R.Len>2&&sample.R.Len<1500&&sample.V.Len<8&&sample.Spin.Len<.012,"需在 2 至 1500 m 内，低相对速度且缓慢旋转");
            double available=sample.R.Len-radius;
            if(available>0)Check(Math.Pow(Math.Max(0,-sample.V.Dot(sample.R.Unit)),2)<1.1*Authority*available,"接近过快，请先减速");
            Check(!Obstacle(),"目标轴线受阻，换一个空旷接口");
            if(sample.OffAxisInside)ProbeExit(ref sample);
            Guide.Update(sample);
            Debug.Log("[QLDock] start "+Guide.Step+" "+Guide.Geometry(sample)+" centers="+sample.Centers.Len+
                " hulls="+sample.Hulls+" goal="+sample.ExitRange+" "+Guide.Reason);
            Check(Guide.Step!=DockStep.Abort,Guide.Reason);
            lastV=sample.V;Distance=sample.R.Len;Status="对准并接近";Active=true;
            if(Guide.Step==DockStep.Separate)Status=Separating;
            else BeginPartner(sample);
        }
        DockSample Read(double dt){
            var a=own.nodeTransform;var b=port.nodeTransform;
            Vector3 rel=own.part.rb.GetPointVelocity(a.position)-port.part.rb.GetPointVelocity(b.position);
            Vector3d ra=Ship.CoMD-Ship.mainBody.position,rb=Other.CoMD-Ship.mainBody.position;
            Vector3d g=(rb/Math.Pow(rb.magnitude,3)-ra/Math.Pow(ra.magnitude,3))*Ship.mainBody.gravParameter;
            return new DockSample{R=Vec(a.position-b.position),V=Vec(rel),Gravity=Vec(g),
                Normal=Vec(b.forward),Forward=Vec(a.forward),Spin=Vec(port.part.rb.angularVelocity),
                Rate=(own.part.rb.angularVelocity-port.part.rb.angularVelocity).magnitude,Dt=dt,
                Radius=radius,Blocked=false,Accel=Authority,CaptureSpeed=Math.Min(.25,Math.Min(port.captureMaxRvel,own.captureMaxRvel))};
        }
        internal override void Tick(){
            if(!Active||FlightDriver.Pause)return;
            try{
                if(options.Auto&&Guide.Step==DockStep.Hold)Guide.Commit=true;
                Check(Ship!=null&&Other!=null&&Ship==FlightGlobals.ActiveVessel&&Ship.IsControllable&&
                    !Ship.packed&&Other.loaded&&!Other.packed&&TimeWarp.CurrentRateIndex==0,"载具切换或时间加速");
                Check(Ship.parts.Count==ourParts&&Other.parts.Count==theirParts&&Ship.referenceTransformId==control&&
                    Ship.mainBody==Other.mainBody&&Ship.altitude>Ship.mainBody.atmosphereDepth,"构型、控制点或轨道环境改变");
                Check(FlightGlobals.fetch.VesselTarget as ModuleDockingNode==port&&
                    Ship.ActionGroups[KSPActionGroup.RCS]&&!Ship.ActionGroups[KSPActionGroup.SAS],"目标、RCS 或 SAS 已改变");
                Check(Ship.patchedConicSolver!=null&&Ship.patchedConicSolver.maneuverNodes.Count==0,"出现机动节点");
                Check(own!=null&&port!=null&&!own.IsDisabled&&!port.IsDisabled&&own.part.rb!=null&&port.part.rb!=null,"对接口不可用");
                if(attached)PartnerGuard();
                if(Now-lastScan>.6){
                    Capacity();lastScan=Now;
                    if(attached)Check(Other.situation==Vessel.Situations.ORBITING&&
                        (Other.patchedConicSolver==null||Other.patchedConicSolver.maneuverNodes.Count==0)&&
                        !Other.FindPartModulesImplementing<ModuleEngines>().Any(e=>e.finalThrust>.001f),"目标轨道、节点或推力改变");
                    Check(!Obstacle(),"轴线受阻，已交还控制");
                }
            }catch(Exception ex){Fail(ex.Message);}
        }
        internal override void Fly(FlightCtrlState input)
        {
            if(!Active||FlightDriver.Pause)return;
            input.mainThrottle=input.X=input.Y=input.Z=0;
            try{
                Check(Ship==FlightGlobals.ActiveVessel&&TimeWarp.CurrentRateIndex==0&&Ship.IsControllable&&
                    !Ship.packed&&!Other.packed&&Ship.referenceTransformId==control,"控制状态改变");
                double dt=TimeWarp.fixedDeltaTime;
                DockSample s=Read(dt);
                if(attached){
                    PartnerGuard();
                    if(Turning){WaitForPartner(input,s);return;}
                }
                // During magnetic capture KSP accelerates the ports together.
                // Do not fight the joint with the normal approach speed limiter.
                if(own.otherNode==port&&port.otherNode==own&&s.R.Len<1&&
                    own.state.StartsWith("Acquire")&&port.state.StartsWith("Acquire")){
                    if(acquireStart==0)acquireStart=Now;
                    Check(Now-acquireStart<10,"磁力捕获超时，检查接口");
                    Distance=s.R.Len;Status="磁力捕获 · 等待合并";
                    input.pitch=input.yaw=input.roll=0;
                    lastDrive=0;lastDemand=new V3();unresponsive=0;
                    return;
                }
                acquireStart=0;
                bool separating=Guide.Step==DockStep.Separate;
                if(separating)ProbeExit(ref s);
                V3 demand=Guide.Update(s);Distance=s.R.Len;
                if(separating&&Guide.Step!=DockStep.Separate){
                    Debug.Log("[QLDock] separate -> "+Guide.Step+" "+Guide.Geometry(s)+" "+Guide.Reason);
                    if(Guide.Step==DockStep.Outer){
                        lastDrive=unresponsive=0;lastDemand=new V3();
                        BeginPartner(s);
                        if(Turning){WaitForPartner(input,s);return;}
                    }
                }
                if(Guide.Step==DockStep.Abort){Fail(Guide.Reason);return;}
                var frame=Ship.ReferenceTransform;
                Vector3 axis=frame.InverseTransformDirection(Vector3.Cross(own.nodeTransform.forward,-port.nodeTransform.forward));
                if(axis.sqrMagnitude<1e-10f&&Guide.Angle>3)axis=Vector3.right;
                if(axis.sqrMagnitude>1e-14f)axis=axis.normalized*(float)Guide.Angle;
                Vector3 w=frame.InverseTransformDirection(own.part.rb.angularVelocity-port.part.rb.angularVelocity);
                if(separating){
                    // Suppress tumble without sweeping attachments towards the other ship.
                    axis=Vector3.zero;w=frame.InverseTransformDirection(own.part.rb.angularVelocity);
                }
                input.pitch=Mathf.Clamp(-axis.x*5+w.x*6,-1,1);
                input.yaw=Mathf.Clamp(-axis.z*5+w.z*6,-1,1);
                input.roll=Mathf.Clamp(w.y*3,-1,1);
                if(!separating&&Guide.Angle>.3){alignTime+=dt;Check(alignTime<45,"无法对准目标接口");}else alignTime=0;
                V3 velocity=separating?s.Drift:s.V;
                if(lastDrive==0){lastDrive=Now;lastV=velocity;}
                if(Now-lastDrive>.8){
                    double elapsed=Now-lastDrive;
                    double scale=lastDemand.Len;
                    V3 achieved=velocity-lastV-s.Gravity*elapsed;
                    if(scale>.012&&(separating||Guide.Angle<.08)&&s.Rate<.05&&achieved.Dot(lastDemand)<.08*scale*scale)unresponsive+=elapsed;
                    else unresponsive=0;
                    Check(unresponsive<2.3,"RCS 方向或推力响应异常");
                    lastDrive=Now;lastV=velocity;lastDemand=new V3();
                }
                lastDemand+=demand*dt;
                Vector3 local=frame.InverseTransformDirection(Live(demand));
                V3 keys=pulses.Step(RcsAllocator.Inputs(mixer.Balanced(mixer.Mix(Vec(local)),wheel)),dt);
                input.X=(float)keys.X;input.Y=(float)keys.Y;input.Z=(float)keys.Z;
                Status=Guide.Step==DockStep.Separate?Separating:Guide.Step==DockStep.Outer?"绕行至接口正前方":Guide.Step==DockStep.Line?"轴向接近":
                    Guide.Step==DockStep.Hold?"8 m 等待确认":Guide.Step==DockStep.Retreat?"退出并重新对准":
                    Guide.Step==DockStep.Contact?"等待磁力捕获":"低速对接";
            }catch(Exception ex){
                input.X=input.Y=input.Z=0;Fail(ex.Message);
            }
        }
    }
}
