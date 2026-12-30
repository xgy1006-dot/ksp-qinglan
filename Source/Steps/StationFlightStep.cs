using System;
using System.Linq;
using UnityEngine;
using KSP.UI.Screens;

namespace QingLan.Transfers
{
    // Keep one authority through the finite arcs and the staging transient.
    // Handoff to the ordinary RCS / physical port steps only after velocity match.
    internal sealed class StationFlightStep : FlightStep
    {
        Vessel v,station;
        Part[] parts;
        LaunchStack stack;
        StationRoute route;
        ModuleRCS[] jets;
        ModuleEngines[] engines;
        int index,next;
        double epoch,cost,mono0,err,speed,mark,angle,lastScan,torque,lastDv;
        bool separating,rails;
        RcsAllocator mix;
        RcsPulse pulses=new RcsPulse();
        Vector3 pointing;
        ModuleDockingNode receiving;
        double settled;
        bool aligning;
        string phase="";
        static double Now{get{return Planetarium.GetUniversalTime();}}
        static void Need(bool pass,string why){if(!pass)throw new InvalidOperationException(why);}
        static V3 Vec(Vector3d x){return Search.Read(x.xzy);}
        double Mono(){return v.parts.Sum(p=>VesselAnalysis.Resource(p,"MonoPropellant"));}
        internal override double Expense{get{return cost;}}
        void Phase(string name){
            if(phase==name)return;
            phase=Status=name;
            Debug.Log("[QLStation] "+Now.ToString("F3")+" "+name+" dv="+cost+" m="+v.GetTotalMass());
        }
        internal override void Describe(FlightSnapshot f){
            if(route==null)return;
            f.Phase=phase;f.Stage=index+1;f.Countdown=Math.Max(0,route.Arrival-(Now-epoch));
            f.Angle=angle;f.Residual=speed;
            f.Add("目标 {0}   转面 {1:F2}°   第 {2}/{3} 级",station.vesselName,route.Angle*180/Math.PI,index+1,stack.Stages.Count);
            f.Add("轨迹偏差 {0:F2} m    速度差 {1:F3} m/s",err,speed);
            f.Add("指向差 {0:F2}°   已用单推 {1:F2} kg",angle,(mono0-Mono())*1000);
            f.Add("距交会 {0:F1} s    主机预计 {1:F1} m/s",f.Countdown,route.Required);
        }
        internal override void Enter(object data){
            v=Lease.Ship;station=(Vessel)data;
            var body=v.mainBody;
            Need(v.Landed&&!body.atmosphere&&v.IsControllable&&!v.packed&&v.srfSpeed<.15&&
                Vector3.Dot(v.ReferenceTransform.up,v.upAxis)>.99&&TimeWarp.CurrentRateIndex==0,"需要无大气天体地面直立停稳");
            Need(!v.ActionGroups[KSPActionGroup.SAS]&&!v.ActionGroups[KSPActionGroup.RCS]&&
                v.ctrlState.mainThrottle<.001&&FlightInputHandler.state.mainThrottle<.001&&
                v.patchedConicSolver.maneuverNodes.Count==0,"关闭 SAS/RCS，清空节点并归零油门");
            Need(station.mainBody==body&&station.orbit.eccentricity<1e-5&&
                v.FindPartModulesImplementing<ModuleDockingNode>().Any(FlightLimits.Ready),"需同天体圆轨道站和可用端口");
            parts=v.parts.ToArray();
            Need(!v.FindPartModulesImplementing<ModuleEngines>().Any(e=>e.EngineIgnited)&&
                !parts.Any(p=>p.FindModuleImplementing<CompoundParts.CModuleFuelLine>()!=null),"需未点火且无跨级油管");
            next=v.currentStage-1;
            var analysis=new VesselAnalysis(v);
            stack=LaunchStack.Read(parts.Select(p=>VesselAnalysis.Read(p,parts,v)).ToArray(),next,analysis.Gravity);
            jets=v.FindPartModulesImplementing<ModuleRCS>().ToArray();
            mix=VesselAnalysis.Scan(v,jets,out torque);
            double rcs=mix.Capability(torque);
            Need(rcs>=.015&&torque>0,"六向平移或反作用轮不足");
            mono0=Mono();
            var stages=stack.Stages.Select((s,i)=>{
                double upper=i+1<stack.Stages.Count?stack.Stages[i+1].Start:mono0;
                return new VacuumStage(s.Start-s.Fuel-upper,s.Fuel,s.Thrust,s.Isp,s.Motors.Length,s.Offset);
            }).ToArray();
            double inertia=Math.Max(analysis.Inertia.x,Math.Max(analysis.Inertia.y,analysis.Inertia.z));
            var vehicle=new VacuumStack(stages,mono0,rcs*v.GetTotalMass()/.65,torque,inertia,
                Math.Min(.45,Math.Sqrt(torque/inertia)),2,0);
            epoch=Now;
            State target=Search.At(station.orbit,epoch);
            V3 pole=target.R.Cross(target.V).Unit;
            target.V=pole.Cross(target.R.Unit)*Math.Sqrt(body.gravParameter/target.R.Len);
            V3 site=Vec(v.CoMD-body.position);
            double targetMass=station.loaded?station.GetTotalMass():station.protoVessel.protoPartSnapshots.Sum(p=>
                (double)p.mass+p.resources.Sum(a=>a.amount*a.definition.density));
            Debug.Log("[QLStation] survey mass="+vehicle.Mass+" gravity="+analysis.Gravity+" target="+targetMass+" wheel="+torque+" I="+inertia+" rcs="+rcs);
            var pad=new StationSite(body.gravParameter,site.Len,2*Math.PI/body.rotationPeriod,
                site,target,pole*6,targetMass,1,86400);
            route=new StationRoute(pad,vehicle,.58);
            JobPlan.Budget=route.Budget;
            Debug.Log("[QLStation] initial "+v.latitude+" "+v.longitude+" r="+site.Len+" mass="+vehicle.Mass+
                " stages="+stages.Length+" rcs="+rcs+" torque="+torque+" inertia="+inertia+
                " angle="+route.Angle+" lift="+route.Lift+" node="+route.TurnStart+"-"+route.TurnEnd+
                " raise="+route.Raise+" meet="+route.Arrival+" dv="+route.Required+" plane="+route.TurnCost);
            foreach(var s in stages)Debug.Log("[QLStation] dry="+s.Dry+" fuel="+s.Fuel+" thrust="+s.Force+" isp="+s.Isp+" arm="+s.Arm);
            Lease.Engines();pointing=v.ReferenceTransform.up;
            Phase("起飞");
        }
        void Stage(){
            var s=stack.Stages[index];
            bool cut=separating;
            int[] expected=cut?new[]{s.Cut}:s.Motors;
            Need(next==v.currentStage-1&&expected.All(i=>i>=0&&parts[i]!=null&&parts[i].vessel==v&&parts[i].inverseStage==next),"计划级序改变");
            foreach(var p in v.parts.Where(p=>p.inverseStage==next)){
                int n=p.Modules.Cast<PartModule>().Count(m=>m.stagingEnabled&&m.IsStageable());
                Need(n==(expected.Contains(Array.IndexOf(parts,p))?1:0),"分级动作不符 "+p.name);
            }
            Need(StageManager.CanSeparate,"分级仍在冷却");
            if(!cut)engines=s.Motors.Select(i=>parts[i].FindModuleImplementing<ModuleEngines>()).ToArray();
            StageManager.ActivateNextStage();next--;mark=Now;
            if(cut){index++;separating=false;engines=null;}
            Debug.Log("[QLStation] "+Now+" "+(cut?"separate":"activate")+" next="+next);
        }
        internal override void Tick(){
            double t=Now-epoch;
            Need(station!=null&&station.mainBody==v.mainBody&&v.IsControllable&&
                !v.ActionGroups[KSPActionGroup.SAS]&&v.currentStage==next+1,"空间站、级序或控制状态变化");
            Need(t<route.Arrival+60&&(!v.Landed||t<8),"起飞或交会超时");
            if(engines==null||separating){
                if(Now-mark>.3&&StageManager.CanSeparate)Stage();
                return;
            }
            if(t>=route.Arrival){
                Need(station.loaded&&!station.packed,"空间站未进入物理范围");
                if(!aligning){
                    var targets=station.FindPartModulesImplementing<ModuleDockingNode>().Where(FlightLimits.Ready).ToArray();
                    var own=v.FindPartModulesImplementing<ModuleDockingNode>().Where(FlightLimits.Ready).ToArray();
                    Need(targets.Length==1&&own.Length==1&&Vector3.Dot(own[0].nodeTransform.forward,v.ReferenceTransform.up)>.99f,
                        "到站预对准需唯一空闲接口及本船前向端口");
                    receiving=targets[0];aligning=true;
                    Phase("站外预对准");
                }
                Need(receiving!=null&&receiving.part.vessel==station&&FlightLimits.Ready(receiving),"接收端口状态改变");
                double gap=(v.CoMD-station.CoMD).magnitude;
                double rate=(v.rootPart.rb.angularVelocity-receiving.part.rb.angularVelocity).magnitude;
                double closing=(v.obt_velocity-station.obt_velocity).magnitude;
                double offset=Vector3.Angle(v.ReferenceTransform.up,-receiving.nodeTransform.forward);
                Need(gap>60&&gap<220&&closing<3,"站外预对准偏离安全范围");
                if(rate>.04||closing>.15||offset>4)settled=0;
                else if(settled==0)settled=Now;
                else if(Now-settled>=1){
                    Debug.Log("[QLStation] handoff angle="+offset+" rate="+rate+" rel="+closing+" range="+gap);
                    Finish("匹配完成，转入近距对接");return;
                }
            }
            bool wait=t>route.Lift+14&&t<route.TurnStart-38||t>route.TurnEnd+14&&t<route.Raise-38;
            if(wait&&(rails||err<8&&speed<.045&&v.ctrlState.mainThrottle<.001&&v.orbit.PeA>5000)){
                rails=Lease.Coast((t<route.TurnStart?route.TurnStart:route.Raise)-t-38,true);
                return;
            }
            if(rails){rails=Lease.Coast(0,false);return;}
            Need(!v.packed&&TimeWarp.CurrentRateIndex==0,"轨迹控制需要常速");
            if(Now-mark>.4){
                Need(engines.All(e=>e!=null&&e.EngineIgnited&&e.isOperational&&!e.flameout),"当前级发动机失效");
                var s=stack.Stages[index];
                double left=s.Tanks.Sum(i=>VesselAnalysis.Resource(parts[i],"LiquidFuel")+VesselAnalysis.Resource(parts[i],"Oxidizer"));
                if(left<s.Reserve){
                    Need(index+1<stack.Stages.Count,"主推进剂不足");
                    separating=true;mark=Now;Phase("级间分离");
                }
            }
        }
        internal override void Fly(FlightCtrlState input){
            input.mainThrottle=input.X=input.Y=input.Z=0;
            if(rails||separating||engines==null||v.packed||TimeWarp.CurrentRateIndex!=0)return;
            double t=Now-epoch,dt=TimeWarp.fixedDeltaTime;
            double mass=v.GetTotalMass(),force=engines.Sum(e=>e.finalThrust);
            if(Now>lastDv){cost+=force/mass*dt;lastDv=Now;}
            if(!aligning)Phase(t<route.Lift?"上升入轨":t<route.TurnStart?"等待交线":t<route.TurnEnd?"转面":t<route.Raise?"追赶":"交会制动");
            // KSP can change its world rotation while switching reference frames.
            // Project the reference into the live orbit basis at the same UT.
            State target=Search.At(station.orbit,Now);
            V3 initial=route.Site.Station.R.Unit;
            double theta=t*route.Site.Station.V.Len/route.Site.Station.R.Len;
            V3 predicted=initial*Math.Cos(theta)+route.Pole.Cross(initial)*Math.Sin(theta);
            V3 axis=target.R.Cross(target.V).Unit;
            V3 tangent=route.Pole.Cross(predicted),live=axis.Cross(target.R.Unit);
            Func<V3,V3> map=x=>target.R.Unit*x.Dot(predicted)+live*x.Dot(tangent)+axis*x.Dot(route.Pole);
            var p=route.At(t);
            V3 dr=map(p.R)-Vec(v.CoMD-v.mainBody.position),dv=map(p.V)-Vec(v.obt_velocity);
            err=dr.Len;speed=dv.Len;
            Need(err<850&&speed<40&&v.angularVelocity.magnitude<1.1,"轨迹或姿态超限");
            var mid=route.At(t+.5*dt);
            V3 wanted=map(mid.A-route.Site.Gravity(mid.R))+dr*.009+dv*.20;
            bool coast=t>route.Lift&&t<route.TurnStart||t>route.TurnEnd&&t<route.Raise;
            // Brake rotation before the port controller takes over. While slewing
            // keep the stand-off with translation jets, never a misaligned engine.
            if(aligning)pointing=-receiving.nodeTransform.forward;
            else if(coast&&wanted.Len<.12){
                var future=route.At((t<route.TurnStart?route.TurnStart:route.Raise)+3);
                pointing=(Vector3)Search.Write((map(future.A-route.Site.Gravity(future.R))).Unit).xzy;
            }else if(wanted.Len>.065)pointing=(Vector3)Search.Write(wanted.Unit).xzy;
            var frame=v.ReferenceTransform;
            Vector3 turn=frame.InverseTransformDirection(Vector3.Cross(frame.up,pointing)),w=v.angularVelocity;
            angle=Vector3.Angle(frame.up,pointing);
            if(turn.sqrMagnitude<=1e-12&&angle>179)turn=Vector3.right;
            if(turn.sqrMagnitude>1e-12)turn=turn.normalized*Mathf.Min(.17f,(float)angle*Mathf.Deg2Rad);
            input.pitch=Mathf.Clamp(-turn.x*7+w.x*3,-1,1);
            input.yaw=Mathf.Clamp(-turn.z*7+w.z*3,-1,1);
            input.roll=Mathf.Clamp(w.y*2,-1,1);
            var dir=Vec(frame.up);
            double thrust=stack.Stages[index].Thrust;
            if(!aligning&&angle<15&&wanted.Len>.035)input.mainThrottle=(float)Math.Max(0,Math.Min(1,wanted.Dot(dir)*mass/thrust));
            var trim=wanted-dir*(input.mainThrottle*thrust/mass);
            if(Now-lastScan>1){mix=VesselAnalysis.Scan(v,jets,out torque);lastScan=Now;Need(torque>0,"姿控力矩不足");}
            if(t>route.Lift-15&&!v.ActionGroups[KSPActionGroup.RCS])Lease.Group(v,KSPActionGroup.RCS,true);
            if(v.ActionGroups[KSPActionGroup.RCS]&&trim.Len>.0008){
                var local=VesselAnalysis.Vec(frame.InverseTransformDirection((Vector3)Search.Write(trim).xzy));
                var keys=pulses.Step(RcsAllocator.Inputs(mix.Balanced(mix.Mix(local),torque)),dt);
                input.X=(float)keys.X;input.Y=(float)keys.Y;input.Z=(float)keys.Z;
            }
        }
    }
}
