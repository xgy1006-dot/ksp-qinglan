using System;
using System.Linq;
using UnityEngine;

namespace QingLan.Transfers
{
    // Short-lived sample. Never retain a part/module list across a vessel
    // change, staging event, docking operation or flight scene transition.
    internal sealed class VesselAnalysis
    {
        internal readonly ModuleEngines[] All,Active;
        internal readonly DriveModel Drive;
        internal readonly Vector3 Wheels;
        internal readonly double Gravity;
        internal readonly double WheelMin;
        internal readonly Vector3 Center,Inertia;
        internal readonly double[] Six=new double[6];
        internal double Authority;
        internal int JetCount,PortCount,FreePorts,Commands,Legs,Shields,Surfaces,Gimbals,Decouplers;
        internal double Electricity,Mono;
        internal ModuleDockingNode Split;
        internal int SplitCount;
        internal string StageInfo;
        internal bool HasRudders;
        internal Aerodynamics Air;
        internal static V3 Vec(Vector3 a){return new V3(a.x,a.y,a.z);}
        internal static double Rated(ModuleEngines e){return e.maxThrust*e.thrustPercentage*.01;}
        internal static Vector3 WheelTorque(Vessel v){
            Vector3 torque=Vector3.zero;
            foreach(var rw in v.FindPartModulesImplementing<ModuleReactionWheel>()){
                if(!rw.isEnabled)continue;
                Vector3 pos,neg;rw.GetPotentialTorque(out pos,out neg);
                torque+=Vector3.Max(pos,neg);
            }
            return torque;
        }
        static double Weakest(Vector3 torque){return Math.Min(torque.x,Math.Min(torque.y,torque.z));}
        internal static float Share(ModuleEngines e,int index){
            var weights=e.thrustTransformMultipliers;
            return weights!=null&&weights.Count==e.thrustTransforms.Count?
                weights[index]:1f/e.thrustTransforms.Count;
        }
        static void Engine(Vessel v,ModuleEngines e,DriveModel drive){
            if(!e.isEnabled||e.flameout||!e.isOperational||e.thrustPercentage<=0){
                drive.Reject("已点火发动机失效或限推为零");return;
            }
            if(e.throttleLocked||e.independentThrottle||e.useEngineResponseTime||e.minThrust>.001)
                drive.Reject("主机无法随油门即时归零");
            if(e.atmChangeFlow||e.useThrustCurve||e.useThrottleIspCurve||e.useVelCurveIsp||e.useAtmCurveIsp)
                drive.Reject("变流量或变比冲发动机需专用模型");
            double f=Rated(e),isp=e.atmosphereCurve.Evaluate(0);
            if(!(isp>0&&f>0&&e.thrustTransforms.Count>0)){drive.Reject("发动机参数无效");return;}
            drive.Engine(f,isp,e.atmosphereCurve.Evaluate((float)(v.staticPressurekPa/101.325)));
            var frame=v.ReferenceTransform;
            double sum=0;
            for(int i=0;i<e.thrustTransforms.Count;i++){
                var tr=e.thrustTransforms[i];
                double w=Share(e,i);sum+=w;
                var arm=frame.InverseTransformDirection((Vector3)((Vector3d)tr.position-v.CoMD));
                drive.Nozzle(Vec(arm),Vec(frame.InverseTransformDirection(-tr.forward)),w*f);
            }
            if(!(Math.Abs(sum-1)<.001))drive.Reject("喷口推力分配异常");
            double massPerMix=0;
            foreach(var p in e.propellants){
                if(p.resourceDef==null||!(p.ratio>0)||p.ignoreForIsp&&p.resourceDef.density>0){
                    drive.Reject("推进剂配比或质量模型不支持");return;
                }
                massPerMix+=p.resourceDef.density*p.ratio;
            }
            if(!(massPerMix>0)){drive.Reject("无法读取推进剂质量");return;}
            foreach(var p in e.propellants){
                p.UpdateConnectedResources(e.part);
                drive.Feed(p.id,p.totalResourceAvailable,f/(9.80665*isp*massPerMix)*p.ratio);
            }
        }
        internal VesselAnalysis(Vessel v,bool detail=false){
            var body=v.mainBody;
            double radius=body.Radius+v.altitude;
            Gravity=body.gravParameter/(radius*radius);
            Center=v.ReferenceTransform.InverseTransformDirection((Vector3)(v.CoMD-(Vector3d)v.ReferenceTransform.position));
            Inertia=v.MOI;
            Wheels=WheelTorque(v);WheelMin=Weakest(Wheels);
            All=v.FindPartModulesImplementing<ModuleEngines>().ToArray();
            Active=All.Where(e=>e.EngineIgnited).ToArray();
            Drive=new DriveModel{Mass=v.GetTotalMass()};
            foreach(var e in Active)Engine(v,e,Drive);
            if(!detail)return;
            var jets=v.FindPartModulesImplementing<ModuleRCS>().ToArray();
            JetCount=jets.Length;
            double wheel;
            var rc=Scan(v,jets,out wheel);
            Authority=rc.Capability(wheel,Six);
            var ports=v.FindPartModulesImplementing<ModuleDockingNode>();
            PortCount=ports.Count;FreePorts=ports.Count(FlightLimits.Ready);
            Split=Coupling(v,out SplitCount);
            foreach(var p in v.parts){
                var kit=Role(p);
                if((kit&Equipment.Command)!=0)Commands++;
                if((kit&Equipment.Feet)!=0)Legs++;
                if(p.FindModuleImplementing<ModuleAblator>()!=null)Shields++;
                if(p.FindModuleImplementing<ModuleGimbal>()!=null)Gimbals++;
                if(p.FindModuleImplementing<ModuleControlSurface>()!=null)Surfaces++;
                if(p.FindModuleImplementing<ModuleDecouplerBase>()!=null)Decouplers++;
                Electricity+=Units(p,"ElectricCharge");Mono+=Units(p,"MonoPropellant");
            }
            Air=Aerodynamics.ReadForces(v);
            HasRudders=SplitRudder.Detect(v)!=null;
            if(PadSurvey.AtPad(v)){
                try{
                    var parts=v.parts.ToArray();PadPart[] snapshot;
                    var stack=Stages(v,parts,out snapshot);
                    StageInfo="可识别 "+stack.Stages.Count+" 级    起飞推重比 "+stack.Stages[0].TWR.ToString("F2");
                }catch(ArgumentException ex){StageInfo=ex.Message;}
            }
        }
        static double Units(Part p,string key){
            var r=p.Resources.Get(key);
            return r!=null&&r.flowState?r.amount:0;
        }
        internal string Issue(double alignment){
            return Drive.Problem(alignment)??(WheelMin>0?null:"缺少有效三轴反作用轮");
        }
        internal string VerticalIssue(bool ascent){
            return Issue(ascent?.999:.995)??(Drive.Offset>=.08?"推力偏心过大":null);
        }
        internal void RequireDrive(double alignment){
            string why=Issue(alignment);
            if(why!=null)throw new InvalidOperationException(why);
        }
        internal void RequireVertical(bool ascent){
            string why=VerticalIssue(ascent);
            if(why!=null)throw new InvalidOperationException(why);
        }
        static Equipment Role(Part part){
            Equipment role=0;
            if(part.FindModuleImplementing<ModuleCommand>()!=null)role|=Equipment.Command;
            if(part.FindModuleImplementing<ModuleEngines>()!=null)role|=Equipment.Motor;
            if(part.FindModuleImplementing<ModuleDockingNode>()!=null)role|=Equipment.Port;
            var gear=part.FindModuleImplementing<ModuleWheelBase>();
            if(gear!=null&&gear.wheelType==WheelType.LEG)role|=Equipment.Feet;
            return role;
        }
        internal static bool Lander(Vessel v){
            Equipment kit=0;
            foreach(var p in v.parts)kit|=Role(p);
            return (kit&ModuleTree.Lander)==ModuleTree.Lander;
        }
        internal static ModuleDockingNode Coupling(Vessel v){
            int count;return Coupling(v,out count);
        }
        internal static ModuleDockingNode Coupling(Vessel v,out int count){
            count=0;
            var ports=v.FindPartModulesImplementing<ModuleDockingNode>();
            if(ports.Count<2)return null;
            var parts=v.parts;
            var positions=new System.Collections.Generic.Dictionary<Part,int>();
            for(int j=0;j<parts.Count;j++)positions.Add(parts[j],j);
            var parent=new int[parts.Count];
            var peer=new int[parts.Count];
            var hardware=new Equipment[parts.Count];
            for(int i=0;i<parts.Count;i++){
                var p=parts[i];peer[i]=-1;
                if(p.parent!=null&&!positions.ContainsKey(p.parent))return null;
                parent[i]=p.parent==null?-1:positions[p.parent];
                hardware[i]=Role(p);
            }
            foreach(var port in ports){
                var other=port.otherNode;
                if(other==null||other.otherNode!=port||other.part==null||!positions.ContainsKey(other.part))continue;
                int a=positions[port.part],b=positions[other.part];
                if(peer[a]!=-1||parent[a]!=b&&parent[b]!=a){count=-1;return null;}
                peer[a]=b;
            }
            int index=ModuleTree.Identify(parent,peer,hardware,out count);
            return index<0?null:ports.First(p=>p.part==parts[index]&&p.otherNode!=null);
        }
        internal static LaunchStack Stages(Vessel v,Part[] parts,out PadPart[] snapshot){
            if(parts.Any(p=>p.FindModuleImplementing<CompoundParts.CModuleFuelLine>()!=null)||
                v.FindPartModulesImplementing<ModuleEngines>().Any(e=>e.EngineIgnited))
                throw new ArgumentException("不支持燃料管或已点火发动机");
            snapshot=parts.Select(p=>Read(p,parts,v)).ToArray();
            return LaunchStack.Read(snapshot,v.currentStage-1);
        }
        internal static double Resource(Part p,string name)
        {
            var r=p.Resources.Get(name);
            return r!=null&&r.flowState?r.amount*r.info.density:0;
        }
        // Stock liquid engines expose their integral lower shroud as a second
        // stageable module. It leaves with the stack joint, not a payload event.
        internal static bool EngineShroud(PartModule module){
            var j=module as ModuleJettison;
            return j!=null&&j.isFairing&&j.bottomNodeName=="bottom"&&
                j.part.FindModuleImplementing<ModuleEngines>()!=null;
        }
        internal static PadPart Read(Part p,Part[] parts,Vessel v)
        {
            int parent=p.parent==null?-1:Array.IndexOf(parts,p.parent);
            var local=v.ReferenceTransform.InverseTransformPoint(p.transform.position);
            var part=new PadPart{Parent=parent,Stage=p.inverseStage,Mass=p.mass+p.GetResourceMass(),
                Fuel=Resource(p,"LiquidFuel"),Ox=Resource(p,"Oxidizer"),X=local.x,Z=local.z};
            var gate=p.FindModuleImplementing<ModuleToggleCrossfeed>();
            bool shared=gate==null?p.fuelCrossFeed:gate.crossfeedStatus;
            bool command=p.FindModuleImplementing<ModuleCommand>()!=null;
            if(command)part.Action=PadAction.Control;
            foreach(PartModule module in p.Modules){
                if(!module.stagingEnabled||!module.IsStageable()||EngineShroud(module))continue;
                if(part.Action!=PadAction.None){part.Action=PadAction.Other;break;}
                var e=module as ModuleEngines;
                var dec=module as ModuleDecouplerBase;
                part.Action=PadAction.Other;
                if(e!=null){
                    if(e.EngineIgnited||e.independentThrottle||e.throttleLocked||e.useEngineResponseTime||e.useThrustCurve||
                       e.minThrust>.001||e.atmChangeFlow||e.propellants.Count!=2||e.thrustTransforms.Count==0||
                       e.thrustTransforms.Any(tr=>Vector3.Dot(-tr.forward,v.ReferenceTransform.up)<.995f))continue;
                    var lf=e.propellants.FirstOrDefault(a=>a.name=="LiquidFuel");
                    var ox=e.propellants.FirstOrDefault(a=>a.name=="Oxidizer");
                    if(lf==null||ox==null||Math.Abs(lf.ratio/(lf.ratio+ox.ratio)-.45)>.0001)continue;
                    part.Action=PadAction.Motor;part.Thrust=e.maxThrust*e.thrustPercentage*.01;
                    part.Isp=e.atmosphereCurve.Evaluate(0);part.Sea=e.atmosphereCurve.Evaluate(1);
                    var pos=Vector3.zero;
                    for(int i=0;i<e.thrustTransforms.Count;i++)
                        pos+=v.ReferenceTransform.InverseTransformPoint(e.thrustTransforms[i].position)*Share(e,i);
                    part.X=pos.x;part.Z=pos.z;
                }else if(dec is ModuleDecouple&&!dec.isDecoupled&&!shared&&
                       (dec.isOmniDecoupler||dec.ExplosiveNode!=null&&dec.ExplosiveNode.attachedPart==p.parent))
                    part.Action=dec.isOmniDecoupler?PadAction.Separator:PadAction.Decouple;
                else if(module is ModuleProceduralFairing)part.Action=PadAction.Fairing;
            }
            return part;
        }
        static bool Fueled(ModuleRCS jet){
            if(jet.propellants==null||jet.propellants.Count==0)return false;
            foreach(var p in jet.propellants){
                p.UpdateConnectedResources(jet.part);
                if(!(p.totalResourceAvailable>0))return false;
            }
            return true;
        }
        internal static double Estimate(Vessel ship){
            double torque;
            var mix=Scan(ship,ship.FindPartModulesImplementing<ModuleRCS>().ToArray(),out torque);
            return torque>0?mix.Capability(torque):0;
        }
        internal static RcsAllocator Scan(Vessel Ship,ModuleRCS[] jets,out double wheel){
            wheel=Weakest(WheelTorque(Ship));
            var mixer=new RcsAllocator();
            double mass=Ship.GetTotalMass();
            foreach(var m in jets){
                if(m==null||!m.rcsEnabled||!m.isEnabled||!m.gameObject.activeInHierarchy||!Fueled(m))continue;
                foreach(var tr in m.thrusterTransforms){
                    if(tr==null||!tr.gameObject.activeInHierarchy)continue;
                    var d=Ship.ReferenceTransform.InverseTransformDirection(m.useZaxis?-tr.forward:-tr.up);
                    double f=m.thrusterPower*m.thrustPercentage*.01;
                    var arm=Ship.ReferenceTransform.InverseTransformDirection((Vector3)((Vector3d)tr.position-Ship.CoMD));
                    mixer.Add(Vec(d),new V3(m.enableX?1:0,m.enableZ?1:0,m.enableY?1:0),f/mass,Vec(arm),mass);
                }
            }
            return mixer;
        }
    }
}
