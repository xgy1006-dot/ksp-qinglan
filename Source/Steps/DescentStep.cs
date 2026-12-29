using System;
using System.Linq;
using UnityEngine;

namespace QingLan.Transfers
{
    // Ground coordinates remain fixed in the rotating frame.
    internal sealed class LandRequest {internal bool Orbital,Auto;internal double North,East;}
    internal sealed partial class DescentStep : FlightStep
    {
        Vessel ship;
        CelestialBody body;
        uint control;
        int partCount;
        bool[] initialEngines;
        ModuleEngines[] engines;
        double force,isp;
        bool engaged;
        double last,touchOffset,siteHeight;
        internal double Latitude,Longitude,Slope,Cost,Margin,Height,Throttle;
        Descent command;
        static void Check(bool ok,string reason){BurnControl.Require(ok,reason);}
        static double Now{get{return Planetarium.GetUniversalTime();}}
        static V3 V(Vector3d x){return new V3(x.x,x.y,x.z);}
        void Guard()
        {
            Check(ship!=null&&ship==FlightGlobals.ActiveVessel&&ship.mainBody==body&&ship.loaded&&
                !ship.packed&&!ship.HoldPhysics&&ship.IsControllable&&ship.ReferenceTransform!=null&&
                ship.referenceTransformId==control&&ship.parts.Count==partCount,"载具或控制点改变");
            Check(TimeWarp.CurrentRateIndex==0&&!ship.ActionGroups[KSPActionGroup.RCS]&&
                (!engaged||!ship.ActionGroups[KSPActionGroup.SAS]),"保持正常倍速，关闭 RCS，勿切换 SAS");

            double thrust=0;int count=0;
            for(int i=0;i<engines.Length;i++){
                var e=engines[i];
                Check(e!=null&&e.EngineIgnited==initialEngines[i],"发动机组合改变");
                if(!e.EngineIgnited)continue;
                count++;
                Check(e.isOperational&&!e.flameout&&e.isEnabled,"发动机失效");
                thrust+=e.maxThrust*e.thrustPercentage*.01;
            }
            Check(count==motorCount&&Math.Abs(thrust-force)<.001,"发动机状态或限推改变");
        }
        int motorCount;
        double EstimateFoot()
        {
            Vector3 axis=ship.ReferenceTransform.up,com=ship.CoMD;
            double length=0;
            foreach(Part p in ship.parts){
                var c=p.collider;
                if(c==null||!c.enabled||c.isTrigger)continue;
                Bounds box=c.bounds;
                RaycastHit hit;
                float r=box.extents.magnitude+1;
                if(c.Raycast(new Ray(box.center-axis*r,axis),out hit,2*r))
                    length=Math.Max(length,Vector3.Dot(com-hit.point,axis));
            }
            Check(length>.05&&length<30,"无法估算触地高度");
            return length;
        }
        // Use a local tangent grid and project back to the sphere. Handles longitude wrap.
        double Probe(Vector3d x,out double lat,out double lon)
        {
            lat=body.GetLatitude(x);lon=body.GetLongitude(x);
            return body.TerrainAltitude(lat,lon,true);
        }
        void Pick(double north,double east)
        {
            Vector3d N=ship.north,E=ship.east;
            Vector3d origin=body.GetWorldSurfacePosition(ship.latitude,ship.longitude,0)+N*north+E*east;
            double best=double.PositiveInfinity;
            double[] rim=new double[8];
            int[] ns={1,-1,0,0,1,1,-1,-1},es={0,0,1,-1,1,-1,1,-1};
            for(int i=-2;i<=2;i++)for(int j=-2;j<=2;j++){
                Vector3d p=origin+N*(10*i)+E*(10*j);
                double lat,lon,u,v,slope;
                double height=Probe(p,out lat,out lon);
                for(int k=0;k<8;k++)rim[k]=Probe(p+N*(6*ns[k])+E*(6*es[k]),out u,out v);
                double score=LandingMath.SurfaceScore(height,rim,6,out slope)+.75*Math.Sqrt(i*i+j*j);
                if(score<best){
                    Latitude=lat;Longitude=lon;Slope=slope;siteHeight=height;best=score;
                }
            }
            Check(TransferMath.Valid(best),"附近未找到平坦落点，请手动接管");
        }
        LandingSample Read()
        {
            double r=body.Radius+ship.altitude;
            Height=ship.radarAltitude-touchOffset;
            return new LandingSample{Height=Math.Max(-.99,Height),TargetHeight=ship.altitude-siteHeight-touchOffset,
                Gravity=body.gravParameter/(r*r),Available=force/ship.GetTotalMass(),
                ToSite=V(body.GetWorldSurfacePosition(Latitude,Longitude,siteHeight)-ship.CoMD),
                Up=V(ship.upAxis),Velocity=V(ship.srf_velocity)};
        }
        internal override double Expense {get{return Cost;}}
        internal override void Describe(FlightSnapshot f){
            f.Phase=stage.ToString();f.Budget=Margin;f.Throttle=Throttle;
            f.Add("纬度 {0:F4}°    经度 {1:F4}°    坡度 {2:F1}°",Latitude,Longitude,Slope);
            if(Route!=null){
                var p=Route.Path;
                f.Add("离轨 {0:F1}    主制动 {1:F1}    末段 {2:F1} m/s",p.First,p.Brake,p.Terminal);
                f.Add("共需 {0:F1} m/s   交接 {1:F0} m   净空 {2:F0} m",p.Total,p.Hand,Route.Clearance);
                f.Countdown=Countdown;
                f.Add("离轨近点 {0:F1} km    倒计时 {1:F1} s",(p.Peri+Route.World.Radius-ship.mainBody.Radius)/1000,Countdown);
            }
            if(Preview){f.Add("确认着陆支架展开，地形采样可能遗漏障碍");if(Countdown>55)f.Confirm="确认离轨并自主着陆";return;}
            f.Add("离地 {0:F1} m    水平偏差 {1:F2} m",Height,command.Range);
            f.Add("下降 {0:F2}    横移 {1:F2}    目标 {2:F2} m/s",command.Down,command.Horizontal,command.GoalSpeed);
            f.Add("制动距离 {0:F1} m",command.BrakeHeight);
            Telemetry.Motor(f,injection);
        }
        internal override void Command(string action,double value){if(action=="confirm"&&Preview)Begin();}
        internal override void Enter(object data)
        {
            var request=(LandRequest)data;var v=Lease.Ship;
            double north=request.North,east=request.East;
            ship=v;body=v.mainBody;control=v.referenceTransformId;partCount=v.parts.Count;

            Check(FlightLimits.Airless(v)&&v.ReferenceTransform!=null&&!FlightDriver.Pause,"需要无大气天体上空的可控载具");
            int matches;
            var port=VesselAnalysis.Coupling(v,out matches);
            Check(port==null&&matches==0,"仍连接独立舱段或接口关系不明，请先核对分离");
            if(VesselAnalysis.Lander(v)){
                Check(v.FindPartModulesImplementing<ModuleDockingNode>().All(p=>p.otherNode==null&&p.dockedPartUId==0)&&
                    FlightGlobals.Vessels.All(o=>o==v||!o.loaded||(o.CoMD-v.CoMD).magnitude>12),
                    "请先远离母船并确认接口已解锁");
            }
            var vehicle=new VesselAnalysis(v);
            vehicle.RequireVertical(false);
            engines=vehicle.All;
            initialEngines=engines.Select(e=>e.EngineIgnited).ToArray();
            force=vehicle.Drive.Thrust;isp=vehicle.Drive.Isp;
            motorCount=vehicle.Active.Length;
            Guard();
            touchOffset=EstimateFoot();
            Margin=vehicle.Drive.Budget;
            Check(TransferMath.Valid(Margin)&&Margin>0,"无法读取可用燃料");
            if(request.Orbital){PreviewOrbit();if(request.Auto)Begin();return;}
            Check(Vector3.Dot(v.ReferenceTransform.up,v.upAxis)>.965&&v.angularVelocity.magnitude<.12,
                "先将船头朝向天顶并稳定姿态");
            Pick(north,east);
            var s=Read();
            Check(LandingMath.CanStart(s),"需要离地 75–5500 m，先减速并接近落点，推重比至少 1.9");
            command=LandingMath.Guide(s);
            double budget=1.7*Math.Sqrt(2*s.Gravity*s.Height)+command.Horizontal+65*s.Gravity+20;
            Check(TransferMath.Valid(Margin)&&Margin>budget,"着陆燃料预留不足，或无法读取可用燃料");
            last=Now;Active=true;Status="开始下降";
            try{Lease.Group(v,KSPActionGroup.SAS,false);engaged=true;}
            catch{EndDescent("切换控制失败");throw;}
        }
        void EndDescent(string message)
        {
            Active=false;Status=message;Throttle=0;
            Debug.Log("[QLL] "+message+" dV="+Cost+" range="+command.Range+" sink="+command.Down);
        }
        internal override void Tick()
        {
            if(Preview){if(Countdown<=55)Fail("预览已过期，请重算");return;}
            try{
                if(ship!=null&&ship.LandedOrSplashed){
                    Success=stage==Stage.Terminal&&command.Down<1.5&&command.Horizontal<.5;
                    EndDescent(Success?"已触地，检查着陆支架":"意外触地，检查载具");return;
                }
                Guard();
                Check(Now-last<.6&&Now>=last-.1,"控制更新中断");
            }catch(Exception ex){EndDescent(ex.Message);}
        }
        internal override void Fly(FlightCtrlState input)
        {
            if(!Active||FlightDriver.Pause)return;
            if(Preview)return;
            input.mainThrottle=0;
            try{
            if(ship.LandedOrSplashed)return;Guard();
                double dt=Math.Max(0,Now-last);last=Now;
                foreach(var e in engines)if(e.EngineIgnited)Cost+=dt*e.finalThrust/ship.GetTotalMass();
                if(stage!=Stage.Terminal&&OrbitalStep(input))return;
                var s=Read();command=LandingMath.Guide(s);
                var tr=ship.ReferenceTransform;
                Vector3 up=ship.upAxis;
                Check(Vector3.Dot(tr.up,up)>.26,"姿态超限，立即接管");
                var d=command.Demand;
                Vector3 aim=d.Len>.0001?new Vector3((float)d.X,(float)d.Y,(float)d.Z).normalized:up;
                Vector3 error=tr.InverseTransformDirection(Vector3.Cross(tr.up,aim)),w=ship.angularVelocity;
                input.pitch=Mathf.Clamp(-error.x*6+w.x*4,-1,1);
                input.yaw=Mathf.Clamp(-error.z*6+w.z*4,-1,1);
                input.roll=Mathf.Clamp(w.y*3,-1,1);
                Throttle=LandingMath.Throttle(command,s.Available,Vector3.Dot(tr.up,aim));
                input.mainThrottle=(float)Throttle;
                Status=command.Late?"紧急制动":command.Terminal?"低速接地":command.Range>10?"横移至落点":"垂直减速";
            }catch(Exception ex){EndDescent(ex.Message);}
        }
    }
}
