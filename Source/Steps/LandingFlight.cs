using System;
using System.Collections.Generic;
using UnityEngine;

namespace QingLan.Transfers
{
    internal sealed partial class DescentStep
    {
        enum Stage { Terminal, Preview, Deorbit, Coast, Brake }
        Stage stage;
        internal LandingRoute Route;
        BurnControl injection;
        double start,braking,initialMass;
        int cursor;
        Vector3d frame;
        State preview;
        internal bool Preview {get{return stage==Stage.Preview;}}
        internal bool Orbital {get{return stage!=Stage.Terminal;}}
        internal double Countdown {get{return (stage==Stage.Coast?braking:start)-Now;}}
        void IdleOrbit()
        {
            Guard();
            Check(FlightLimits.Supported(ship)&&!FlightDriver.Pause&&ship.patchedConicSolver!=null&&
                ship.patchedConicSolver.maneuverNodes.Count==0,"需要无大气卫星低轨，清空机动节点");
            Check(ship.ctrlState.mainThrottle<.001&&FlightInputHandler.state.mainThrottle<.001,
                "请归零油门");
            Check(ship.orbit.ApA-ship.orbit.PeA<300&&ship.orbit.PeA>9000,
                "需要近远点高差小于 300 m 的低圆轨道");
        }
        void PreviewOrbit()
        {
            IdleOrbit();
            initialMass=ship.GetTotalMass();
            var b=new AirlessWorld(body.Radius,body.gravParameter,body.rotationPeriod,
                ship.orbit.semiMajorAxis-body.Radius,0,null);
            double epoch=Now;
            Route=LandingRoute.Search(b,ship.latitude,ship.longitude,Vector3d.Dot(ship.obt_velocity,ship.north),
                force/initialMass,isp,touchOffset,Margin,(lat,lon)=>body.TerrainAltitude(lat,lon,true),Vector3d.Dot(ship.obt_velocity,ship.east));
            start=epoch+Route.Delay;braking=start+Route.Path.Coast;
            frame=Planetarium.right;preview=Search.At(ship.orbit,start);
            Latitude=Route.Lat;Longitude=Route.Lon;Slope=Route.Slope;siteHeight=Route.Elevation;
            stage=Stage.Preview;Status="离轨预览";
        }
        internal void Begin()
        {
            Check(Preview,"当前不是离轨预览");
            IdleOrbit();
            Check(start>Now+55&&Math.Abs(ship.GetTotalMass()-initialMass)<.001,"预览已过期或质量改变，请重新计算");
            State x=Search.At(ship.orbit,start);
            double r=x.R.Len,rp=Route.World.Radius+Route.Path.Peri;
            double speed=Math.Sqrt(2*body.gravParameter*rp/(r*(rp+r)));
            V3 delta=x.R.Cross(x.V).Unit.Cross(x.R.Unit)*speed-x.V;
            Check(Math.Abs(EstimateFoot()-touchOffset)<.2,"着陆构型改变");
            State planned=new Frame(frame).Move(preview);
            Check((planned.R-x.R).Len<100&&(planned.V-x.V).Len<.25&&
                Math.Abs(delta.Len-Route.Path.First)<2,"预览后轨道发生变化");
            injection=new BurnControl(ship,start,delta);
            Check(injection.Program.Start>Now+40&&injection.Limit>.99,"离轨准备时间或调姿余量不足");
            try{
                Lease.Engines();engaged=true;
                stage=Stage.Deorbit;last=Now;Active=true;Status="对准离轨点";
            }catch{EndDescent("无法接管姿态");throw;}
        }
        bool OrbitalStep(FlightCtrlState input)
        {
            Check(ship.patchedConicSolver!=null&&ship.patchedConicSolver.maneuverNodes.Count==0,"出现机动节点");
            double t=Now;
            Height=ship.radarAltitude-touchOffset;
            if(stage==Stage.Deorbit){
                Check(injection.Firing||t<injection.Program.Start+.4,"已错过离轨点火");
                injection.Step(input,t);Throttle=input.mainThrottle;
                Status=injection.Firing?"离轨制动":"对准离轨点";
                if(injection.Finished){
                    Check(Math.Abs(ship.orbit.PeA+body.Radius-Route.World.Radius-Route.Path.Peri)<250,
                        "离轨近点超差，请立即检查地形");
                    stage=Stage.Coast;Status="滑行至主制动";
                }
                return true;
            }
            if(stage==Stage.Coast&&t<braking-50){Throttle=0;return true;}
            double r=ship.altitude+body.Radius,g=body.gravParameter/(r*r),a=force/ship.GetTotalMass();
            double h=r-Route.World.Radius;
            Vector3d up=ship.upAxis,velocity=ship.srf_velocity;
            double u=Vector3d.Dot(velocity,up);
            Vector3d lateral=velocity-up*u;
            double side=lateral.magnitude;
            Vector3d site=body.GetWorldSurfacePosition(Latitude,Longitude,siteHeight)-body.position;
            double remaining=Math.Atan2(Vector3d.Dot(site,lateral.normalized),Vector3d.Dot(site,up))*Route.World.Radius;
            double along=Route.Path.Range-remaining;
            if(stage==Stage.Brake&&side<3&&Vector3d.Dot(ship.ReferenceTransform.up,up)>.965){
                var sample=Read();
                if(LandingMath.CanStart(sample)){
                    stage=Stage.Terminal;Status="交接末段着陆";return false;
                }
                // If the planned site has fallen outside the terminal envelope,
                // select a new flat point directly below instead of flying sideways.
                if(LandingMath.Guide(sample).Range>.30*sample.Height&&sample.Height>100){
                    Pick(0,0);
                    if(LandingMath.CanStart(Read())){stage=Stage.Terminal;Status="就近备降";return false;}
                }
                Check(h>90&&t<braking+Route.Path.Time-Route.Path.Coast+60,"末段条件异常，请接管");
            }
            double v=(ship.obt_velocity-up*Vector3d.Dot(ship.obt_velocity,up)).magnitude;
            double offset=stage==Stage.Coast?0:along-Route.Path.Reference(side,ref cursor);
            V3 demand=ApproachMath.Braking(Math.Max(1,Math.Min(h,Height+300)),g,r,v,side,u,a,offset);
            Vector3d target=up*demand.Y-(side>.01?lateral/side:ship.east)*(-demand.X);
            if(target.magnitude<.0001)target=side>3?-lateral:up;
            var aim=Search.Read(target.normalized.xzy);
            injection.Point(input,aim,aim,t);
            command=new Descent{Down=-u,Horizontal=side,Range=Math.Abs(remaining)};
            if(t<braking)return true;
            if(stage==Stage.Coast){
                Check(t-braking<.5&&injection.Angle<.08,"错过主制动或未对准，请立即接管");
                stage=Stage.Brake;
            }
            Check(Height>0&&t<braking+Route.Path.Time-Route.Path.Coast+90,"主制动超时或高度异常");
            double tilt=Math.Acos(Math.Max(-1,Math.Min(1,Vector3d.Dot(ship.ReferenceTransform.up,up))));
            Check(tilt<2.1&&injection.Angle<1.3,"主制动姿态异常");
            Throttle=ApproachMath.MainThrottle(demand,a,tilt);
            input.mainThrottle=(float)Throttle;Status="主制动 · 消除水平速度";
            return true;
        }
    }
}
