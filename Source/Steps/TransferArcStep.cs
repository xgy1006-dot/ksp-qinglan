using System;
using System.Collections.Generic;
using System.Linq;
using UnityEngine;
namespace QingLan.Transfers
{
    internal sealed class TourRequest {
        internal Tour Route;internal MoonOrder Order;internal bool Warp=true,Inbound;
        internal AeroConfig Aero;
    }
    internal sealed partial class TransferArcStep : FlightStep
    {
        internal Vessel Ship;
        internal Tour Route;
        internal AeroConfig Aero;
        MoonOrder Order;
        bool jointWarp;
        internal double Used,AscentDV,Wake,GoalPe,GoalAp;
        internal int Leg;
        internal BurnControl Burn;
        internal enum Phase { Departure,Leaving,Transfer,Approach,Encounter,Flyby,Capture,Finish,Kick,MoonTransfer,MoonApproach,MoonEncounter,MoonExit,PlanetAim }

        internal Phase Mode;
        CelestialBody centre,home;
        CelestialBody[] bodies;
        bool sas;
        double mu;
        double lastSample,settle,armed,deadline;
        int count,course;
        uint control;
        string burnName;
        ModuleEngines[] engines;
        static double Now{get{return Planetarium.GetUniversalTime();}}
        static void Check(bool ok,string why){BurnControl.Require(ok,why);}
        void Log(string line){
            Debug.Log("[QLJ] "+Now.ToString("F3")+" "+line+" body="+Ship.mainBody.bodyName+
              " mass="+Ship.GetTotalMass().ToString("F6")+" dv="+Used.ToString("F5"));
        }
        internal override double Expense {get{return Used;}}
        internal override void Describe(FlightSnapshot f){
            f.Phase=Mode.ToString();f.Countdown=Math.Max(0,Wake-Now);
            f.Add(Route.Route);
            f.Add("上升 {0:F1}    方案 {1:F1} m/s",AscentDV,Order==null?Route.Total:Order.Choice.Total);
            f.Add("下一次操作 {0:F1} s    航段 {1}",f.Countdown,Leg+1);
            if(Success)f.Add("近点误差 {0:F1} m    远点误差 {1:F1} m",GoalPe,GoalAp);
            Telemetry.Motor(f,Burn);
        }
        internal override void Enter(object data){
            var v=Lease.Ship;
            if(data is NavRecord){Resume(v,(NavRecord)data);return;}
            var request=(TourRequest)data;
            Order=request.Order;jointWarp=request.Warp;Aero=request.Aero;
            Ship=v;Route=request.Route;AscentDV=JobPlan.Ascent;
            bodies=Array.ConvertAll(Route.Stops,s=>FlightGlobals.Bodies.First(b=>b.bodyName==s.Body.Name));
            home=bodies[0];centre=home.orbit.referenceBody;mu=centre.gravParameter;
            Check(v.loaded&&v.IsControllable&&!v.packed&&TimeWarp.CurrentRateIndex==0&&v==FlightGlobals.ActiveVessel,"需可控载具与正常速度");
            Check(v.patchedConicSolver!=null&&v.patchedConicSolver.maneuverNodes.Count==0&&!v.ActionGroups[KSPActionGroup.RCS],"请清空节点并关闭 RCS");
            ValidateEnd();
            sas=v.ActionGroups[KSPActionGroup.SAS];control=v.referenceTransformId;
            if(request.Inbound){
                count=v.parts.Count;EngageEngines();Leg=Route.Legs.Length-1;
                Wait(Phase.Encounter,Now,"改为动力捕获");return;
            }
            Check(v.mainBody==home&&Route.Depart>Now+100,"出发窗口已过或提前量不足");
            Prepare();
        }
        void ValidateEnd()
        {
            if(Route.CaptureAp==0)return;
            Check(Planet.bodyName=="Jool"&&Route.CaptureAp>1.1*Final.Radius&&
                Route.CaptureAp<=FlightLimits.InnerEdge(Planet)-490000,"椭圆远点过于接近卫星引力范围");
        }
        void Prepare()
        {
            count=Ship.parts.Count;control=Ship.referenceTransformId;
            Orbit o=Ship.orbit;double r=Route.Stops[0].Radius-home.Radius;
            Check(o.PeA>home.atmosphereDepth&&Math.Abs(o.PeA-r)<5000&&Math.Abs(o.ApA-r)<5000&&
                o.inclination<1.5&&Ship.altitude>home.atmosphereDepth,"需要与所选高度相近的顺行赤道圆轨道");
            EngageEngines();
            departure=Survey();
            double start=Route.Depart+departure.Burns[0].Start;
            Wait(Phase.Departure,Math.Max(Now,start-180),"停泊 · 离轨 1/"+departure.Count);
        }
        void EngageEngines()
        {
            engines=Ship.FindPartModulesImplementing<ModuleEngines>().Where(e=>e.EngineIgnited&&e.isEnabled&&!e.flameout).ToArray();
            Check(engines.Length>0&&Ship.ctrlState.mainThrottle<.001,"请启用上面级发动机并归零油门");
            Lease.Engines();
        }
        void Wait(Phase next,double when,string name)
        {
            Mode=next;Wake=when;Status=name;Burn=null;settle=Now+.5;
            Checkpoint();
            Log(name+" wake="+when.ToString("F2"));
        }
        // The KSP planetarium frame drifts during time warp. Reconstruct the rotation from
        // the same body's orbital state at the original epoch, never from a moving target.
        V3 Move(V3 x){return Rotate(x,false);}
        V3 Rotate(V3 x,bool inverse)
        {
            var w=Route.Stops[0].Body;
            V3 a=w.At(w.Epoch).R,b=Search.At(home.orbit,w.Epoch).R;
            double angle=Math.Atan2(b.Y,b.X)-Math.Atan2(a.Y,a.X);
            if(inverse)angle=-angle;
            double c=Math.Cos(angle),s=Math.Sin(angle);
            return new V3(x.X*c-x.Y*s,x.X*s+x.Y*c,x.Z);
        }
        void Arm(double t,V3 impulse,string label,bool circle=false,FiniteBurn program=null)
        {
            Burn=new BurnControl(Ship,t,impulse,circle,program,1,Mode==Phase.Capture?Route.CaptureAp:0);
            Check(Burn.Program.Start>Now+12,"调姿时间不足");
            NavigationLog.Set(Ship,null);
            beforeKick=Used;armed=t;burnName=label;Status=label+" · 对准";Wake=Burn.Program.Start-28;
            Log("ARM "+label+" ut="+t.ToString("F3")+" dvCmd="+impulse.Len.ToString("F6")+" duration="+Burn.Program.Duration.ToString("F3"));
        }
        void TargetLeg()
        {
            var b=Route.Stops[Leg+1];
            Check(Ship.mainBody==centre&&b.Entry>Now+140,"不在预期转移轨道");
            double t=Now+(course==0?170:38);
            State a=Search.At(Ship.orbit,t),target=Search.At(bodies[Leg+1].orbit,b.Entry);
            V3 aim=target.R+Move(b.In.R);
            var arcs=new List<Arc>();
            TransferMath.Solve(mu,a.R,aim,a.R.Cross(a.V),b.Entry-t,0,arcs);
            double best=double.PositiveInfinity;V3 dv=new V3();
            foreach(Arc arc in arcs){
                if(arc.MinR<Search.SafeRadius(centre)||arc.Start.Dot(a.V)<0)continue;
                double cost=(arc.Start-a.V).Len;
                if(cost<best){best=cost;dv=arc.Start-a.V;}
            }
            double miss=(Search.At(Ship.orbit,b.Entry).R-aim).Len;
            Log("leg="+Leg+" correction="+course+" predicted miss="+miss+" dvReq="+best);
            Check(best<(course==0?Route.Corrections[Leg]+350:40),"航路偏离过大");
            if(best<.00012||miss<2){NextCourse();return;}
            Arm(t,dv,(course==0?"出界修正":"中途修正")+" → "+b.Body.Name);
        }
        void NextCourse()
        {
            var b=Route.Stops[Leg+1];
            course++;
            if(course<=2){
                double remaining=b.Entry-Now;
                double gap=course==1?remaining*.48:Math.Min(remaining*.18,130000);
                if(gap>900){Wait(Phase.Transfer,b.Entry-gap,"巡航 → "+b.Body.Name);return;}
            }
            Wait(Phase.Approach,b.Entry-250,"接近 "+b.Body.Name);
        }
        // Correct the actual osculating periapsis after SOI handoff, preserving energy.
        void Inbound()
        {
            Passage b=Route.Stops[Leg+1];CelestialBody body=bodies[Leg+1];
            Check(Ship.mainBody==body&&Ship.orbit.eccentricity>1,"未按计划进入 "+b.Body.Name);
            double t=Now+45,pe=Ship.orbit.PeA+body.Radius;
            Log("ENTRY "+b.Body.Name+" pe="+Ship.orbit.PeA+" err="+(pe-b.Radius)+" timeToPe="+Ship.orbit.timeToPe);
            Check(Ship.orbit.timeToPe>160&&Math.Abs(pe-b.Radius)<Math.Max(500000,b.Radius*.3),"飞掠近点偏差过大");
            State a=Search.At(Ship.orbit,t);
            V3 dv=Retarget.Flyby(a,body.gravParameter,b.Radius,Move(b.In.R.Cross(b.In.V).Unit));
            Check(dv.Len<30&&a.R.Dot(a.V)<0,"入界修正不可行");
            if(dv.Len<.00008)AfterEntry();
            else Arm(t,dv,"近点瞄准 · "+b.Body.Name);
        }
        void AfterEntry()
        {
            var b=Route.Stops[Leg+1];
            double pe=Ship.orbit.PeA+Ship.mainBody.Radius;
            Log("aimed pe="+Ship.orbit.PeA+" err="+(pe-b.Radius));
            Check(pe>Search.SafeRadius(Ship.mainBody)-100&&Math.Abs(pe-b.Radius)<500,"实际飞掠高度超差");
            double t=Now+Ship.orbit.timeToPe;
            if(Leg+1<Route.Legs.Length){
                Wait(Phase.Flyby,t+2,"无动力飞掠 · "+b.Body.Name);
            }else if(Order!=null){
            NavigationLog.Set(Ship,null);Finish("入界瞄准完成");
            }else{
                Power engine=Available();
                Wait(Phase.Capture,t-engine.Lead(Route.Last)*1.4-80,"准备捕获 "+b.Body.Name);
            }
        }
        void Leave()
        {
            Orbit o=Ship.orbit;
            Check(o.eccentricity>1&&o.referenceBody==bodies[Leg],"未形成离轨双曲线");
            double lo=Now,hi=lo+1800,r=o.referenceBody.sphereOfInfluence;
            for(int i=0;i<18&&Search.At(o,hi).R.Len<r;i++)hi+=hi-lo;
            Check(Search.At(o,hi).R.Len>=r,"未找到引力边界");
            for(int i=0;i<45;i++){
                double m=(lo+hi)/2;if(Search.At(o,m).R.Len<r)lo=m;else hi=m;
            }
            var boundary=Search.At(o,hi);var expected=Route.Stops[Leg];
            Log("SOI UT="+hi+" dt="+(hi-expected.Exit)+" dR="+(boundary.R-Move(expected.Out.R)).Len+" dV="+(boundary.V-Move(expected.Out.V)).Len);
            deadline=hi+600;
            Wait(Phase.Leaving,hi+10,"飞离 "+Ship.mainBody.bodyName);
        }
        void Capture()
        {
            double t=Now+Ship.orbit.timeToPe;
            State a=Search.At(Ship.orbit,t);
            ValidateEnd();
            bool ellipse=Route.CaptureAp>0;
            double vc=ellipse?EllipseBurn.Speed(Planet.gravParameter,a.R.Len,Route.CaptureAp):
                TransferMath.Circular(Ship.mainBody.gravParameter,a.R.Len);
            Check(!ellipse||a.V.Len>vc+.01,"当前轨道低于目标椭圆，停止制动");
            V3 dv=a.R.Cross(a.V).Unit.Cross(a.R.Unit)*vc-a.V;
            Check(Math.Abs(dv.Len-Route.Last)<250,"捕获速度偏差过大");
            Arm(t,dv,ellipse?"高椭圆捕获":"目标制动",!ellipse);
        }
        void Complete()
        {
            Log("OFF "+burnName+" actual="+(Burn.End-Burn.Start)+" segmentDV="+(Used-beforeKick)+" residual="+Burn.Residual+" pe="+Ship.orbit.PeA+" ap="+Ship.orbit.ApA);
            Burn=null;
            if(Mode==Phase.Departure||Mode==Phase.Kick)AfterKick();
            else if(Mode==Phase.MoonTransfer)NextMoonCourse();
            else if(Mode==Phase.MoonEncounter)MoonCoast();
            else if(Mode==Phase.PlanetAim)AfterEntry();
            else if(Mode==Phase.Transfer)NextCourse();
            else if(Mode==Phase.Encounter)AfterEntry();
            else if(Mode==Phase.Capture)Wait(Phase.Finish,Now+2,"复核捕获轨道");
        }
        bool Coast(double t)
        {
            double left=Wake-t;
            if(Order!=null&&!jointWarp){
                Check(TimeWarp.CurrentRateIndex==0,"手动加速中止任务");return left>0||Ship.packed;
            }
            return Lease.Coast(left);
        }
        internal override void Tick()
        {
            if(!Active||FlightDriver.Pause)return;
            try{
                double t=Now;
                Check(Ship==FlightGlobals.ActiveVessel&&Ship!=null&&Ship.referenceTransformId==control,"载具或控制点改变");
                Check(!Ship.ActionGroups[KSPActionGroup.SAS]&&!Ship.ActionGroups[KSPActionGroup.RCS],"SAS 或 RCS 已接通");
                Check(Ship.patchedConicSolver!=null&&Ship.patchedConicSolver.maneuverNodes.Count==0,"出现机动节点");
                {
                    Check(Ship.parts.Count==count&&Ship.altitude>Ship.mainBody.atmosphereDepth,"结构变动或进入大气");
                    CelestialBody body=Ship.mainBody;
                    bool solar=body==centre;
                    Check(Mode==Phase.Departure||Mode==Phase.Kick?body==home:
                        Mode==Phase.MoonTransfer||Mode==Phase.PlanetAim?body==Planet:
                        Mode==Phase.MoonEncounter?body==MoonBody:
                        Mode==Phase.MoonApproach||Mode==Phase.MoonExit?body==Planet||body==MoonBody:Mode==Phase.Leaving?solar||body==bodies[Leg]:
                        Mode==Phase.Transfer?solar:Mode==Phase.Approach?solar||body==bodies[Leg+1]:
                        body==bodies[Leg+1],"意外进入 "+body.bodyName+" 引力范围");
                }
                if(Burn!=null&&Burn.Firing){
                    Check(!Ship.packed&&TimeWarp.CurrentRateIndex==0,"点火中禁止加速");
                    if(Burn.Finished)Complete();
                    return;
                }
                if(t<settle||Coast(t))return;
                Check(Ship.IsControllable,"失去控制权限");
                if(Burn!=null){Check(t<armed+1,"点火超时");return;}
                switch(Mode){
                    case Phase.Departure:StartKick(true);break;
                    case Phase.Kick:StartKick(false);break;
                    case Phase.MoonTransfer:MoonLeg();break;
                    case Phase.MoonApproach:
                        if(Ship.mainBody==Planet){
                            double dt=Route.Moons[satellite].Entry-t;
                            Check(dt>-90,"错过卫星遭遇");Wake=t+Math.Max(3,dt+2);return;
                        }
                        Wait(Phase.MoonEncounter,t+2,"核对卫星入界");break;
                    case Phase.MoonEncounter:OnMoon();break;
                    case Phase.MoonExit:
                        if(Ship.mainBody!=Planet){Check(t<deadline,"卫星出界超时");Wake=t+5;return;}
                        satellite++;course=0;
                        if(satellite<Route.Moons.Length)Wait(Phase.MoonTransfer,t+3,"复算下一颗卫星");
                        else Wait(Phase.PlanetAim,t+3,"瞄准最终轨道");
                        break;
                    case Phase.PlanetAim:PlanetApproach();break;
                    case Phase.Leaving:
                        if(Ship.mainBody!=centre){Check(t<deadline,"未能飞离引力范围");Wake=t+15;return;}
                        course=0;Wait(Phase.Transfer,t+3,"计算出界修正");break;
                    case Phase.Transfer:TargetLeg();break;
                    case Phase.Approach:
                        if(Ship.mainBody==centre){
                            double eta=Route.Stops[Leg+1].Entry-t;
                            Check(eta>-600,"错过遭遇");
                            Wake=t+Math.Max(12,eta+5);return;
                        }
                        if(Leg+1==Route.Legs.Length&&Route.Moons.Length>0){
                            course=0;satellite=0;Wait(Phase.MoonTransfer,t+3,"复算卫星航路");
                        }else Wait(Phase.Encounter,t+3,"复核飞掠轨道");
                        break;
                    case Phase.Encounter:
                        if(Aero!=null&&Leg+1==Route.Legs.Length&&Route.Moons.Length==0&&Route.CaptureAp==0){
                            NavigationLog.Set(Ship,null);
                            var request=new AeroRequest{Radius=Final.Radius,Config=Aero,Warp=Order==null||jointWarp,Keep=Order!=null};
                            if(Order==null)request.Fallback=new StepSpec("星际转移",new TourRequest{Route=Route,Inbound=true});
                            Finish("大气捕获交接",new StepSpec("大气捕获",request));return;
                        }
                        Inbound();break;
                    case Phase.Flyby:
                        Log("FLYBY "+Ship.mainBody.bodyName+" pe="+Ship.orbit.PeA);
                        Leg++;Leave();break;
                    case Phase.Capture:Capture();break;
                    case Phase.Finish:
                        double alt=Route.Stops[Leg+1].Radius-Ship.mainBody.Radius;
                        ValidateEnd();
                        double expected=Route.CaptureAp>0?Route.CaptureAp-Planet.Radius:alt;
                        GoalPe=Ship.orbit.PeA-alt;GoalAp=Ship.orbit.ApA-expected;
                        Check(Ship.orbit.eccentricity<1&&Ship.orbit.PeA>Ship.mainBody.atmosphereDepth,"未完成安全捕获");
                        Check(Math.Abs(GoalPe)<1000&&Math.Abs(GoalAp)<1000,"已捕获，但近远点偏差超出 1 km");
                        Status=Ship.mainBody.bodyName+(Route.CaptureAp>0?" 椭圆捕获完成":" 已捕获");Success=true;
                        Log("DONE pe="+Ship.orbit.PeA+" ap="+Ship.orbit.ApA+" e="+Ship.orbit.eccentricity);
                        Finish(Status);break;
                }
            }catch(Exception e){Fail(e.Message);}
        }
        internal override void Fly(FlightCtrlState input)
        {
            if(!Active)return;
            input.mainThrottle=0;
            if(Ship.packed||TimeWarp.CurrentRateIndex>0||FlightDriver.Pause)return;
            try{
                double t=Now;
                if(t!=lastSample){
                    foreach(var e in engines)Used+=e.finalThrust*TimeWarp.fixedDeltaTime/Ship.GetTotalMass();
                    lastSample=t;
                }
                if(Burn==null||t<Wake||Burn.Finished)return;
                Check(Ship.IsControllable&&Ship==FlightGlobals.ActiveVessel&&Ship.parts.Count==count,"载具不可控");
                Check(Burn.Firing||t<Burn.Program.Start+.45,"已错过点火时刻");
                Burn.Step(input,t);
                if(Burn.Firing)Status=burnName+" · 燃烧";
            }catch(Exception e){input.mainThrottle=0;Fail(e.Message);}
        }
    }
}
