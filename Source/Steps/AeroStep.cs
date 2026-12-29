using System;
using UnityEngine;
namespace QingLan.Transfers
{
    // Owned by the current transfer pilot. A failed preflight has no side effects.
    // Once targeting starts the previous vacuum burn cannot simply be reused.
    internal sealed class AeroRequest{
        internal double Radius;
        internal AeroConfig Config;
        internal bool Warp,Keep=false;
        internal StepSpec Fallback=null;
    }
    internal sealed class AeroStep : PoweredStep
    {
        enum Mode { Inflate,Repeat,Aim, Coast, Entry, Raise, Close, Verify }
        Mode mode;
        Vessel ship;
        CelestialBody body;
        double goal,mu,edge,top,beta;
        int limit;
        Func<double,double,double,double> area;
        State anchor;
        EntryMath planner;
        int pass=1;
        double pe;
        bool Front {get{return limit>0;}}
        double[] rho;
        V3 spin;
        bool warp;
        BurnControl burn;
        internal BurnControl Motor {get{return burn;}}
        internal double NextEvent {get{return mode==Mode.Coast?interfaceUT:0;}}
        double wake,interfaceUT,deadline,settle;
        bool checkedPe,trimmed,warn,raisingAp;
        double peakHeat,peakQ;
        bool Done {get{return !Active;}}
        internal bool KeepEllipse {get;set;}
        static double Now{get{return Planetarium.GetUniversalTime();}}
        static void Need(bool ok,string why){BurnControl.Require(ok,why);}

        internal override void Describe(FlightSnapshot f){
            f.Phase=mode.ToString();f.Countdown=Math.Max(0,NextEvent-Now);
            f.Add("第 {0} 次入气    峰值动压 {1:F2} kPa   热占比 {2:P1}",pass,peakQ,peakHeat);
            Telemetry.Motor(f,burn);
        }
        internal override void Enter(object data){
            var req=(AeroRequest)data;KeepEllipse=req.Keep;
            BeginPower();
            try{Prepare(Lease.Ship,req.Radius,req.Config,req.Warp);}
            catch(Exception e){
                if(req.Fallback==null)throw;
                Finish("气捕预检未通过，改用动力捕获 · "+e.Message,req.Fallback);
            }
        }
        void Captured(string text){Finish(text);}
        EntryMath Model(State state)
        {
            return new EntryMath(body.Radius,mu,top,body.sphereOfInfluence,spin,rho,beta,state,goal-body.Radius,area);
        }
        void AirAt(V3 direction)
        {
            int n=rho.Length-1;
            var temp=new double[n+1];
            for(int i=0;i<=n;i++){
                double h=top*i/n;
                temp[i]=Front?J5Vehicle.Temperature(body,h,direction):body.GetTemperature(h);
                if(i<n)rho[i]=body.GetDensity(Math.Max(0,body.GetPressure(h)),temp[i]);
            }
            if(Front)area=J5Drag.Profile(temp,top);
        }
        void Prepare(Vessel v,double radius,AeroConfig config,bool auto)
        {
            ship=v;body=v.mainBody;goal=radius;mu=body.gravParameter;top=body.atmosphereDepth;
            limit=config.Passes;
            beta=Front?ship.GetTotalMass()*1000:config.Coefficient(ship.GetTotalMass());warp=auto;
            Need(body.atmosphere&&top>0&&goal>=body.Radius+top+10000&&ship.orbit.timeToPe>420,
                "需要大气层上方至少 10 km 的目标和充分调姿时间");
            edge=OrbitBounds.OuterLimit(body);
            rho=new double[Front?2001:401];
            // Derive rotation in the same xzy coordinates as Orbit.getRelativePositionAtUT.
            V3 a=Search.Read(body.getRFrmVel(body.position+new Vector3d(body.Radius,0,0)).xzy)/body.Radius;
            V3 b2=Search.Read(body.getRFrmVel(body.position+new Vector3d(0,0,body.Radius)).xzy)/body.Radius;
            spin=new V3(b2.Z,-a.Z,a.Y);
            double t=Now+75;
            var x=Search.At(ship.orbit,t);
            anchor=x;
            AirAt(Search.At(ship.orbit,Now+ship.orbit.timeToPe).R);
            var model=Model(x);
            planner=model;
            var plan=model.CircularPlan(edge,Front?.30:.10);
            pe=plan.Nominal.Pe;
            V3 dv=model.Aim(pe);
            Need(dv.Len>.00008&&dv.Len<30,"入界改瞄量越界");
            var conic=new CoastArc(new State(x.R,x.V+dv),mu);
            double flight=-conic.AtRadius(body.Radius+top)-conic.Time;
            Need(flight>300,"入界后时间不足");
            CheckMoons(conic,t,flight);
            Arm(Mode.Aim,t,dv);
            foreach(var pass in new[]{plan.Nominal,plan.Strong,plan.Weak}){
                var costs=EntryMath.TrimCosts(pass.Exit,mu,goal,burn.Engine);
                Need(costs[0]+costs[1]+dv.Len+5<plan.Vacuum+plan.VacuumAim,"有限推力没有足够收益");
            }
            if(Front){
                J5Vehicle.Deploy(ship);
                mode=Mode.Inflate;deadline=t-50;Status="展开并检查前盾";
            }
            Debug.Log("[QLAero] massOrBeta="+beta+" pe="+pe+" expected saving="+plan.Net+" worst="+plan.WorstNet);
        }
        void CheckMoons(CoastArc trajectory,double ut,double duration)
        {
            // Bound relative motion between samples using periapsis speeds.
            foreach(var b in FlightGlobals.Bodies){
                if(b==body||b.orbit==null||b.orbit.referenceBody!=body)continue;
                double maxSpeed=Math.Sqrt(trajectory.Energy+2*mu/trajectory.Peri)+Math.Sqrt(2*mu/(body.Radius+b.orbit.PeA));
                double outer=body.Radius+b.orbit.ApA+b.sphereOfInfluence+100000;
                double inner=body.Radius+b.orbit.PeA-b.sphereOfInfluence-100000;
                double start=Math.Max(0,-trajectory.AtRadius(outer)-trajectory.Time);
                double end=inner<=trajectory.Peri?duration:Math.Min(duration,-trajectory.AtRadius(inner)-trajectory.Time);
                for(double t=start;t<end;){
                    double gap=(trajectory.At(t).R-Search.At(b.orbit,ut+t).R).Len-b.sphereOfInfluence;
                    Need(gap>100000,"改瞄航线过于接近 "+b.bodyName);
                    t+=.8*gap/maxSpeed;
                }
            }
        }
        void Arm(Mode next,double t,V3 dv)
        {
            burn=new BurnControl(ship,t,dv,next==Mode.Close);
            Need(burn.Program.Start>Now+30,"剩余调姿时间不足");
            mode=next;wake=burn.Program.Start-45;settle=Now+1;
            Status=next==Mode.Aim?"大气捕获 · 调整近点":next==Mode.Raise?"出大气 · 远点抬轨":"近点圆化";
            Debug.Log("[QLAero] "+Status+" ut="+t+" dv="+dv.Len);
        }
        bool Waiting(double t)
        {
            return Lease.Coast(wake-t,warp&&t>=settle);
        }
        internal override void Tick()
        {
            double t=Now;
            Need(ship.mainBody==body,"大气捕获中中心天体改变");
            if(mode==Mode.Inflate){
                Need(t<deadline&&TimeWarp.CurrentRateIndex==0,"充气盾未能及时展开，未改瞄");
                if(J5Vehicle.Ready(ship)){mode=Mode.Aim;Status="前盾展开 · 瞄准入气";}
                return;
            }
            if(Front&&!ship.packed)Need(J5Vehicle.Ready(ship),"前盾状态异常，请接管");
            if(mode==Mode.Entry){
                Need(!ship.packed&&TimeWarp.CurrentRateIndex==0&&t<deadline&&ship.IsControllable,"穿越超时、加速或失控");
                double heat=0;
                foreach(Part p in ship.parts)heat=Math.Max(heat,Math.Max(p.skinTemperature/p.skinMaxTemp,p.temperature/p.maxTemp));
                peakHeat=Math.Max(peakHeat,heat);peakQ=Math.Max(peakQ,ship.dynamicPressurekPa);
                Status=string.Format("第 {0} 次穿越  动压 {1:F1} kPa  温度上限占比 {2:P0}",pass,ship.dynamicPressurekPa,heat);
                if(!warn&&(heat>.85||ship.dynamicPressurekPa>70||burn.Angle>(Front?.035:.18))){
                    warn=true;ScreenMessages.PostScreenMessage("青岚 · 热负荷、动压或姿态超出预期，保持防热朝向",8,ScreenMessageStyle.UPPER_CENTER);
                }
                if(ship.altitude<=top||ship.verticalSpeed<=0)return;
                var o=ship.orbit;
                Debug.Log("[QLAero] exit massOrBeta="+beta+" ap="+o.ApA+" pe="+o.PeA+" peakQ="+peakQ+" tempFraction="+peakHeat);
                Need(o.eccentricity<1&&o.ApA>top+5000&&o.ApA+body.Radius<edge,"出大气远点异常，请立即接管");
                double ap=t+o.timeToAp;
                // Stronger drag may leave the first apoapsis BELOW the requested
                // altitude. Raise from there to the target and close at the new apoapsis.
                double diff=o.ApA+body.Radius-goal;
                raisingAp=diff<0;
                var xAp=Search.At(o,ap);
                if(pass<limit&&!warn&&peakHeat<.78&&diff>80000){
                    try{
                        AirAt(xAp.R*(-1));
                        planner=Model(anchor);
                        var next=planner.NextPass(xAp,ship.GetTotalMass()*1000/beta,.30);
                        if(next!=null){
                            var dv=EntryMath.AtApsis(xAp,mu,body.Radius+next.Pe);
                            if(dv.Len>.0001&&dv.Len<30){
                                Arm(Mode.Repeat,ap,dv);
                                pe=next.Pe;pass++;Status="远点调轨 · 准备第 "+pass+" 次穿越";return;
                            }
                        }
                    }catch(Exception ex){Debug.Log("[QLAero] end braking "+ex.Message);}
                }
                if(Math.Abs(diff)<250)Arm(Mode.Close,ap,EntryMath.AtApsis(xAp,mu,xAp.R.Len));
                else Arm(Mode.Raise,ap,EntryMath.AtApsis(xAp,mu,goal));
                if(raisingAp)Status="出气远点偏低 · 顺行抬轨";
                return;
            }
            Need(ship.altitude>top||mode==Mode.Coast,"意外进入大气层");
            if(mode==Mode.Verify){
                if(t<settle)return;
                Need(Math.Max(Math.Abs(ship.orbit.PeA+body.Radius-goal),Math.Abs(ship.orbit.ApA+body.Radius-goal))<1000,
                    "圆化误差超过 1 km");
                Captured("大气捕获圆化完成");return;
            }
            if(mode==Mode.Coast){
                if(Waiting(t))return;
                Need(t<interfaceUT+60&&ship.IsControllable,"错过入气窗口或失控");
                if(!checkedPe){
                    double miss=ship.orbit.PeA-pe;
                    if(pass==1&&Math.Abs(miss)>8&&!trimmed&&interfaceUT-t>250){
                        var adjust=Model(Search.At(ship.orbit,t+60)).Aim(pe);
                        Need(adjust.Len<5,"入气高度偏差过大，请立即接管");
                        if(adjust.Len>.00004){trimmed=true;Arm(Mode.Aim,t+60,adjust);return;}
                    }
                    checkedPe=true;
                    if(Math.Abs(miss)>10)ScreenMessages.PostScreenMessage("近点超出预测范围，请监控穿越",8,ScreenMessageStyle.UPPER_CENTER);
                }
                if(ship.altitude<=top){mode=Mode.Entry;deadline=t+4800;}
                return;
            }
            if(burn.Firing)Need(!ship.packed&&TimeWarp.CurrentRateIndex==0,"点火中禁止加速");
            else if(Waiting(t))return;
            Need(ship.IsControllable&&(burn.Firing||t<burn.Program.Start+.4),"失控或错过点火");
            if(!burn.Finished)return;
            if(mode==Mode.Repeat){
                var arc=new CoastArc(Search.At(ship.orbit,t),mu);
                double dt=(arc.Period-arc.Time-arc.AtRadius(body.Radius+top))%arc.Period;
                Need(arc.Energy<0&&dt>150&&Math.Abs(arc.Peri-body.Radius-pe)<20&&Search.Covers(ship.orbit,t+dt),
                     "再次穿越轨道异常，请立即接管");
                interfaceUT=t+dt;wake=interfaceUT-150;settle=t+1;checkedPe=true;
                mode=Mode.Coast;Status="等待第 "+pass+" 次穿越";
            }else if(mode==Mode.Aim){
                var arc=new CoastArc(Search.At(ship.orbit,t),mu);
                interfaceUT=t-arc.AtRadius(body.Radius+top)-arc.Time;
                Need(arc.Energy>0&&interfaceUT>t+65&&Search.Covers(ship.orbit,interfaceUT),"无法确认入气时间或存在提前遭遇");
                wake=interfaceUT-(trimmed?120:360);settle=t+1;
                mode=Mode.Coast;Status=Front?"前盾迎风 · 近点 "+(ship.orbit.PeA/1000).ToString("F2")+" km":
                    string.Format("等待入气 · β {0:F0}   近点 {1:F2} km",beta,ship.orbit.PeA/1000);
            }else if(mode==Mode.Raise){
                double height=raisingAp?ship.orbit.ApA:ship.orbit.PeA;
                Need(ship.orbit.PeA>top+1000&&Math.Abs(height+body.Radius-goal)<900,"抬轨偏差超限");
                if(KeepEllipse&&!raisingAp){
                    Captured("抬轨完成 · 保留远点转往卫星");return;
                }
                if(Math.Abs(ship.orbit.PeA+body.Radius-goal)<500&&Math.Abs(ship.orbit.ApA+body.Radius-goal)<500){
                    mode=Mode.Verify;settle=t+2;Status="复核圆轨道";return;
                }
                double ut=t+(raisingAp?ship.orbit.timeToAp:ship.orbit.timeToPe);
                State x=Search.At(ship.orbit,ut);
                Arm(Mode.Close,ut,EntryMath.AtApsis(x,mu,x.R.Len));
                if(raisingAp)Status="远点圆化";
            }else{mode=Mode.Verify;settle=t+2;Status="复核圆轨道";}
        }
        internal override void Fly(FlightCtrlState input)
        {
            input.mainThrottle=0;if(!SamplePower())return;
            if(Done||mode==Mode.Inflate||mode==Mode.Verify||Now<wake)return;
            Need(ship.mainBody==body&&ship.IsControllable,"失去控制权限");
            if(mode==Mode.Entry||mode==Mode.Coast){
                V3 axis=Search.Read(ship.srf_velocity.xzy).Unit*(Front?1:-1);
                burn.Point(input,axis,axis,Now,Front);
            }else if(!burn.Finished){
                Need(ship.altitude>top&&(burn.Firing||Now<burn.Program.Start+.4),"点火高度或时间异常");
                burn.Step(input,Now);
            }
        }
    }
}
