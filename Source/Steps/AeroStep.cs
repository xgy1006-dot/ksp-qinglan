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
        internal BrakeTrial Trial=null;
    }
    internal sealed class AeroStep : PoweredStep
    {
        enum Mode { Inflate,Repeat,Aim, Coast, Entry, Raise, Close, Verify, Approach, Capture, Bound, Lower }
        BrakeTrial trial;
        double observationEnd;
        bool boundStart,checkedBudget,checkedEntry;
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
            f.AeroAlert=warn;f.AeroPeak=peakHeat;
            if(trial!=null){
                f.AeroFault=trial.Fault;
                if(trial.Fault!=null)f.Add("试验未通过 · "+trial.Fault);
                else if(peakHeat>=.75)f.Add("热占比已达 75%，禁止复穿");
            }
            Telemetry.Motor(f,burn);
        }
        internal override void Enter(object data){
            var req=(AeroRequest)data;KeepEllipse=req.Keep;trial=req.Trial;
            if(trial!=null)Need(!req.Keep&&req.Config.Passes==1&&req.Fallback==null,"试验只能单次穿越并圆化");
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
            Need(body.atmosphere&&top>0&&goal>=body.Radius+top+10000&&(trial!=null||ship.orbit.timeToPe>420),
                "需要大气层上方至少 10 km 的目标和充分调姿时间");
            edge=OrbitBounds.OuterLimit(body);
            rho=new double[Front?2001:401];
            // Derive rotation in the same xzy coordinates as Orbit.getRelativePositionAtUT.
            V3 a=Search.Read(body.getRFrmVel(body.position+new Vector3d(body.Radius,0,0)).xzy)/body.Radius;
            V3 b2=Search.Read(body.getRFrmVel(body.position+new Vector3d(0,0,body.Radius)).xzy)/body.Radius;
            spin=new V3(b2.Z,-a.Z,a.Y);
            double t=Now+75;
            if(trial!=null){PrepareTrial(t);return;}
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
        void PrepareTrial(double t){
            Need(body.bodyName=="Jool"&&Math.Abs(goal-body.Radius-BrakeTrial.Target)<1&&
                body.Radius+BrakeTrial.CaptureAp+1000<edge&&!ship.packed&&TimeWarp.CurrentRateIndex==0,
                "单圈试验天体、轨道边界或倍率不符");
            CheckTrial();
            boundStart=ship.orbit.eccentricity<1;
            if(boundStart){
                CheckEllipse();
                Need(ship.orbit.timeToAp>360,"远点前准备时间不足");
            }else{
                Need(ship.orbit.timeToPe>3000,"入界后预捕获时间不足");
                anchor=Search.At(ship.orbit,t);
                AirAt(anchor.R);
                var model=Model(anchor);
                var dv=model.Aim(BrakeTrial.Target);
                Need(dv.Len>.00008&&dv.Len<30,"预捕获改瞄量越界");
                var hyper=new CoastArc(new State(anchor.R,anchor.V+dv),mu);
                CheckMoons(hyper,t,-hyper.Time);
                trial.Fuel(dv.Len+Math.Sqrt(hyper.Energy+2*mu/goal)-Math.Sqrt(mu/goal)+50);
                Arm(Mode.Aim,t,dv);
            }
            J5Vehicle.Deploy(ship);
            mode=Mode.Inflate;deadline=t-50;Status="单圈试验 · 检查前盾";
        }
        void CheckEllipse(){
            var o=ship.orbit;
            Need(o.eccentricity<1&&Math.Abs(o.PeA-BrakeTrial.Target)<900&&
                Math.Abs(o.ApA-BrakeTrial.CaptureAp)<1000&&o.ApA+body.Radius<edge&&
                Search.Covers(o,Now+o.timeToAp+1),"预捕获椭圆偏差超限或卫星遭遇");
        }
        void WaitBound(){
            CheckEllipse();
            Need(ship.orbit.timeToAp>260,"单圈远点窗口不足");
            mode=Mode.Bound;wake=Now+ship.orbit.timeToAp-240;settle=Now+1;
            Status="预捕获椭圆 · 等待远点重算";
        }
        void CaptureApproach(double t){
            var arc=new CoastArc(Search.At(ship.orbit,t),mu);
            Need(arc.Energy>0&&arc.Time< -450&&Search.Covers(ship.orbit,t-arc.Time),"预捕获时间不足或卫星遭遇");
            CheckMoons(arc,t,-arc.Time);
            mode=Mode.Approach;wake=t-arc.Time-(trimmed?450:1800);settle=t+1;
            Status="单圈试验 · 等待近点预捕获";
        }
        void CheckTrial(){
            Need(ship.IsControllable,"单圈试验失控");
            string why=trial.Health();
            if(why!=null)throw new InvalidOperationException(why);
            string gap=trial.Recorder();
            if(gap!=null){
                if(mode==Mode.Entry||ship.altitude<=top||observationEnd>0)trial.Reject(gap);
                else throw new InvalidOperationException(gap);
            }
        }
        void TrialWindow(double t){
            if(Waiting(t))return;
            if(mode==Mode.Approach){
                double peri=t+ship.orbit.timeToPe;
                Need(ship.orbit.eccentricity>1&&Search.Covers(ship.orbit,peri),"预捕获轨道改变或卫星遭遇");
                if(!trimmed&&Math.Abs(ship.orbit.PeA-BrakeTrial.Target)>5&&peri-t>900){
                    anchor=Search.At(ship.orbit,t+75);
                    var adjust=Model(anchor).Aim(BrakeTrial.Target);
                    Need(adjust.Len>.00004&&adjust.Len<5,"预捕获修正越界");
                    trimmed=true;Arm(Mode.Aim,t+75,adjust);return;
                }
                Need(Math.Abs(ship.orbit.PeA-BrakeTrial.Target)<=10,"预捕获近点偏差超过 10 m");
                var state=Search.At(ship.orbit,peri);
                trial.Fuel(state.V.Len-Math.Sqrt(mu/goal)+50);
                Arm(Mode.Capture,peri,EntryMath.AtApsis(state,mu,body.Radius+BrakeTrial.CaptureAp));
                Need(burn.Program.Duration<300,"预捕获推力不足");
                Status="有限推力预捕获 · 250 × 2500 km";
            }else{
                CheckEllipse();
                double ap=t+ship.orbit.timeToAp;
                var state=Search.At(ship.orbit,ap);
                pe=trial.Select(body,spin,state,trial.Engine());
                Arm(Mode.Lower,ap,EntryMath.AtApsis(state,mu,body.Radius+pe));
                Status="试验单圈 · 降轨至 "+pe.ToString("F1")+" m";
            }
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
            checkedBudget=false;mode=next;wake=burn.Program.Start-45;settle=Now+1;
            Status=next==Mode.Aim?"大气捕获 · 调整近点":next==Mode.Raise?"出大气 · 远点抬轨":"近点圆化";
            Debug.Log("[QLAero] "+Status+" ut="+t+" dv="+dv.Len);
        }
        bool Waiting(double t)
        {
            return Lease.Coast(wake-t,warp&&t>=settle);
        }
        void ObserveHeat(bool describe){
            double heat=0;
            foreach(Part p in ship.parts)heat=Math.Max(heat,Math.Max(p.skinTemperature/p.skinMaxTemp,p.temperature/p.maxTemp));
            peakHeat=Math.Max(peakHeat,heat);peakQ=Math.Max(peakQ,ship.dynamicPressurekPa);
            if(describe)Status=string.Format("第 {0} 次穿越  动压 {1:F1} kPa  温度上限占比 {2:P0}",pass,ship.dynamicPressurekPa,heat);
            if(!warn&&(heat>.85||ship.dynamicPressurekPa>70||burn.Angle>(Front?.035:.18))){
                warn=true;ScreenMessages.PostScreenMessage("青岚 · 热负荷、动压或姿态超出预期，保持防热朝向",8,ScreenMessageStyle.UPPER_CENTER);
            }
            if(trial!=null){
                if(peakHeat>=.78)trial.Reject("温限达到 78%，终止试验");
                if(peakQ>70)trial.Reject("动压越界");
                if(burn.Angle>.035)trial.Reject("迎风姿态越界");
            }
        }
        internal override void Tick()
        {
            double t=Now;
            Need(ship.mainBody==body,"大气捕获中中心天体改变");
            if(trial!=null)CheckTrial();
            if(mode==Mode.Inflate){
                Need(t<deadline&&TimeWarp.CurrentRateIndex==0,"充气盾未能及时展开，未改瞄");
                if(J5Vehicle.Ready(ship)){
                    if(boundStart){WaitBound();return;}
                    mode=Mode.Aim;Status="前盾展开 · 瞄准入气";}
                return;
            }
            if(Front&&!ship.packed)Need(J5Vehicle.Ready(ship),"前盾状态异常，请接管");
            if(mode==Mode.Bound||mode==Mode.Approach){TrialWindow(t);return;}
            if(mode==Mode.Entry){
                Need(!ship.packed&&TimeWarp.CurrentRateIndex==0&&t<deadline&&ship.IsControllable,"穿越超时、加速或失控");
                ObserveHeat(true);
                if(ship.altitude<=top||ship.verticalSpeed<=0)return;
                var o=ship.orbit;
                Debug.Log("[QLAero] exit massOrBeta="+beta+" ap="+o.ApA+" pe="+o.PeA+" peakQ="+peakQ+" tempFraction="+peakHeat);
                Need(o.eccentricity<1&&o.ApA>top+5000&&o.ApA+body.Radius<edge,"出大气远点异常，请立即接管");
                if(trial!=null){
                    Need(o.ApA>=268000&&o.ApA<BrakeTrial.CaptureAp&&Search.Covers(o,t+o.timeToAp),"单圈出气轨道越界");
                    observationEnd=t+121;
                    var power=burn.Engine;power.Mass=ship.GetTotalMass();
                    var costs=EntryMath.TrimCosts(Search.At(o,t),mu,goal,power);
                    trial.Fuel(costs[0]+costs[1]);
                }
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
                if(trial!=null&&trial.Fault!=null){Fail(trial.Fault+" · 已安全圆化，试验未通过");return;}
                Captured(trial!=null?"试验单圈气刹圆化完成":"大气捕获圆化完成");return;
            }
            if(mode==Mode.Coast){
                if(Waiting(t))return;
                Need(t<interfaceUT+60&&ship.IsControllable,"错过入气窗口或失控");
                if(trial!=null&&ship.altitude>top){
                    Need(Math.Abs(ship.orbit.PeA-pe)<=10&&Search.Covers(ship.orbit,interfaceUT),"单圈入气近点偏差超过 10 m 或存在提前遭遇");
                    if(!checkedEntry){trial.Fuel(trial.ExitBudget);checkedEntry=true;}
                    if(interfaceUT-t<60)Need(burn.Angle<=.035,"入气前未对准前盾");
                }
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
            if(trial!=null&&t<observationEnd){
                Need(!ship.packed&&TimeWarp.CurrentRateIndex==0,"出气观测期禁止打包或加速");return;
            }
            if(burn.Firing)Need(!ship.packed&&TimeWarp.CurrentRateIndex==0,"点火中禁止加速");
            else if(Waiting(t))return;
            Need(ship.IsControllable&&(burn.Firing||t<burn.Program.Start+.4),"失控或错过点火");
            if(trial!=null&&!checkedBudget){
                if(mode==Mode.Lower){
                    CheckEllipse();
                    foreach(Part p in ship.parts)Need(p.skinTemperature<=300&&p.temperature<=300,"入气前部件未充分冷却");
                    trial.Fuel(burn.Program.Impulse.Len+trial.ExitBudget);
                }else trial.Fuel(burn.Program.Impulse.Len);
                checkedBudget=true;
            }
            if(!burn.Finished)return;
            if(mode==Mode.Capture){WaitBound();return;}
            if(mode==Mode.Repeat||mode==Mode.Lower){
                var arc=new CoastArc(Search.At(ship.orbit,t),mu);
                if(trial!=null)Need(Math.Abs(arc.Peri-body.Radius-pe)<=10,"降轨后近点偏差超过 10 m，请立即接管");
                double dt=(arc.Period-arc.Time-arc.AtRadius(body.Radius+top))%arc.Period;
                Need(arc.Energy<0&&dt>150&&Math.Abs(arc.Peri-body.Radius-pe)<20&&Search.Covers(ship.orbit,t+dt),
                     "再次穿越轨道异常，请立即接管");
                interfaceUT=t+dt;wake=interfaceUT-150;settle=t+1;checkedPe=true;
                mode=Mode.Coast;Status="等待第 "+pass+" 次穿越";
            }else if(mode==Mode.Aim){
                if(trial!=null){CaptureApproach(t);return;}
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
            if(Done||mode==Mode.Inflate||mode==Mode.Verify||mode==Mode.Bound||mode==Mode.Approach||Now<wake)return;
            if(trial!=null&&!checkedBudget&&mode!=Mode.Coast&&mode!=Mode.Entry)return;
            Need(ship.mainBody==body&&ship.IsControllable,"失去控制权限");
            if(mode==Mode.Entry||mode==Mode.Coast){
                V3 axis=Search.Read(ship.srf_velocity.xzy).Unit*(Front?1:-1);
                burn.Point(input,axis,axis,Now,Front);
                if(trial!=null&&ship.altitude<=top)ObserveHeat(false);
            }else if(!burn.Finished){
                Need(ship.altitude>top&&(burn.Firing||Now<burn.Program.Start+.4),"点火高度或时间异常");
                burn.Step(input,Now);
            }
        }
    }
}
