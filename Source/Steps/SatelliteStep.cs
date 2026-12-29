using System;
using System.Linq;
using UnityEngine;
namespace QingLan.Transfers
{
    // One immutable selection. The spacecraft never uses the preview's inertial
    // vectors as commands. Rebuild the arrival and rotate each SOI target afresh.
    internal sealed class MoonOrder
    {
        internal MoonPlan Choice;
        internal string Name;
        internal double Height,Latest,Cap;
        internal bool Air {get{return Choice.Start.AirPe>0;}}
        internal MoonOrder(MoonPlan plan,string name,double height,double latest,double cap)
        {
            Choice=plan;Name=name;Height=height;Latest=latest;Cap=cap;
            BurnControl.Require(plan!=null&&height>0&&plan.Total<=cap&&plan.Arrival<latest,
                "卫星任务已过期或超出预算");
        }
    }

    internal sealed class MoonRequest{
        internal MoonOrder Order;internal bool Warp;
        internal Func<double> Budget;
    }
    internal sealed class SatelliteStep : PoweredStep
    {
        bool Done {get{return !Active;}}
        internal double Wake {get;private set;}
        internal BurnControl Motor {get{return motor;}}
        internal double NextEvent {get{return inbound&&plan!=null?plan.Entry:Wake;}}
        Vessel ship;
        CelestialBody planet,moon;
        MoonOrder order;
        Func<double> available;
        bool warp;
        double gm,goal,floor;
        MoonSearch job;
        MoonPlan plan;
        World target;
        BurnControl motor;
        Action next;
        double settle,deadline;
        bool inbound,local,stopped;
        int corrections,trims;
        static double Now {get{return Planetarium.GetUniversalTime();}}
        static void Need(bool ok,string why){BurnControl.Require(ok,why);}
        void Say(string text){
            Status=order.Name+" · "+text;
            Debug.Log("[QLSat] "+Now.ToString("F2")+" "+Status);
        }
        internal override void Describe(FlightSnapshot f){
            f.Phase=Status;f.Countdown=Wake-Now;
            f.Add("卫星 {0}   目标轨道 {1:F1} km",order.Name,order.Height/1000);
            f.Add("下次操作 {0:F1} s    方案 {1:F1} m/s",Math.Max(0,NextEvent-Now),order.Choice.Total);
            Telemetry.Motor(f,motor);
        }
        internal override void Enter(object data)
        {
            var req=(MoonRequest)data;BeginPower();var v=Lease.Ship;
            ship=Lease.Ship;order=req.Order;available=req.Budget;warp=req.Warp;planet=ship.mainBody;
            moon=FlightGlobals.Bodies.FirstOrDefault(b=>b.bodyName==order.Name);
            Need(planet.bodyName=="Jool"&&moon!=null&&moon.orbit.referenceBody==planet,"卫星不属于 Jool");
            gm=planet.gravParameter;goal=moon.Radius+order.Height;floor=Search.SafeRadius(planet);
            Need(goal>=Search.SafeRadius(moon)&&goal<.45*moon.sphereOfInfluence,"目标卫星高度无效");
            Need(v.altitude>planet.atmosphereDepth&&TimeWarp.CurrentRateIndex==0&&!v.packed,"请在大气外常速接管");
            if(v.orbit.eccentricity<1&&v.orbit.PeA<planet.atmosphereDepth+10000){
                Need(v.orbit.eccentricity<1&&v.verticalSpeed>0&&v.orbit.timeToAp>70&&
                    v.orbit.ApA>250100&&v.orbit.ApR<FlightLimits.InnerEdge(planet)-500000,
                    "需出气后正在上升且有足够抬轨时间");
                double t=Now+v.orbit.timeToAp;
                State x=Search.At(v.orbit,t);
                Fire(t,EntryMath.AtApsis(x,gm,planet.Radius+250000),"出气远点抬轨",Replan,false,0);
            }else Replan();
        }
        internal override void Exit(){
            stopped=true;
            if(job!=null)job.Cancel=true;
            motor=null;next=null;
        }
        void Replan()
        {
            var o=ship.orbit;
            double t=Now+o.timeToPe;
            if(t<Now+180&&o.eccentricity<1)t+=o.period;
            Need(t>Now+75&&t<order.Latest&&Search.Covers(o,t)&&o.PeA+planet.Radius>=floor,
                 "Jool 近点高度或剩余时间不足");
            State x=Search.At(o,t);
            var start=MoonStart.Peri(x,t,0,"实时");
            var bodies=QingLan.FlightPanel.MoonBodies(planet,Now);
            target=Array.Find(bodies,b=>b.Name==order.Name);
            job=new MoonSearch(gm,floor,planet.sphereOfInfluence,bodies,target,order.Height,order.Latest,start);
            Say("按实际近点与卫星相位重算");
            deadline=t-50;
            var worker=new System.Threading.Thread(job.Run);worker.IsBackground=true;worker.Start();
        }
        void Select()
        {
            Need(Now<deadline,"卫星窗口已过，停止点火");
            if(!job.Done)return;
            Need(job.Error==null,job.Error);
            double budget=available();
            var chosen=order.Choice;
            // Preserve the selected route family and time preference where feasible.
            var candidates=job.Best.Where(p=>p.Total*1.04+30<=budget&&p.Arrival<order.Latest)
                .OrderBy(p=>p.Kind==chosen.Kind?0:1)
                .ThenBy(p=>Math.Abs(p.Arrival-chosen.Arrival)/21600+Math.Abs(p.Total-(chosen.Total-chosen.Start.Paid))/250);
            foreach(var p in candidates){
                double when=p.Prep>.0001?p.Start.UT:p.Depart;
                if(when<Now+50||p.Entry-p.Depart<500||p.Arrival-p.Entry<150)continue;
                plan=p;break;
            }
            Need(plan!=null,"无满足时限、调姿和燃料余量的卫星路线");
            Say(plan.Kind+" · 剩余预计 "+plan.Total.ToString("F1")+" m/s");
            if(plan.Prep<.0001){PrepareTransfer();return;}
            State at=Search.At(ship.orbit,plan.Start.UT);
            var dv=EntryMath.AtApsis(at,gm,plan.HoldAp);
            double ellipse=at.V.Dot(dv)<0&&plan.HoldAp>1.1*at.R.Len?plan.HoldAp:0;
            Fire(plan.Start.UT,dv,plan.Kind,AfterHold,plan.Kind=="先圆化",ellipse);
        }
        void AfterHold()
        {
            var o=ship.orbit;
            Need(o.eccentricity<1&&o.PeA+planet.Radius>floor&&o.ApR<FlightLimits.InnerEdge(planet)&&
                 Math.Abs(o.ApR-plan.HoldAp)<Math.Max(10000,plan.HoldAp*.01),"调相轨道偏差过大");
            PrepareTransfer();
        }
        void PrepareTransfer()
        {
            Need(plan.Depart>Now+45&&Search.Covers(ship.orbit,plan.Depart),"转移前有其他遭遇或时间不足");
            if(plan.Depart>Now+650)Wait(plan.Depart-600,"等待转移窗口",Inject);
            else Inject();
        }
        V3 EntryPoint()
        {
            V3 refPos=target.At(plan.Entry).R,live=Search.At(moon.orbit,plan.Entry).R;
            double a=Math.Atan2(live.Y,live.X)-Math.Atan2(refPos.Y,refPos.X);
            V3 r=plan.In.R;
            return live+new V3(r.X*Math.Cos(a)-r.Y*Math.Sin(a),r.X*Math.Sin(a)+r.Y*Math.Cos(a),r.Z);
        }
        V3 Aim(double ut){
            return Retarget.Solve(gm,Search.At(ship.orbit,ut),EntryPoint(),plan.Entry-ut,floor);
        }
        void Inject(){
            V3 dv=Aim(plan.Depart);
            Need(Math.Abs(dv.Len-plan.Injection.Len)<Math.Max(80,.12*plan.Injection.Len)&&
                 available()>dv.Len+plan.Brake.Len+25,"实际转移偏差过大或燃料不足");
            Fire(plan.Depart,dv,"转移点火",NextCourse,false,0);
        }
        void NextCourse(){
            double left=plan.Entry-Now;
            Need(left>130,"入界提前量不足");
            if(corrections<3&&left>550){
                double t=corrections==0?Now+3:plan.Entry-Math.Min(16000,left*(corrections==1?.46:.13));
                Wait(Math.Max(Now+2,Math.Min(t,plan.Entry-320)),"飞行中 · 准备修正",Correct);
            }else{
                inbound=true;deadline=plan.Entry+120;
                Wait(plan.Entry-150,"接近卫星引力范围",Enter);
            }
        }
        void Correct(){
            double t=Now+55;
            Need(Search.Covers(ship.orbit,t)&&plan.Entry>t+120,"提前遭遇或修正过晚");
            corrections++;
            V3 dv=Aim(t);
            Need(dv.Len<60,"卫星入界瞄准偏差超限");
            if(dv.Len<.00006){
                Debug.Log("[QLSat] "+Now.ToString("F2")+" "+order.Name+" 跳过修正 "+corrections+" 需求 "+OrbitBounds.DeltaText(dv.Len));
                NextCourse();
            }
            else Fire(t,dv,"中途修正 "+corrections,NextCourse,false,0);
        }
        void Enter(){
            if(ship.mainBody!=moon){
                Need(Now<deadline,"错过卫星引力范围");
                Wake=Math.Min(deadline,Now+8);next=Enter;return;
            }
            inbound=false;local=true;
            var o=ship.orbit;
            Need(o.eccentricity>1&&o.timeToPe>125&&Math.Abs(o.PeA-order.Height)<Math.Max(50000,goal*.3),
                "卫星入界状态超差");
            double t=Now+48;
            State a=Search.At(o,t);
            var dv=Retarget.Flyby(a,moon.gravParameter,goal,a.R.Cross(a.V).Unit);
            Need(dv.Len<55,"卫星近点改瞄超限");
            if(dv.Len<.00005)Capture();
            else Fire(t,dv,"卫星近点改瞄",Capture,false,0);
        }
        void Capture(){
            var o=ship.orbit;
            Need(Math.Abs(o.PeA-order.Height)<350&&o.timeToPe>55,"卫星近点未满足制动要求");
            double t=Now+o.timeToPe;
            State a=Search.At(o,t);
            V3 dv=a.V.Unit*(TransferMath.Circular(moon.gravParameter,a.R.Len)-a.V.Len);
            Need(t<order.Latest&&Math.Abs(dv.Len-plan.Brake.Len)<160,"捕获时间或制动量超差");
            Fire(t,dv,"卫星捕获与圆化",Verify,true,0);
        }
        void Verify(){
            var o=ship.orbit;
            Need(o.eccentricity<1&&o.PeA>moon.atmosphereDepth&&o.ApR<moon.sphereOfInfluence,"未建立安全卫星轨道");
            double pe=Math.Abs(o.PeA-order.Height),ap=Math.Abs(o.ApA-order.Height);
            if(Math.Max(pe,ap)<=250||trims>=2&&Math.Max(pe,ap)<950){
                Say(string.Format("入轨完成  近点 {0:F1} m  远点 {1:F1} m",o.PeA,o.ApA));Finish(Status);return;

            }
            Need(++trims<=2&&Math.Max(pe,ap)<30000,"卫星圆化误差超限");
            double t=Now+(pe>ap?o.timeToAp:o.timeToPe);
            if(t<Now+90)t+=o.period;
            State a=Search.At(o,t);
            Fire(t,EntryMath.AtApsis(a,moon.gravParameter,goal),"圆轨道精调",Verify,false,0);
        }
        void Wait(double ut,string text,Action action){
            Wake=ut;next=action;settle=Now+.6;Say(text);
        }
        void Fire(double ut,V3 dv,string text,Action action,bool circle,double ellipse){
            Need(dv.Len>0&&TransferMath.Valid(dv.Len)&&available()>dv.Len+5&&Search.Covers(ship.orbit,ut),
                "机动超出推进剂或轨道范围");
            var b=new BurnControl(ship,ut,dv,circle,null,1,ellipse);
            Need(b.Program.Start>Now+33&&b.Program.Start+b.Program.Duration<order.Latest&&
                available()>b.Program.Impulse.Len+5,"燃烧时间、调姿或燃料余量不足");
            motor=b;
            Wait(b.Program.Start-32,text+" "+OrbitBounds.DeltaText(b.Program.Impulse.Len),action);
        }
        internal override void Tick(){
            if(stopped||Done)return;
            Need(Now<order.Latest,"超出卫星任务时限");
            Need(ship.mainBody==(local?moon:planet)||inbound&&ship.mainBody==moon,"意外进入其他引力范围");
            Need(ship.altitude>ship.mainBody.atmosphereDepth,"卫星转移意外进入大气");
            if(plan==null&&job!=null){
                Need(!ship.packed&&TimeWarp.CurrentRateIndex==0&&ship.IsControllable,"重算时失去控制");
                Select();return;
            }
            if(motor!=null&&motor.Firing){
                Need(!ship.packed&&TimeWarp.CurrentRateIndex==0,"燃烧中禁止加速");
                if(!motor.Finished)return;
                motor=null;Wake=Now+1;settle=Wake;return;
            }
            if(Now<settle)return;
            double left=Wake-Now;
            // During SOI confirmation the next sample is at most eight seconds away.
            if(Lease.Coast(left,warp&&(!inbound||left>10)))return;
            Need(ship.IsControllable,"失去控制权限");
            if(motor!=null){Need(Now<motor.Program.Start+.4,"错过点火窗口");return;}
            var action=next;next=null;action();
        }
        internal override void Fly(FlightCtrlState input){
            input.mainThrottle=0;if(!SamplePower())return;
            if(stopped||Done||motor==null||motor.Finished||Now<Wake)return;
            Need(Now<order.Latest&&ship.altitude>ship.mainBody.atmosphereDepth,"卫星任务过期或进入大气");
            Need(ship.IsControllable&&ship.mainBody==(local?moon:planet)&&
                 (motor.Firing||Now<motor.Program.Start+.4),"载具失控、中心天体改变或错过点火");
            motor.Step(input,Now);
        }
    }
}
