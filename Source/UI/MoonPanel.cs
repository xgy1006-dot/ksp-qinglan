using System;
using System.Linq;
using System.Collections.Generic;
using QingLan.Transfers;
using UnityEngine;

namespace QingLan
{
    public sealed partial class FlightPanel
    {
        MoonSearch moonJob;
        bool moonOpen,moonAir,moonFront=true,moonVariants=true;
        int moonIndex,moonHeight=100,moonDays=12,moonPick,moonBudget;
        double moonEpoch,moonRadius,moonSnapshot;
        string moonNote="";
        static readonly string[] moonNames={"Vall","Tylo","Laythe","Bop","Pol"};
        void ClearMoon(){
            if(moonJob!=null)moonJob.Cancel=true;
            moonJob=null;moonPick=0;moonNote="";
        }
        void CloseMoon(){ClearMoon();moonOpen=false;}
        internal static World[] MoonBodies(CelestialBody planet,double epoch)
        {
            var moons=new List<World>();
            foreach(var b in FlightGlobals.Bodies){
                if(b.orbit==null||b.orbit.referenceBody!=planet)continue;
                double margin=b.bodyName=="Tylo"?25000:b.bodyName=="Laythe"?65000:15000;
                moons.Add(new World(b.bodyName,b.gravParameter,b.Radius,Math.Max(Search.SafeRadius(b),b.Radius+margin),
                    b.sphereOfInfluence,planet.gravParameter,epoch,Search.At(b.orbit,epoch)));
            }
            return moons.ToArray();
        }
        // Unity temperature, density, rotation and ephemerides are copied on the main thread.
        static Func<MoonStart> AirOption(MoonSearch job,CelestialBody body,MoonStart s)
        {
            double top=body.atmosphereDepth,radius=body.Radius;
            if(!body.atmosphere||Math.Abs(radius-6000000)>1||Math.Abs(top-200000)>1||s.Paid>=5157)
                throw new ArgumentException("气捕预估仅适用原版 Jool 与 QL-J5A");
            var temp=new double[2001];var rho=new double[2001];
            for(int i=0;i<temp.Length;i++){
                double h=top*i/2000;
                temp[i]=J5Vehicle.Temperature(body,h,s.At.R);
                if(i<2000)rho[i]=body.GetDensity(Math.Max(0,body.GetPressure(h)),temp[i]);
            }
            V3 a=Search.Read(body.getRFrmVel(body.position+new Vector3d(radius,0,0)).xzy)/radius;
            V3 b=Search.Read(body.getRFrmVel(body.position+new Vector3d(0,0,radius)).xzy)/radius;
            double mass=48130*Math.Exp(-s.Paid/(350*9.80665));
            var model=new EntryMath(radius,body.gravParameter,top,body.sphereOfInfluence,new V3(b.Z,-a.Z,a.Y),
                 rho,mass,s.Incoming,s.At.R.Len-radius,J5Drag.Profile(temp,top));
            return ()=>{
                var air=job.AirStart(model,s.Incoming,s.InUT,s.Paid,radius,top,s.At.R.Len,s.Route);
                air.Route=s.Route;return air;
            };
        }
        MoonStart LiveStart(CelestialBody body,double now)
        {
            double edge=FlightLimits.InnerEdge(body)-500000;
            if(ship.LandedOrSplashed||ship.altitude<=body.atmosphereDepth||ship.orbit.eccentricity>=1||
               ship.orbit.ApR>=edge||ship.orbit.PeA<=0)
                throw new ArgumentException("需已捕获，且远点位于最内侧卫星引力范围以内");
            if(ship.orbit.PeA<210000){
                if(ship.verticalSpeed<=0||!Search.Covers(ship.orbit,now+ship.orbit.timeToAp))
                    throw new ArgumentException("请在出气上升段、远点前重算");
                return MoonStart.FromExit(Search.At(ship.orbit,now),now,0,body.gravParameter,
                      body.Radius+250000,edge,"出气");
            }
            double ut=now+ship.orbit.timeToPe;
            if(ut-now<180)ut+=ship.orbit.period;
            if(!Search.Covers(ship.orbit,ut))throw new ArgumentException("近点前存在其他遭遇");
            return MoonStart.Peri(Search.At(ship.orbit,ut),ut,0,"当前");
        }
        void BeginMoon()
        {
            ClearMoon();
            try{
                bool live=ship.mainBody.bodyName=="Jool";
                var body=live?ship.mainBody:destination;
                moonSnapshot=Planetarium.GetUniversalTime();
                if(!live&&(shown==null||body==null||body.bodyName!="Jool"||shown.Depart<=moonSnapshot))
                    throw new ArgumentException("请重新选择未过期的 Jool 路线");
                // Never mix the chart's historical world rotation and the current frame.
                var moons=live?MoonBodies(body,moonSnapshot):worker.Satellites;
                var target=Array.Find(moons,m=>m.Name==moonNames[moonIndex]);
                var starts=live?new[]{LiveStart(body,moonSnapshot)}:
                    MoonStart.Arrivals(shown,worker.Results,moonVariants);
                var start=Array.Find(starts,s=>s.Incoming.R.Len>0);
                moonEpoch=live?moonSnapshot:shown.Arrival;
                moonRadius=body.Radius;
                var j=new MoonSearch(body.gravParameter,Search.SafeRadius(body),body.sphereOfInfluence,moons,target,
                        moonHeight*1000,moonEpoch+moonDays*21600,starts);
                if(!live&&moonAir&&start!=null){
                    try{j.Air=AirOption(j,body,start);}
                    catch(ArgumentException e){moonNote=e.Message;}
                }else if(!live&&moonAir&&moonVariants)moonNote="同一窗口下缺少不经卫星借力的气捕来向";
                moonJob=j;
                var thread=new System.Threading.Thread(j.Run);thread.IsBackground=true;thread.Start();
            }catch(Exception e){ClearMoon();moonNote=e.Message;}
        }
        void MoonWindow()
        {
            bool live=ship.mainBody.bodyName=="Jool";
            if(!live&&Key(626,86,208,28,moonVariants?"比较同窗卫星借力":"仅当前来向",moonVariants)){
                moonVariants=!moonVariants;ClearMoon();
            }
            bool air=!live&&shown!=null&&(shown.Moons.Length==0||moonVariants);
            Label(16,9,660,27,"青岚   /   卫星联合规划      Jool  →  "+moonNames[moonIndex]+"   "+moonHeight+" km 圆轨道",17,Aqua);
            if(Key(688,9,146,28,"返回引力弹射")){CloseMoon();return;}
            for(int i=0;i<moonNames.Length;i++)
                if(Key(16+i*86,49,81,28,moonNames[i],i==moonIndex)){moonIndex=i;ClearMoon();}
            if(Key(451,49,120,28,"终轨 "+moonHeight+" km")){
                moonHeight=moonHeight==100?150:moonHeight==150?200:moonHeight==200?75:100;ClearMoon();
            }
            if(Key(577,49,124,28,"限时 "+moonDays+" 天")){
                moonDays=moonDays==12?24:moonDays==24?48:moonDays==48?6:12;ClearMoon();
            }
            bool busy=moonJob!=null&&!moonJob.Done;
            if(Key(707,49,127,28,busy?"取消搜索":"联合搜索",true)){if(busy)ClearMoon();else BeginMoon();}
            if(air){
                if(Key(16,86,206,28,moonAir?"含 J5A 单次气捕":"不含大气捕获",moonAir)){moonAir=!moonAir;ClearMoon();}
            }else Label(16,86,210,28,live?"按当前 Jool 轨道":"沿用已选卫星借力",14,Pale);
            if(Key(228,86,174,28,moonFront?"省时省油候选":"查看全部方案")){
                moonFront=!moonFront;moonPick=0;
            }
            if(!live&&Key(408,86,209,28,new[]{"不限 Δv","J5A 满载预算","J5A 留 15% Δv"}[moonBudget])){
                moonBudget=(moonBudget+1)%3;moonPick=0;
            }
            Label(16,125,818,24,live?"从当前轨道起算剩余 Δv，按计算时快照预测，机动后请重算。":
                string.Join(" → ",Array.ConvertAll(shown.Stops,p=>p.Body.Name))+"    ·    从出发停泊轨道起算，不计地面上升",14,Pale);
            Label(16,152,818,22,"时限按"+(live?"当前时刻":"原定 Jool 近点")+"起算，1 天为 6 小时。近点直转、椭圆调相和先圆化按相同卫星终轨比较。",13,Muted);
            Box(16,182,818,1,Surface);
            var job=moonJob;
            if(job==null||!job.Done){
                Label(20,215,805,30,job!=null?"正在搜索相位和卫星入界点，检查沿途引力范围…":moonNote!=""?moonNote:
                       "选择卫星和目标高度，点击联合搜索。可用 Δv 过滤或切换为查看全部方案。",16,Aqua);
                Label(20,256,805,25,"若刚飞出大气，请在上升段重算。计算期间游戏继续运行，请注意远点和剩余调姿时间。",14,Amber);
            }else if(job.Error!=null)Label(20,215,805,30,job.Error,15,Amber);
            else DrawMoonResult(job,live);
            Label(16,547,818,23,moonNote!=""?moonNote:job!=null&&job.Done&&job.AirNote!=null?"气捕未采用 · "+job.AirNote:
                "预览采用瞬时点火。加入队列后需确认执行，按实际轨道修正，X 可接管。",13,Amber);
            Label(16,579,818,24,air&&moonAir?"气捕仅供 QL-J5A，出气后自动抬轨重算，热风险请人工评估。":
                "返回弹射页的原执行按钮仍以 Jool 为终点。",14,Muted);
        }
        void DrawMoonResult(MoonSearch job,bool live)
        {
            double budget=live||moonBudget==0?double.PositiveInfinity:5157.85*(moonBudget==1?1:.85);
            var list=moonFront?job.Options(budget):job.Best.FindAll(p=>p.Total<=budget);
            if(list.Count==0){Label(20,220,800,30,"当前 Δv 预算内无解，可查看不限预算的方案。",16,Amber);return;}
            moonPick=Math.Min(moonPick,list.Count-1);
            if(Key(16,199,88,29,"上一项"))moonPick=(moonPick+list.Count-1)%list.Count;
            if(Key(110,199,88,29,"下一项"))moonPick=(moonPick+1)%list.Count;
            var z=list[moonPick];var s=z.Start;
            Label(212,198,620,32,string.Format("{0}/{1}    {2} · {3}    {4:F1} m/s     {5:F2} 天",moonPick+1,list.Count,
                 s.Label,z.Kind,z.Total,(z.Arrival-moonEpoch)/21600),17,Aqua);
            var low=job.Best.Find(p=>p.Start==s&&p.Kind=="先圆化");
            string comparison=low==null?"没有同来向的先圆化对照":string.Format("同来向先圆化 {0:F1} m/s    ·    本方案{1} {2:F1} m/s",
                  low.Total,z.Total<=low.Total?"节省":"多用",Math.Abs(low.Total-z.Total));
            if(z.ReferenceTotal>0)comparison+=string.Format("    ·    实飞校准后同类最低估计 {0:F1} m/s（仅参考）",z.ReferenceTotal);
            Label(16,244,815,25,comparison,15,Pale);
            Label(16,275,812,25,string.Format("前段 {0:F1}    +    Jool 近点 {1:F1}    +    转移 {2:F1}    +    卫星制动 {3:F1}   m/s",s.Paid,z.Prep,z.Injection.Len,z.Brake.Len),15,Pale);
            Label(16,307,815,24,s.LiftUT>0?(s.AirPe>0?"入气瞄准 "+(s.AirPe/1000).ToString("F3")+" km    ":"")+
                "远点抬轨 "+DateAt(s.LiftUT)+"    "+s.LiftDV.ToString("F2")+" m/s（已计入前段）":"Jool 近点前不额外圆化",14,Muted);
            Label(16,339,818,24,"Jool 近点    "+DateAt(s.UT)+(z.HoldAp>0?"    中间远点 "+((z.HoldAp-moonRadius)/1000).ToString("F1")+" km":"    在此直接转移"),15,Pale);
            Label(16,372,815,24,"转移点火    "+DateAt(z.Depart)+"    距近点 "+Interval(z.Depart-s.UT),15,Pale);
            Label(16,405,815,24,"卫星入界    "+DateAt(z.Entry)+"    相对速度 "+z.In.V.Len.ToString("F2")+" m/s",15,Pale);
            Label(16,438,815,24,"卫星圆化    "+DateAt(z.Arrival)+"    制动 "+z.Brake.Len.ToString("F2")+" m/s",15,Pale);
            V3 along=z.From.V.Unit,normal=z.From.R.Cross(along).Unit,outward=along.Cross(normal);
            Label(16,472,815,24,string.Format("转移矢量   顺行 {0:F2}    外向 {1:F2}    r×v 方向 {2:F2} m/s    ·    转移弧最低 {3:F1} km",
                along.Dot(z.Injection),outward.Dot(z.Injection),normal.Dot(z.Injection),(z.MinR-moonRadius)/1000),14,Muted);
            double now=Planetarium.GetUniversalTime();
            double first=live?(s.LiftUT>0?s.LiftUT:s.UT):shown.Depart;
            if(first>now&&Key(604,502,230,34,"加入卫星联合任务",true)){
                try{
                    var r=s.Route;
                    if(!live&&r==null)throw new InvalidOperationException("请重新选择 Jool 来向");
                    double ut=live?0:r.Launch(site,rotation,worker.Home.Epoch,Math.Sqrt(worker.Home.Mu/Math.Pow(worker.Park,3)),StackProfile.Fits(ship));
                    var order=new MoonOrder(z,moonNames[moonIndex],moonHeight*1000,moonEpoch+moonDays*21600,budget);
                    EditMission(r,ut,order);return;
                }catch(Exception e){moonNote=e.Message;}
            }
            Label(16,507,576,25,first<=now?"首个窗口已过，请重新计算":"首个窗口还有 "+Interval(first-now)+"    ·    "+(moonPick==0?"当前筛选下最省":"比最省多用 "+(z.Total-list[0].Total).ToString("F1")+" m/s"),14,first<=now?Amber:Aqua);
        }
    }
}
