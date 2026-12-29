using System;
using System.Collections.Generic;
using UnityEngine;
using QingLan.Transfers;

namespace QingLan
{
    public sealed partial class FlightPanel
    {
        Rect assistRect=new Rect(35,55,850,624),previousAssist;
        bool assistOpen,byFlight,costPlot,continuous=true;
        int parkKm=90,spanCycles=3,assistFilter=-1;
        AssistSearch worker;
        List<Tour> choices;
        Tour shown,direct;
        AssistChart chart;
        CelestialBody origin,destination;
        string assistNote="";
        double site,rotation;
        static readonly string[] modes={"全部","直飞","单次","两次以上","三次","不同路线","无动力","卫星辅助"};
        void ResetAssist()
        {
            CloseMoon();
            if(worker!=null)worker.Cancel=true;
            if(chart!=null)Destroy(chart.Image);
            chart=null;worker=null;choices=null;shown=null;direct=null;
            origin=null;destination=null;assistNote="";confirmed=false;tourNote="";
        }
        void PollAssist()
        {
            if(worker==null)return;
            if(ship.mainBody!=origin||FlightGlobals.fetch.VesselTarget as CelestialBody!=destination){
                ResetAssist();assistNote="目标或出发天体已改变，请重新搜索";return;
            }
            if(!worker.Done||choices!=null)return;
            if(worker.Error!=null){string message=worker.Error;ResetAssist();assistNote=message;return;}
            direct=worker.Results.Find(r=>r.Legs.Length==1&&r.Moons.Length==0);
            RefreshTours();
        }
        void SelectTour(Tour r)
        {
            CloseMoon();
            if(chart!=null)Destroy(chart.Image);
            chart=null;shown=r;confirmed=false;tourNote="";preview=null;
            if(r!=null){
                try{preview=Plans.Preview(ship,r,out tourNote);
                    if(preview!=null)tourNote="";
                }catch(Exception e){tourNote=e.Message;}
            }
        }
        void RefreshTours()
        {
            if(worker==null||!worker.Done||worker.Error!=null)return;
            confirmed=false;tourNote="";
            choices=worker.Choices(assistFilter,byFlight);
            if(assistFilter==4||assistFilter==6){
                choices.Clear();var seen=new HashSet<string>();
                foreach(Tour z in worker.Results){
                    if(AssistSearch.Matches(z,assistFilter)&&seen.Add(z.Route))choices.Add(z);
                    if(choices.Count==4)break;
                }
            }
            // Filter the displayed candidates once, outside the IMGUI repaint path.
            string rejection=null;
            var feasible=new List<Tour>();
            foreach(var candidate in choices){
                SelectTour(candidate);
                if(preview!=null)feasible.Add(candidate);else rejection=tourNote;
            }
            if(feasible.Count>0)choices=feasible;
            assistNote=choices.Count==0&&rejection!=null?rejection:"";
            SelectTour(choices.Count>0?choices[0]:null);
        }
        void BeginAssist()
        {
            ResetAssist();
            try{
                origin=ship.mainBody;destination=FlightGlobals.fetch.VesselTarget as CelestialBody;
                if(origin.orbit==null||origin.orbit.referenceBody==null||origin.orbit.referenceBody==origin)
                    throw new ArgumentException("请从有公转轨道的行星或卫星开始");
                CelestialBody parent=origin.orbit.referenceBody;
                if(destination==null||destination==origin||destination==parent||destination.orbit==null||
                   destination.orbit.referenceBody!=parent)
                    throw new ArgumentException("请在地图选择与出发天体绕同一中心公转的另一颗天体");
                double epoch=Planetarium.GetUniversalTime();
                var worlds=new List<World>();World home=null,goal=null;
                foreach(CelestialBody b in FlightGlobals.Bodies){
                    if(b==parent||b.orbit==null||b.orbit.referenceBody!=parent)continue;
                    try{
                        World w=new World(b.bodyName,b.gravParameter,b.Radius,Search.SafeRadius(b),
                            b.sphereOfInfluence,parent.gravParameter,epoch,Search.At(b.orbit,epoch));
                        worlds.Add(w);
                        if(b==origin)home=w;if(b==destination)goal=w;
                    }catch(ArgumentException){if(b==origin||b==destination)throw;}
                }
                if(home==null||goal==null)throw new ArgumentException("缺少出发或目标轨道");
                if(origin.bodyName=="Kerbin"){
                    var siteVector=(origin.GetWorldSurfacePosition(0,-74.557672773,0)-origin.position).xzy;
                    site=Math.Atan2(siteVector.y,siteVector.x);rotation=origin.rotationPeriod;
                }else rotation=0;
                double ceiling=parent.orbit==null||parent.orbit.referenceBody==parent||
                    parent.sphereOfInfluence<=0?double.PositiveInfinity:parent.sphereOfInfluence;
                double dep=origin.Radius+parkKm*1000.0,cap=destination.Radius+heightKm*1000.0;
                if(dep<home.Safe||cap<goal.Safe)
                    throw new ArgumentException(string.Format("最低停泊 {0} km，最低捕获 {1} km，请调整高度",
                        Math.Ceiling((home.Safe-home.Radius)/1000),Math.Ceiling((goal.Safe-goal.Radius)/1000)));
                worker=new AssistSearch(home,goal,worlds,parent.gravParameter,Search.SafeRadius(parent),ceiling,
                    epoch+lead,spanCycles*home.Period,dep,cap,continuous);
                if(goal.Name=="Jool"){
                    worker.Satellites=MoonBodies(destination,epoch);worker.Thorough=assistFilter==6;
                }
                var thread=new System.Threading.Thread(worker.Run);
                thread.IsBackground=true;thread.Start();
            }catch(Exception e){ResetAssist();assistNote=e.Message;}
        }
        void DrawAssist()
        {
            layout=new ScreenLayout(Screen.width,Screen.height,Screen.safeArea,GameSettings.UI_SCALE,true);
            assistRect=layout.Place(assistRect,previousAssist,850,624);previousAssist=layout.Area;
            assistRect=GUI.Window(GetInstanceID()^0x514d47,assistRect,AssistWindow,"",GUIStyle.none);
        }
        void HeightKeys(int x,string title,ref int km)
        {
            Label(x,48,144,28,title+"   "+km+" km",14,Pale);
            if(Key(x+147,48,32,28,"−")){km=Math.Max(1,km-increment);ResetAssist();}
            if(Key(x+184,48,32,28,"+")){km=Math.Min(1000000,km+increment);ResetAssist();}
        }
        void AssistWindow(int id)
        {
            CelestialBody dest=FlightGlobals.fetch.VesselTarget as CelestialBody;
            Box(0,0,850,624,Navy);Box(0,0,850,3,Aqua);
            if(moonOpen){MoonWindow();GUI.DragWindow(layout.Pixels(0,0,650,40));return;}
            Label(16,8,400,30,"青岚   /   引力弹射      "+ship.mainBody.bodyName+"   →   "+
                (dest==null?"请在地图设定目标":dest.bodyName),17,Pale);
            if(Key(420,10,152,26,continuous?"连续弹射搜索 · 开":"连续弹射搜索 · 关",continuous)){
                continuous=!continuous;ResetAssist();assistFilter=-1;
            }
            if(Key(578,10,160,26,"返回轨道转移")){ResetAssist();assistOpen=false;return;}
            if(Key(744,10,90,26,"收起"))transferOpen=false;
            HeightKeys(16,"停泊",ref parkKm);HeightKeys(244,"捕获",ref heightKm);
            if(Key(472,48,94,28,"步长 "+increment))increment=increment>=10000?1:increment*10;
            if(Key(572,48,127,28,"窗口 "+spanCycles+" 公转周期")){
                spanCycles=spanCycles==1?3:spanCycles==3?6:1;ResetAssist();
            }
            bool busy=worker!=null&&!worker.Done;
            if(Key(705,48,129,28,busy?"取消  "+worker.Progress+"%":"搜索路线",true)){
                if(busy){ResetAssist();assistNote="搜索已取消";}else BeginAssist();
            }
            for(int i=0;i<modes.Length;i++){
                if(Key(16+i*71,86,69,27,modes[i],assistFilter==i-1)){assistFilter=i-1;RefreshTours();}
            }
            bool lunar=ship.mainBody.bodyName=="Jool"||shown!=null&&destination!=null&&destination.bodyName=="Jool";
            if(lunar&&Key(710,86,124,27,"卫星联合规划",true)){
                confirmed=false;moonOpen=true;ClearMoon();return;
            }
            if(Key(588,86,lunar?117:246,27,byFlight?"纯飞行时长":"时长含等待")){
                byFlight=!byFlight;RefreshTours();
            }
            Box(16,125,818,1,Surface);
            if(shown==null){
                if(worker!=null&&choices==null){
                    Label(25,172,789,36,worker.Satellites.Length>0&&worker.Progress>=91?"正在联合优化 Jool 卫星飞掠与圆化，核对安全高度":"正在搜索 "+worker.Routes.Count+" 条天体序列，校验每次飞掠的速度和高度",17,Aqua);
                    Box(25,222,790,5,Surface);Box(25,222,7.9f*worker.Progress,5,Aqua);
                }else{
                    Label(25,172,790,38,assistNote!=""?assistNote:choices!=null?"此筛选下没有通过校验的路线，可扩大窗口或开启连续弹射搜索":
                          "在地图上将另一颗行星设为目标，再搜索直飞和最多三次引力弹射。",16,assistNote!=""?Amber:Aqua);
                    Label(25,230,790,28,"从赤道顺行圆轨道开始，当前载具可以还在发射台。停泊高度可改，进入目标圆轨道的费用已计入。",14,Pale);
                    Label(25,264,790,28,"去 Jool 请设捕获高度 250 km。开启连续搜索并在搜索前选「卫星辅助」可加深搜索。",14,Pale);
                    Label(25,298,790,28,"「无动力」只看两次以上飞掠、预计出界修正合计低于 0.01 m/s 的方案。实飞仍需导航修正。",14,Pale);
                    Label(25,332,790,28,"比较时长可切换是否计入等待。窗口限制离轨时间，最早提前量沿用转移页的 "+lead+" 秒。",14,Muted);
                }
            }else DrawTours();
            Box(16,576,818,1,Surface);
            TourKeys();
            GUI.DragWindow(layout.Pixels(0,0,566,40));
        }
        static string DateAt(double ut){return KSPUtil.PrintDateCompact(ut,true,true);}
        void DrawTours()
        {
            Tour r=shown;
            double now=Planetarium.GetUniversalTime();
            Label(17,132,580,26,r.Route+(AssistSearch.Matches(r,5)?"   ·   无动力飞掠":""),16,Aqua);
            if(Key(606,131,108,27,"转移轨迹",!costPlot)&&costPlot){costPlot=false;SelectTour(r);}
            if(Key(720,131,114,27,"时间与 Δv",costPlot)&&!costPlot){costPlot=true;SelectTour(r);}
            for(int i=0;i<choices.Count;i++){
                Tour t=choices[i];
                double days=(t.Arrival-(byFlight?t.Depart:worker.Home.Epoch))/21600;
                string title=(i+1)+"  "+(i==0?"最省":t.Moons.Length>0?"卫星":t.Legs.Length==1?"直飞":(t.Legs.Length-1)+"次")+"  "+t.Total.ToString("F0")+" m/s   "+days.ToString("F0")+" 天";
                if(Key(16+206*i,165,200,34,title,t==r))SelectTour(t);
            }
            r=shown;
            if(Event.current.type==EventType.Repaint){
                if(chart==null)chart=costPlot?new AssistChart(worker,r,choices,byFlight,assistFilter):new AssistChart(worker,r);
                GUI.DrawTexture(layout.Pixels(16,210,356,356),chart.Image);
                for(int j=0;j<chart.Marks.Length;j++){
                    Vector2 pt=chart.Marks[j];
                    Label(20+356*pt.x,193+356*pt.y,22,18,costPlot?(j+1).ToString():j==0?"起":j==r.Legs.Length?"终":j.ToString(),12,Pale);
                }
            }
            if(costPlot){
                Label(28,219,330,23,"Δv  (m/s)     ·     橙色为当前选项，左下方更优",13,Pale);
                if(chart!=null)for(int j=0;j<=4;j++){
                    Label(19,502-j*62,49,20,(chart.MinCost+j*(chart.MaxCost-chart.MinCost)/4).ToString("F0"),12,Muted,TextAnchor.MiddleRight);
                    Label(44+j*68,518,64,19,(chart.MinDay+j*(chart.MaxDay-chart.MinDay)/4).ToString("F1"),12,Muted,TextAnchor.MiddleCenter);
                }
                Label(70,538,272,22,byFlight?"纯飞行时间  (坎星日)":"等待与飞行合计  (坎星日)",13,Pale,TextAnchor.MiddleCenter);
            }else Label(26,213,325,22,"赤道投影    /    虚线为天体轨道",12,Muted);
            Label(388,207,448,32,string.Format("Δv   {0:F1} m/s     ·     {1} 次飞掠",r.Total,r.Legs.Length-1+r.Moons.Length),18,Pale);
            Label(388,240,448,22,string.Format("离轨 {0:F1}    +    修正 {1:F1}    +    捕获 {2:F1}",r.First,r.Trim,r.Last),14,Muted);
            if(direct!=null){
                double diff=direct.Total-r.Total,days=(direct.Arrival-r.Arrival)/21600;
                Label(388,266,452,24,string.Format("比最低 Δv 直飞{0} {1:F1} m/s    ·    {2} {3:F1} 天",
                    diff>=0?"省":"多用",Math.Abs(diff),days>=0?"早到":"晚到",Math.Abs(days)),14,diff>=0?Aqua:Amber);
            }else Label(388,266,452,24,"窗口内无通过校验的直飞基准",14,Amber);
            Label(388,299,449,23,"离轨   "+DateAt(r.Depart)+"    "+Interval(r.Depart-now),14,r.Depart<=now?Amber:Pale);
            Label(388,325,449,23,"捕获   "+DateAt(r.Arrival)+"    飞行 "+((r.Arrival-r.Depart)/21600).ToString("F1")+" 天",14,Pale);
            double launch=r.Launch(site,rotation,worker.Home.Epoch,Math.Sqrt(worker.Home.Mu/Math.Pow(worker.Park,3)),StackProfile.Fits(ship));
            if(Transfers.TransferMath.Valid(launch)){
                Label(388,353,449,22,"KSC 参考起飞   "+DateAt(launch)+(launch<now?"   已过期":""),14,launch<now?Amber:Aqua);
                Label(388,376,449,19,"向东上升 210 s / 18°    ·    至末次离轨 "+Interval(r.Depart-launch-210),13,Muted);
            }else Label(388,353,449,22,"仅 KSC 提供地面起飞估算",13,Muted);
            Box(388,403,445,1,Surface);
            for(int i=0;i<r.Legs.Length;i++){
                Passage s=r.Stops[i+1];int y=408+40*i;
                Box(388,y+5,4,31,AssistChart.Ink[i]);
                Label(401,y,430,20,(i+1)+"  "+s.Body.Name+"    "+DateAt(s.Peri),14,Pale);
                string detail="近点 "+((s.Radius-s.Body.Radius)/1000).ToString("F1")+" km";
                if(i+1<r.Legs.Length)detail+=string.Format("    转向 {0:F1}°    出界修正 {1:F1} m/s",s.Turn,r.Corrections[i+1]);
                else detail+=r.Moons.Length>0?"    经 "+string.Join(" / ",Array.ConvertAll(r.Moons,m=>m.Body.Name+" "+((m.Radius-m.Body.Radius)/1000).ToString("F1")+" km")):"    进入目标圆轨道";
                Label(401,y+19,430,19,detail,13,Muted);
            }
        }
    }
}
