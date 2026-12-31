using System;
using System.Collections.Generic;
using QingLan.Transfers;
using UnityEngine;

namespace QingLan
{
    public sealed partial class FlightPanel
    {
        bool transferOpen,useTarget;
        NavRecord pendingResume;
        PadSurvey padPreview;
        int padKm=90;
        bool padConfirm;
        Vessel padStation;
        double PadDelay(Vessel target){
            if(target==null||target.mainBody!=ship.mainBody||target.situation!=Vessel.Situations.ORBITING||
                target.orbit.eccentricity>.002||target.orbit.inclination>1||target.orbit.PeA<80000)
                throw new InvalidOperationException("发射窗口需要同天体顺行近赤道圆轨目标");
            double now=Planetarium.GetUniversalTime();
            var pos=(ship.GetWorldPos3D()-ship.mainBody.position).xzy;
            var goal=Search.At(target.orbit,now);
            return AscentMath.StationDelay(padPreview.Plan,Math.Atan2(pos.y,pos.x),
                Math.Atan2(goal.R.Y,goal.R.X),target.orbit.semiMajorAxis,240);
        }
        int heightKm=100,increment=10,lead=180,turns=1,horizon;
        Rect transferRect=new Rect(22,76,456,590);
        Search search;
        IEnumerator<int> task;
        NodeSet nodes=new NodeSet();
        Plan selected;
        string note="",burnHint="";
        static bool AltHeld(){return Input.GetKey(KeyCode.LeftAlt)||Input.GetKey(KeyCode.RightAlt);}
        void ClearPlans(string why)
        {
            if(task!=null)task.Dispose();
            task=null;search=null;selected=null;note=why;burnHint="";
        }
        void ResetTransfers()
        {
            showAnalysis=false;analysis=null;analysisDue=0;
            returning=null;dockMode=0;
            pendingSplit=null;scannedVessel=null;scannedPort=null;scanAfter=0;
            queue=null;
            ResetEntry();pendingResume=null;padPreview=null;padConfirm=false;
            setupLanding=false;landNorth=landEast=0;
            pendingDock=null;partnerFor=null;
            ResetAssist();assistOpen=false;transferOpen=false;ClearPlans("");nodes=new NodeSet();
        }
        void PlanTransfer()
        {
            ClearPlans("");
            dockMode=0;
            try{
                ITargetable t=useTarget?FlightGlobals.fetch.VesselTarget:null;
                if(useTarget && t==null){note="请先在地图中选择目标";return;}
                search=new Search(ship,t,heightKm,lead,turns,horizon);
                task=search.Run().GetEnumerator();
            }catch(Exception e){ClearPlans(e.Message);}
        }
        void Choose(Plan p)
        {
            selected=p;note="";burnHint="";
            if(EstimateOnly())return;
            if(ship.patchedConicSolver!=null && ship.patchedConicSolver.maneuverNodes.Count>0)
                note="预览按当前轨道计算，不含已有节点";
            try{
                p.Refresh();
                burnHint=Telemetry.Preview(ship,p);
            }catch(Exception e){burnHint="手动执行 · "+e.Message;}
        }
        bool EstimateOnly(){return search.Kind==Mode.Window&&!selected.Patched;}
        void UpdateTransfers()
        {
            if(queue!=null||returning!=null)return;
            if(pendingDock!=null&&!ReferenceEquals(FlightGlobals.fetch.VesselTarget,pendingDock))pendingDock=null;
            PollAssist();
            if(search==null||FlightDriver.Pause)return;
            try{
                if(!search.Current(ship,FlightGlobals.fetch.VesselTarget)){
                    ClearPlans("目标或轨道已改变，请重新计算");return;
                }
                if(task==null)return;
                var watch=System.Diagnostics.Stopwatch.StartNew();
                do{
                    if(!task.MoveNext()){
                        task.Dispose();task=null;
                        if(search.Options.Count==0)note="未找到可行方案，调整高度、搜索时间或圈数";
                        else Choose(search.Options.Find(p=>search.Kind!=Mode.Window||p.Patched)??search.Options[0]);
                        break;
                    }
                }while(watch.Elapsed.TotalMilliseconds<2.5);
            }catch(Exception e){ClearPlans("计算中止  "+e.Message);}
        }
        static string Interval(double seconds)
        {
            if(seconds<0)return "已过期";
            long t=(long)seconds;
            if(t>=21600)return (t/21600)+"天 "+(t/3600%6)+"时 "+(t/60%60)+"分";
            return (t>=3600?t/3600+"时 ":"")+(t/60%60)+"分 "+(t%60)+"秒";
        }
        void DrawTransfers()
        {
            if(!transferOpen){
                if(runtime){
                    InitGui();
                    if(Launcher(176,240,"青岚 · "+Snapshot.Status,Running))transferOpen=true;
                }else if(MapView.MapIsEnabled||!InAir(ship)){
                    InitGui();
                    if(Launcher(176,181,InAir(ship)?"青岚转移   Alt+F8":"青岚 · 发射与转移  F8"))transferOpen=true;
                }
                return;
            }
            InitGui();
            if(assistOpen&&!runtime){DrawAssist();return;}

            transferRect=layout.Place(transferRect,previousTransfer,456,590);
            previousTransfer=layout.Area;
            transferRect=GUI.Window(GetInstanceID()^0x514c54,transferRect,TransferWindow,"",GUIStyle.none);
        }
        void TransferWindow(int id)
        {
            Box(0,0,456,590,Navy);Box(0,0,456,3,Aqua);
            Label(15,6,245,30,showAnalysis?"青岚   /   航天器分析":"青岚   /   轨道转移      "+ship.mainBody.bodyName,16,Pale);
            if(Key(375,8,66,25,"收起"))transferOpen=false;
            if(runtime){DrawRuntime(Snapshot);GUI.DragWindow(layout.Pixels(0,0,365,37));return;}
            if(queue!=null){MissionWindow();GUI.DragWindow(layout.Pixels(0,0,365,37));return;}

            if(returning!=null){DrawReturn();GUI.DragWindow(layout.Pixels(0,0,365,37));return;}
            if(entryBody!=null){DrawEntry();GUI.DragWindow(layout.Pixels(0,0,365,37));return;}
            if(Key(265,8,102,25,showAnalysis?"任务页":"航天器分析",showAnalysis)){
                showAnalysis=!showAnalysis;analysisDue=0;analysisPage=0;
            }
            if(showAnalysis){DrawAnalysis();GUI.DragWindow(layout.Pixels(0,0,260,37));return;}
            if(Key(15,43,84,29,"变轨圆化",!useTarget)&&useTarget){useTarget=false;ClearPlans("");}
            if(Key(104,43,86,29,"目标转移",useTarget)&&!useTarget){useTarget=true;ClearPlans("");}
            if(Key(195,43,85,29,"引力弹射")){ClearPlans("");assistOpen=true;return;}
            if(Key(285,43,156,29,task==null?"计算方案":"取消   "+search.Progress.ToString("P0"),true)){
                if(task==null)PlanTransfer();else ClearPlans("计算已取消");
            }
            ITargetable target=useTarget?FlightGlobals.fetch.VesselTarget:null;
            bool follow=target!=null && !(target is CelestialBody);
            string desc=search!=null?search.ModeName+"    "+search.TargetName:
                !useTarget?"从当前轨道转入指定高度的圆轨道":
                target==null?"在地图中将飞船、卫星或行星设为目标":target.GetName();
            Label(15,77,425,24,desc,14,Aqua);
            if(follow)Label(15,103,426,28,"伴飞等待点   ·   沿目标轨道落后约 1 km",14,Pale);
            else{
                Label(15,103,176,28,(useTarget?"捕获高度   ":"目标高度   ")+heightKm+" km",14,Pale);
                if(Key(195,103,68,28,"−")){heightKm=Math.Max(1,heightKm-increment);ClearPlans("");}
                if(Key(269,103,98,28,"步长 "+increment))increment=increment>=10000?1:increment*10;
                if(Key(373,103,68,28,"+")){heightKm=Math.Min(100000000,heightKm+increment);ClearPlans("");}
            }
            Label(15,138,162,28,"至少提前   "+lead+" s",14,Pale);
            if(Key(181,138,58,28,"−30")){lead=Math.Max(30,lead-30);ClearPlans("");}
            if(Key(245,138,58,28,"+30")){lead+=30;ClearPlans("");}
            if(Key(309,138,64,28,"+300")){lead+=300;ClearPlans("");}
            if(Key(379,138,62,28,"默认")){lead=180;ClearPlans("");}
            if(useTarget){
                if(Key(15,173,210,28,"出发窗口   "+(horizon==0?"自动":horizon+" 个出发周期"))){
                    horizon=horizon==0?1:horizon==1?3:horizon==3?12:0;ClearPlans("");
                }
                if(Key(231,173,210,28,"最多额外绕行   "+turns+" 圈")){
                    turns=(turns+1)%3;ClearPlans("");
                }
            }else Label(15,173,429,28,"比较指定时刻和近、远地点出发的两次点火",13,Muted);
            Box(15,212,426,1,Surface);
            if(task!=null){
                Label(15,232,426,28,"正在搜索   "+search.Tested+" 条转移弧",15,Pale);
                Box(15,270,426,4,Surface);Box(15,270,(float)(426*search.Progress),4,Aqua);
            }else if(selected!=null)DrawOptions();
            else{
                if(ship.Landed&&!ship.mainBody.atmosphere)ReturnKeys();
                else if(PadSurvey.AtPad(ship))PadControls();
                else {
                var c=NavigationLog.Find(ship);
                var targetPort=FlightGlobals.fetch.VesselTarget;
                var other=targetPort==null?null:targetPort.GetVessel();
                if(!useTarget||other==null||other==ship||other.mainBody!=ship.mainBody){
                    Label(15,235,425,28,"选好参数，点击右上角「计算方案」。",15,Pale);
                    Label(15,268,425,25,"预览不改动轨道。创建节点前请切回 1 倍速。",14,Muted);
                    Label(15,297,425,25,"也可先建原版节点，再点下方执行首节点。",14,Muted);
                }
                if(useTarget&&other!=null&&other!=ship&&other.mainBody==ship.mainBody){
                    Label(15,232,425,28,"太空交会    "+other.vesselName,15,Aqua);
                    Label(15,266,425,24,"远程请点「计算方案」，选定方案后可接续对接。",13,Pale);
                    Label(15,295,425,24,"相距 2 至 1500 m 且速度已匹配，可直接对接。",13,Pale);
                    if(other.loaded)DockKeys(targetPort);
                }else if(!useTarget&&CanPreviewEntry()){
                    if(Key(15,365,426,34,"大气辅助捕获 · 预报与备选近点",true))EstimateEntry();
                }else if(!useTarget&&FlightLimits.Airless(ship)&&ship.radarAltitude<6000)LandingKeys();
                else if(!useTarget&&FlightLimits.Supported(ship)&&ship.altitude>=9000&&ship.orbit.eccentricity<.01)
                    OrbitalLandingKeys();
                else if(targetPort is ModuleDockingNode)DockKeys(targetPort);
                else if(c!=null&&Planetarium.GetUniversalTime()+5<c.Wake){
                    Label(15,333,425,26,(c.Route.CaptureAp>0?"椭圆断点   ":"断点   ")+c.Route.Route,13,Aqua);
                    bool ask=pendingResume==c;
                    if(Key(15,364,315,34,ask?"确认接管并续飞 · 自动加速及点火":"继续滑行任务 · "+c.Body,true)){
                        if(ask){
                            pendingResume=null;
                            try{
                            StartPlan(new FlightPlan("断点续飞",new StepSpec("星际转移",c)));
                            }catch(Exception e){note=e.Message;}
                        }else pendingResume=c;
                    }
                    if(ask&&Key(340,364,96,34,"取消"))pendingResume=null;
                }
                }
            }
            Label(15,432,427,26,note==""?"预览按瞬时点火估算   ·   执行时补偿燃烧时间":note,13,note==""?Muted:Amber);
            if(nodes.Owned){
                if(Key(15,464,190,31,"撤销本次未修改节点")){
                    try{note="已移除 "+nodes.Undo()+" 个节点，已修改的节点会保留";}
                    catch(Exception e){note=e.Message;}
                }
            }else if(task==null&&Key(15,464,190,31,"多阶段任务")){
                try{EditMission();}catch(Exception ex){note=ex.Message;}
                return;
            }
            bool splitCoast=selected!=null && selected.Leg.Turns>0 && search.Body!=null;
            if(selected!=null && !nodes.Owned && !EstimateOnly() &&
                Key(223,464,218,31,splitCoast?"建双节点＋必要的零推力点":"校验并创建双节点",true)){
                try{
                    nodes.Create(search,selected);
                    note=(nodes.Markers>0?"另建 "+nodes.Markers+" 个零推力点，无需点火   ·   ":"已建双节点   ·   ")+(search.Body!=null?"高度差 ":"终点偏差 ")+nodes.Error.ToString("F2")+" m   ·   制动 "+nodes.SecondDV.ToString("F1")+" m/s";
                }catch(Exception e){note=e.Message;}
            }
            ExecutionKeys();
            GUI.DragWindow(layout.Pixels(0,0,260,37));
        }
        void PadControls()
        {
            Label(15,221,225,27,"通用发射   停泊 "+padKm+" km",15,Aqua);
            if(Key(233,221,72,27,"−10")){padKm=Math.Max(80,padKm-10);padPreview=null;}
            if(Key(312,221,72,27,"+10")){padKm=Math.Min(160,padKm+10);padPreview=null;}
            if(Key(386,221,65,27,"常规")){
                padPreview=null;padConfirm=false;padStation=null;
                try{padPreview=new PadSurvey(ship,padKm*1000.0);note="向东发射 · 含自动分级 · X 中止";}
                catch(Exception e){note=e.Message;}
            }
            if(Key(15,256,171,30,"优化上升 · 向东",true)){
                padPreview=null;padConfirm=false;padStation=null;
                try{padPreview=new PadSurvey(ship,padKm*1000.0,true);note="优化预估 · 阻力损失 "+padPreview.Forecast.Drag.ToString("F0")+" m/s · X 中止";}
                catch(Exception e){note=e.Message;}
            }
            if(padPreview==null){Label(15,306,425,25,"分析不会点火。支持赤道发射台串联液体火箭。",14,Muted);return;}
            var stack=padPreview.Stack;
            var a=padPreview.Plan;var s=stack.Stages[0];
            Label(15,298,425,24,string.Format("起飞 {0:F2} t    推重比 {1:F2}    可识别 {2} 级",s.Start,s.TWR,stack.Stages.Count),14,Pale);
            Label(15,325,425,24,string.Format("预计 {0:F0} m/s    峰值动压 {1:F1} kPa",a.DV,a.PeakQ),14,Pale);
            Label(15,352,425,24,string.Format("转弯 {0:F0} m/s     第 {1} 级圆化     预计用时 {2}",a.Turn,a.Final+1,Interval(a.Optimized?padPreview.Forecast.Time:a.AscentTime)),14,Pale);
            var aim=FlightGlobals.fetch.VesselTarget;
            var station=aim==null?null:aim.GetVessel();
            if(padStation!=null&&station!=padStation){padStation=null;padConfirm=false;}
            if(station!=null&&station!=ship){
                if(Key(15,381,426,31,padStation==null?"选择交会窗口 · "+station.vesselName:"取消窗口 · 改为立即发射")){
                    padConfirm=false;
                    try{if(padStation==null){PadDelay(station);padStation=station;}else padStation=null;}
                    catch(Exception e){note=e.Message;}
                }
                if(padStation!=null){
                    try{note="距起飞 "+Interval(PadDelay(station))+" · 入轨后按实测重算，另行确认变轨";}
                    catch(Exception e){padStation=null;padConfirm=false;note=e.Message;}
                }
            }else Label(15,381,425,26,padConfirm?"确认后将自动点火、分级并圆化。":"按当前级保留载荷。未验证偏心、助推和并联供油。",13,Amber);
            if(Key(198,256,241,30,padConfirm?(padStation==null?"确认接管 · 5 秒后点火":"确认按窗口发射"):(a.Optimized?"优化发射至停泊轨道":"自动发射至停泊轨道"),true)){
                if(padConfirm){
                    padConfirm=false;
                    try{
                        afterLaunch=padStation;
                        StartPlan(new FlightPlan("发射入轨",Plans.Pad(padPreview,padStation==null?5:PadDelay(padStation),padStation==null?1:12)));
                        padPreview=null;padStation=null;
                    }catch(Exception e){note=e.Message;}
                }else padConfirm=true;
            }
            if(padConfirm&&Key(343,409,95,22,"取消"))padConfirm=false;
        }
        void DrawOptions()
        {
            for(int i=0;i<search.Options.Count;i++){
                Plan row=search.Options[i];
                bool estimate=search.Kind==Mode.Window&&!row.Patched;
                if(Key(15+144*i,223,138,30,(estimate?"估算":row.Label)+"  "+row.Total.ToString("F0"),selected==row))
                    Choose(row);
            }
            Plan p=selected;p.Refresh();
            double wait=p.Depart-Planetarium.GetUniversalTime();
            Label(15,256,425,27,search.Kind==Mode.Vessel?
                string.Format("主机 {0:F2} m/s    RCS 接近估算 {1:F1} m/s",p.Total,p.RcsDelta):
                string.Format("Δv   {0:F1} m/s     离轨 {1:F1}   +   制动 {2:F1}",p.Total,p.First,p.Second),16,Pale);
            Label(15,285,426,24,"出发   "+KSPUtil.PrintDateCompact(p.Depart,true,true)+"     剩余 "+Interval(wait),13,wait>20?Pale:Amber);
            Label(15,311,426,24,"到达   "+KSPUtil.PrintDateCompact(p.Arrival,true,true)+"     航程 "+Interval(p.Arrival-p.Depart),13,Pale);
            if(EstimateOnly()){
                Label(15,343,426,28,"仅窗口估算   ·   未收敛到停泊轨道，禁止写入节点",14,Amber);
                Label(15,372,426,28,"估算假定圆形停泊轨道，可换方案或调整出发窗口。",13,Muted);
                return;
            }
            Vector3d axis=NodeSet.Axes(ship.orbit,p.Initial,p.Burn);
            Label(15,340,426,24,string.Format("首段   径向 {0:F1}     法向 {1:F1}     顺行 {2:F1}   m/s",axis.x,axis.y,axis.z),13,Aqua);
            string detail=search.Body!=null?"捕获高度 "+((p.Pe-search.Body.Radius)/1000).ToString("F2")+" km":
                "最低海拔 "+((p.MinRadius-search.Centre.Radius)/1000).ToString("F1")+" km";
            if(search.Kind==Mode.Vessel)detail=(p.Offset<0?"前方":"后方")+"交接 "+p.Gap.ToString("F0")+" m    "+(p.RcsSeconds>0?
                "RCS 机动估计 "+p.RcsSeconds.ToString("F0")+" s":"缺少六向 RCS");
            if(search.Kind!=Mode.Radius)detail+="    "+(p.Leg.Long?"长弧":"短弧")+"   +"+p.Leg.Turns+" 圈";
            Label(15,367,426,24,detail,13,Muted);
            if(search.Kind==Mode.Vessel){
                if(search.RcsAccel>=.015&&Key(15,393,288,32,new[]{"抵达后 · 只伴飞","关主机 · 接近至 8 m","关主机 · 自动对接"}[dockMode],dockMode>0))
                    dockMode=(dockMode+1)%3;
                if(search.RcsAccel>=.015&&dockMode>0)PartnerKey(search.Destination,311,393,130);
            }else Label(15,394,426,24,burnHint+"   ·   未核算燃料",13,Muted);
        }
    }
}
