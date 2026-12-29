using System;
using System.Linq;
using QingLan.Transfers;
using UnityEngine;
namespace QingLan
{
    public sealed partial class FlightPanel
    {
        MissionDraft queue;
        bool queueConfirm;
        int moonChoice,orbitKm,orbitStep=10;
        string queueIssue="";
        static int LowOrbit(CelestialBody b)
        {
            switch(b.bodyName){
                case "Mun":return 20;case "Minmus":return 12;case "Vall":return 25;case "Tylo":return 30;
                default:return (int)Math.Ceiling(Math.Max(30,b.atmosphereDepth/1000+20));
            }
        }
        void EditMission(Tour t=null,double launch=0,MoonOrder order=null)
        {
            if(Running||nodes.Owned)
                throw new InvalidOperationException("请先结束其他控制并处理机动节点");
            var draft=new MissionDraft(ship,t,launch,order);
            ClearPlans("");queue=draft;
            queueConfirm=false;moonChoice=0;queueIssue="";
            orbitKm=LowOrbit(FlightGlobals.Bodies.First(b=>b.bodyName==draft.Book.End));
            if(t!=null||order!=null){ResetAssist();assistOpen=false;}
        }
        void MissionWindow()
        {
            var f=queue;var b=f.Book;
            bool edit=!b.Running&&!b.Closed;
            Label(15,46,425,30,"多阶段任务    "+(edit?"编辑队列":b.Complete?"已完成":b.Closed?"已停止":"正在执行"),17,Aqua);
            for(int i=0;i<b.Count;i++){
                bool live=i==b.Index&&b.Running;
                Label(15,84+i*28,424,26,(live?"▶ ":"    ")+(i+1)+"   "+b[i].Label+
                    (i<b.Index?"    "+f.Costs[i].ToString("F1")+" m/s":""),14,live?Aqua:i<b.Index?Muted:Pale);
            }
            if(b.Count==0)Label(15,95,425,25,"从 "+b.End+" 当前轨道开始，逐段加入任务。",14,Muted);
            Box(15,257,426,1,Surface);
            var end=FlightGlobals.Bodies.First(x=>x.bodyName==b.End);
            try{
                if(!queueConfirm){
                    if(b.CanEdit){
                        Label(15,269,161,28,"目标海拔 "+orbitKm+" km",14,Pale);
                        if(Key(180,269,52,28,"−"))orbitKm=Math.Max(10,orbitKm-orbitStep);
                        if(Key(237,269,133,28,"步长 "+orbitStep))orbitStep=orbitStep==1000?1:orbitStep*10;
                        if(Key(375,269,66,28,"+"))orbitKm=Math.Min(1000000,orbitKm+orbitStep);
                        var children=FlightGlobals.Bodies.Where(x=>x!=end&&x.orbit!=null&&x.orbit.referenceBody==end)
                            .OrderBy(x=>x.orbit.semiMajorAxis).ToArray();
                        if(children.Length>0){
                            var moon=children[moonChoice%children.Length];
                            if(Key(15,305,176,30,"卫星  "+moon.bodyName+"  ›")){
                                moonChoice=(moonChoice+1)%children.Length;orbitKm=LowOrbit(children[moonChoice]);
                            }
                            if(Key(197,305,244,30,"加入该卫星转移与捕获")){
                                CheckHeight(moon,orbitKm);b.Add(Job.Moon,moon.bodyName,orbitKm*1000.0);
                                moonChoice=0;queueIssue="";return;
                            }
                        }
                        if(Key(15,341,176,30,"加入本地圆化")){
                            CheckHeight(end,orbitKm);b.Add(Job.Orbit,b.End,orbitKm*1000.0);queueIssue="";return;
                        }
                        if(MissionBook.LandingReserve(b.End)>0&&Key(197,341,244,30,"加入自主着陆")){
                            double pe=b.Count==0?ship.orbit.PeA:b[b.Count-1].Pe;
                            double ap=b.Count==0?ship.orbit.ApA:b[b.Count-1].Ap;
                            if(pe<10000||ap>(end.bodyName=="Vall"?101000:80000)||ap>=end.Radius*.5||ap-pe>=300)
                                throw new InvalidOperationException("请先加入低圆轨道，建议 "+LowOrbit(end)+" km");
                            b.Add(Job.Land,b.End);queueIssue="";return;
                        }
                        if(f.Rendezvous!=null&&f.Rendezvous.mainBody==end&&Key(15,377,426,28,"加入伴飞 · "+f.Rendezvous.vesselName)){
                            b.Add(Job.Meet,b.End);queueIssue="";return;
                        }
                    }else Label(15,305,425,30,"已设置终点或达到六段上限。",15,Muted);
                    if(f.Order!=null)Label(15,415,136,30,"按所选卫星方案",13,Aqua);
                    else if(Key(15,415,131,30,f.Fast?"优先短时间":"优先省燃料"))f.Fast=!f.Fast;
                    if(Key(151,415,145,30,f.Warp?"转移加速 · 开":"转移加速 · 关"))f.Warp=!f.Warp;
                    if(b.Count>0&&b[b.Count-1].Kind!=Job.Launch&&b[b.Count-1].Kind!=Job.Tour&&b[b.Count-1].Kind!=Job.Joint&&Key(301,415,140,30,"撤销末段")){
                        b.Undo();moonChoice=0;queueIssue="";return;
                    }
                }else{
                    Label(15,271,425,26,f.Order!=null?"联合飞控将自动点火、转移和捕获，X 停止。":"将自动建节点、点火和切换目标。仅发射段可自动分级。",13,Amber);
                    Label(15,304,425,26,"队列仅本次飞行有效，切船或读档后不会自动续飞。",13,Amber);
                    Label(15,339,425,26,"后续段根据实际轨道重算，燃料不足或校验失败会停止。",13,Pale);
                    if(f.Order!=null){
                        var o=f.Order;
                        Label(15,371,425,25,string.Format("{0} · {1} · 预计 {2:F1} m/s",o.Choice.Start.Label,o.Choice.Kind,o.Choice.Total),14,Aqua);
                        Label(15,402,425,25,o.Air?"允许一次气捕，抬轨后重算。请先评估热风险。":"按实测轨道重算，允许改选可行的调相窗口。",13,Amber);
                    }else if(f.OriginalStack)Label(15,378,425,25,"原装 QL-J5 无专用船尾防热盾，保留动力捕获。",13,Amber);
                    else if(f.NextAero(-1)>=0){
                        string choice=f.AeroIndex<0?"大气捕获 · 关  ›":"尝试大气捕获 · "+(f.AeroIndex+1)+" "+b[f.AeroIndex].To+"  ›";
                        if(Key(15,372,246,31,choice)){f.AeroIndex=f.NextAero(f.AeroIndex);f.AeroValue=0;queueIssue="";}
                        if(f.AeroIndex>=0&&f.J5A){
                            if(Key(267,372,174,31,"最多穿越 "+f.Passes+" 次  ›"))f.Passes=f.Passes==1?3:f.Passes==3?5:1;
                            Label(15,408,425,24,"QL-J5A · 船头迎风 · 自动展开前盾，保留至圆化后。",13,Aqua);
                        }else if(f.AeroIndex>=0){
                            if(Key(267,372,174,31,f.ByArea?"按有效面积 m²  ›":"按 β kg/m²  ›")){
                                f.ByArea=!f.ByArea;f.AeroValue=0;
                            }
                            int step=f.ByArea?1:25;
                            if(Key(15,407,60,26,"−"+(10*step)))f.AeroValue-=10*step;
                            if(Key(80,407,60,26,"−"+step))f.AeroValue-=step;
                            if(Key(316,407,60,26,"+"+step))f.AeroValue+=step;
                            if(Key(381,407,60,26,"+"+(10*step)))f.AeroValue+=10*step;
                            f.AeroValue=Math.Max(0,Math.Min(f.ByArea?1000:20000,f.AeroValue));
                            Label(145,407,170,26,f.AeroValue==0?"请设定参数":(f.ByArea?"CdA  ":"β  ")+f.AeroValue+(f.ByArea?" m²":" kg/m²"),14,Aqua);
                            if(f.AeroValue>0)queueIssue="";
                        }else Label(15,408,425,24,"默认动力制动，可选择一段尝试大气捕获并圆化。",13,Muted);
                    }else Label(15,378,425,25,"本任务没有适用大气捕获的圆轨道到达段。",13,Muted);
                    Label(15,433,425,24,"关闭 RCS，归零油门。着陆须预展支架。X 停止。",13,Pale);
                }
                Label(15,459,426,27,queueIssue!=""?queueIssue:f.AeroIndex>=0&&f.J5A?"实验 · ±30% 阻力预检，尚未验证热安全和姿态稳定。":f.AeroIndex>=0?"实验 · 需船尾防热，未验证热安全。预检失败用动力。":"各段单独核验燃料 · 未计全程保证余量",13,Amber);
                if(Key(15,519,143,37,queueConfirm?"返回编辑":"退出队列")){
                    if(queueConfirm){queueConfirm=false;f.AeroIndex=-1;}else queue=null;
                    return;
                }
                if(b.Count>0&&Key(167,519,274,37,queueConfirm?"确认接管并执行队列":"检查任务",true)){
                    if(queueConfirm){
                        if(f.AeroIndex>=0&&!f.J5A&&f.AeroValue<=0){queueIssue="请按入气构型填写有效阻力面积或弹道系数。";return;}
                    queueConfirm=false;StartPlan(f.Build());queue=null;
                    }
                    else{queueIssue="";queueConfirm=true;}
                }
            }catch(Exception ex){queueIssue=ex.Message;queueConfirm=false;f.AeroIndex=-1;}
        }
        static void CheckHeight(CelestialBody b,int km)
        {
            if(km*1000.0+b.Radius<Search.SafeRadius(b)||km*1000.0+b.Radius>=b.sphereOfInfluence*.75)
                throw new InvalidOperationException("目标轨道高度不在可用范围");
        }
    }
}
