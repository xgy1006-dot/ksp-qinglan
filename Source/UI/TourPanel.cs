using System;
using QingLan.Transfers;
using UnityEngine;

namespace QingLan
{
    public sealed partial class FlightPanel
    {
        DeparturePlan preview;
        bool confirmed;
        int captureChoice;
        string tourNote="";
        void TourKeys()
        {
            if(shown==null){Label(16,584,816,27,"从赤道圆轨道起算，未计上升与余量。通用发射限已识别的串联液体火箭。",14,Amber);return;}
            bool surface=ship.LandedOrSplashed||ship.situation==Vessel.Situations.PRELAUNCH;
            if(preview==null){
                Label(16,583,810,29,"离轨预检未通过 · "+tourNote+"，请换窗口或检查上面级",14,Amber);return;
            }
            string warning=string.Format("离轨 {0} 段   首次点火提前约 {1:F0} s   预计 {2:F1} m/s   X 停止",
                preview.Count,-preview.Burns[0].Start,preview.Cost);
            if(confirmed){
                Tour selectedRoute=shown;
                var final=shown.Stops[shown.Stops.Length-1];
                if(final.Body.Name=="Jool"){
                    int gap=new[]{0,500,1500,3500}[captureChoice];
                    if(Key(16,583,163,30,gap==0?"终点 · 圆轨道":"椭圆 · 留 "+gap+" km")){
                        captureChoice=(captureChoice+1)%4;return;
                    }
                    try{
                        if(gap>0){
                            CelestialBody planet=FlightGlobals.Bodies.Find(b=>b.bodyName=="Jool");
                            selectedRoute=shown.Elliptical(FlightLimits.InnerEdge(planet)-gap*1000);
                        }
                        double ap=gap==0?final.Radius:selectedRoute.CaptureAp;
                        Label(188,583,318,29,string.Format("远点 {0:F0} km   总计约 {1:F1} m/s",
                            (ap-final.Body.Radius)/1000,selectedRoute.Total),14,Aqua);
                    }catch(Exception ex){confirmed=false;tourNote=ex.Message;return;}
                }else Label(16,583,488,29,"检查燃料和意外遭遇风险，确认后将接管飞船。",14,Amber);
                if(Key(510,583,65,30,"取消"))confirmed=false;
                if(Key(580,583,108,30,"加入队列")){
                    try{
                        double ut=shown.Launch(site,rotation,worker.Home.Epoch,Math.Sqrt(worker.Home.Mu/Math.Pow(worker.Park,3)),StackProfile.Fits(ship));
                        EditMission(selectedRoute,ut);
                    }catch(Exception ex){confirmed=false;tourNote=ex.Message;}
                    return;
                }
                if(Key(693,583,141,30,surface?"确认发射":"立即执行",true)){
                    confirmed=false;
                    try{
                        double launch=shown.Launch(site,rotation,worker.Home.Epoch,Math.Sqrt(worker.Home.Mu/Math.Pow(worker.Park,3)),StackProfile.Fits(ship));
                    StartPlan(new FlightPlan("星际转移",Plans.TourSteps(ship,selectedRoute,launch)));                        tourNote="";
                    }catch(Exception ex){tourNote=ex.Message;}
                }
            }else{
                Label(16,583,608,29,tourNote!=""?tourNote:warning,14,Amber);
                if(Key(633,583,201,30,surface?"自动发射与转移":"执行所选路线",true)){confirmed=true;captureChoice=0;tourNote="";}
            }
        }
    }
}
