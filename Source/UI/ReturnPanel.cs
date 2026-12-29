using System;
using UnityEngine;
using QingLan.Transfers;
namespace QingLan
{
    public sealed partial class FlightPanel
    {
        ReturnSurvey returning;
        bool returnAuto;
        void ReturnKeys(){
            Label(15,225,425,25,""+ship.mainBody.bodyName+" 地面 → 轨道飞船或空间站",16,Aqua);
            Label(15,262,425,26,"在地图指定绕行目标，确认对接口和六向 RCS。",14,Pale);
            Label(15,294,425,26,"启用同轴主机，油门归零，关闭 SAS 和 RCS。",14,Pale);
            Label(15,326,425,26,"检查起飞方向地形。返航期间不自动分级。",13,Amber);
            if(Key(15,364,426,35,"搜索发射与交会窗口",true)){
                try{
                    if(Running||nodes.Owned)
                        throw new InvalidOperationException("请先退出其他控制并清除机动节点");
                    returning=new ReturnSurvey(ship);returnAuto=false;note="";
                }catch(Exception e){note=e.Message;}
            }
        }
        void DrawReturn(){
            var p=returning;
            var now=Planetarium.GetUniversalTime();
            Label(15,55,425,30,ship.mainBody.bodyName+" 返航   /   确认窗口",16,Aqua);
            Label(15,97,425,25,"目标   "+(p.Mother==null?"母船":p.Mother.vesselName),14,Pale);
            Label(15,132,425,25,"距发射 "+Interval(p.LaunchUT-now)+"   距匹配 "+Interval(p.MeetUT-now),15,Aqua);
            Label(15,167,425,25,string.Format("主发动机预计 {0:F1}    起飞可用 {1:F1} m/s",p.Plan.Cost,p.Budget),14,Pale);
                Label(15,247,425,25,"预计飞行 "+Interval(p.Plan.Duration)+"，先到目标下方 "+p.Plan.StandOff.ToString("F0")+" m。",14,Pale);
                Label(15,284,425,25,"确认后将自动加速等候、起飞、交会并开启 RCS。",13,Amber);
                Label(15,316,425,25,"中止时油门归零。离地后需立即检查地形与近点。",13,Amber);
                if(Key(15,360,426,35,returnAuto?"最后 8 m · 自动对接":"最后 8 m · 等待确认"))returnAuto=!returnAuto;
                if(Key(15,404,426,34,p.Cooperate?"双船协同 · 母船先转向，不满足则单船":"单船接近 · 母船不主动转向",p.Cooperate))p.Cooperate=!p.Cooperate;
                if(Key(15,517,122,39,"取消")){returning=null;return;}
                if(Key(147,517,294,39,returnAuto?"确认起飞并自动对接":"确认起飞并交会",true)){
                    try{StartPlan(Plans.Return(p,returnAuto));returning=null;}
                    catch(Exception ex){returning=null;note=ex.Message;}
                }
        }
    }
}
