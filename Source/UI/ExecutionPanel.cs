using System;
using QingLan.Transfers;
using UnityEngine;

namespace QingLan
{
    public sealed partial class FlightPanel
    {
        int dockMode;
        bool warpCoast;
        void ExecutionKeys()
        {
            Box(15,504,426,1,Surface);
            if(Key(15,516,146,31,warpCoast?"滑行加速 · 开":"滑行加速 · 关",warpCoast))warpCoast=!warpCoast;
            bool ready=ship.patchedConicSolver!=null&&ship.patchedConicSolver.maneuverNodes.Count>0;
            string action=nodes.Owned?"执行全程 · "+nodes.Mission.TargetName+" "+nodes.Preview.Label:"执行原版首节点";
            if(nodes.Owned && (search!=nodes.Mission || selected!=nodes.Preview)){
                action="已有节点 · 请先撤销或切回原方案";
                ready=false;
            }
            if(ready && task==null && Key(169,516,272,31,action,true)){
                try{
                    StartPlan(Plans.Nodes(nodes.Owned?nodes:null,warpCoast,dockMode,partnerFor));
                    partnerFor=null;
                    note="";
                }catch(Exception ex){note=ex.Message;}
            }
            if(!ready)Label(173,516,265,31,nodes.Owned?action:"创建节点后可用自动执行",14,Muted);
            Label(15,553,428,27,nodes.Owned?"首次点火将移除本组节点  ·  不自动分级  ·  X 中止":
                "启用发动机，油门归零，关闭 RCS  ·  X 中止",13,Amber);
        }
    }
}
