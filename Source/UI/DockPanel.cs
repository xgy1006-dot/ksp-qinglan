using System;
using UnityEngine;
using QingLan.Transfers;
namespace QingLan
{
    public sealed partial class FlightPanel
    {
        ITargetable pendingDock;
        Vessel partnerFor;
        void PartnerKey(Vessel target,float x,float y,float width){
            bool chosen=target!=null&&partnerFor==target;
            if(Key(x,y,width,32,chosen?"双船协同":"单船接近",chosen)){
                partnerFor=chosen?null:target;
                pendingDock=null;
            }
        }
        void DockKeys(ITargetable target)
        {
            bool ask=ReferenceEquals(pendingDock,target);
            if(!ask)PartnerKey(target.GetVessel(),15,326,124);
            Label(ask?15:146,330,ask?425:295,26,partnerFor==target.GetVessel()?"目标接口先转向，条件不足改为单船":"多接口时请先指定双方接口",13,Aqua);
            if(Key(15,365,316,34,ask?"确认开启 RCS 并接近至 8 m":"近距离对接 · 先在 8 m 停住",true)){
                if(!ask)pendingDock=target;
                else{
                    pendingDock=null;
                    try{
                        StartPlan(Plans.Dock(target.GetVessel(),partnerFor==target.GetVessel()));
                        partnerFor=null;note="";
                    }catch(Exception ex){note=ex.Message;}
                }
            }
            if(ask&&Key(340,365,98,34,"取消"))pendingDock=null;
        }
    }
}
