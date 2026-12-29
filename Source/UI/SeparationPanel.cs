using System;
using System.Linq;
using System.Collections;
using UnityEngine;
using QingLan.Transfers;

namespace QingLan
{
    public sealed partial class FlightPanel
    {
        ModuleDockingNode pendingSplit;
        Vessel scannedVessel;
        ModuleDockingNode scannedPort;
        float scanAfter;
        int scanCount;
        double confirmUntil;

        bool ModuleLandingKeys()
        {

            if(scannedVessel!=ship||scanCount!=ship.parts.Count||Time.unscaledTime>=scanAfter){
                scannedPort=VesselAnalysis.Coupling(ship);
                scannedVessel=ship;scanCount=ship.parts.Count;scanAfter=Time.unscaledTime+.75f;
            }
            var port=scannedPort;
            if(port==null)return false;
            bool ask=port==pendingSplit&&Planetarium.GetUniversalTime()<confirmUntil;
            Label(15,333,425,26,"独立着陆舱 · 母船留轨。关闭发动机、SAS 和 RCS。",13,Aqua);
            if(Key(15,365,ask?316:426,34,ask?"确认解锁并切换至着陆器":"分离独立着陆器",true)){
                if(!ask){pendingSplit=port;confirmUntil=Planetarium.GetUniversalTime()+15;}
                else{
                    pendingSplit=null;
                    try{
                        if(Running||queue!=null||nodes.Owned)
                            throw new InvalidOperationException("请先结束其他任务");
                        StartPlan(Plans.Separate(port));
                    }catch(Exception ex){note=ex.Message;}
                }
            }
            if(ask&&Key(340,365,101,34,"取消"))pendingSplit=null;
            return true;
        }
    }
}
