using System;
using QingLan.Transfers;
using UnityEngine;

namespace QingLan
{
    public sealed partial class FlightPanel
    {
        bool setupLanding;
        int landNorth,landEast;
        void OrbitalLandingKeys()
        {
            if(ModuleLandingKeys())return;
            Label(15,333,425,26,"任意倾角低圆轨道 · 先展开支架、启用发动机、关闭 RCS",13,Aqua);
            if(Key(15,365,426,34,"自主着陆 · 搜索落点并预览",true)){
                try{
                    StartPlan(Plans.Land(true));note="";
                }catch(Exception ex){note=ex.Message;}
            }
        }
        void LandingKeys()
        {
            if(!setupLanding){
                Label(15,333,425,26,"无大气末段 · 先消除大部分水平速度，展开支架",13,Aqua);
                if(Key(15,365,426,34,"设置附近着陆点",true))setupLanding=true;
                return;
            }
            Label(15,327,136,27,"北向 "+landNorth+" m",14,Pale);
            Label(219,327,135,27,"东向 "+landEast+" m",14,Pale);
            if(Key(134,327,35,26,"−"))landNorth=Math.Max(-1500,landNorth-25);
            if(Key(174,327,35,26,"+"))landNorth=Math.Min(1500,landNorth+25);
            if(Key(365,327,35,26,"−"))landEast=Math.Max(-1500,landEast-25);
            if(Key(405,327,35,26,"+"))landEast=Math.Min(1500,landEast+25);
            Label(15,357,426,25,"相对接管瞬间正下方，可偏移 28.3 m 选址。展开支架，关闭 RCS。",12,Amber);
            if(Key(15,389,316,32,"确认自动调姿、点火并降落",true)){
                try{
                    StartPlan(Plans.Land(false,landNorth,landEast));setupLanding=false;
                    landNorth=landEast=0;note="";
                }catch(Exception ex){note=ex.Message;}
            }
            if(Key(340,389,101,32,"取消")){setupLanding=false;landNorth=landEast=0;}
        }
    }
}
