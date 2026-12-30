using System;
using System.Linq;
using System.Collections.Generic;
namespace QingLan.Transfers
{
    internal static class Catalog
    {
#if !STATION_REPLAY
        internal static FlightStepCatalog Build(){
            var c=new FlightStepCatalog();
            c.Add<SeparationStep>("双舱分离");
            c.Add<WingStep>("飞翼控制");
            c.Add<PadStep>("通用发射");
            c.Add<CalibratedLaunchStep>("标定发射");
            c.Add<NodeStep>("节点机动");
            c.Add<TransferArcStep>("星际转移");
            c.Add<AeroStep>("大气捕获");
            c.Add<SatelliteStep>("卫星转移");
            c.Add<DescentStep>("自主着陆");
            c.Add<SurfaceReturnStep>("起飞与交会");
            c.Add<RcsApproachStep>("RCS 接近");
            c.Add<PortStep>("接口对接");
            c.Add<LegPlanningStep>("航段重算");
            c.Add<LegReviewStep>("航段验收");
            c.Add<StationFlightStep>("地面至轨道站");
            RegisterStation(c);
            return c;
        }
#endif
        internal static void RegisterStation(FlightStepCatalog c){
            c.Add<StationLiftStep>("空间站发射");
            c.Add<StationInterceptStep>("轨道面与相位");
            c.Add<StationContactStep>("端口软接触");
        }
    }
}
