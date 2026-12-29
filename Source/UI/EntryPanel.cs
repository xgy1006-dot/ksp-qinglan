using System;
using QingLan.Transfers;
using UnityEngine;

namespace QingLan
{
    public sealed partial class FlightPanel
    {
        CelestialBody entryBody;
        EntryPlan prediction,secondary;
        EntryPass currentPath;
        int ballistic=350,apFactor=2,aboveAirKm=50;
        bool previewCircle;
        double snapshot,initialPe;
        string entryIssue;
        bool CanPreviewEntry()
        {
            var b=ship.mainBody;
            return b!=null&&b.atmosphere&&b.atmosphereDepth>0&&ship.altitude>b.atmosphereDepth&&
                ship.orbit!=null&&ship.orbit.eccentricity>1&&ship.verticalSpeed<0;
        }
        void ResetEntry()
        {
            entryBody=null;prediction=secondary=null;currentPath=null;entryIssue="";
        }
        static V3 Inertial(Vector3d x){return new V3(x.x,x.y,x.z);}
        void EstimateEntry()
        {
            ResetEntry();
            entryBody=ship.mainBody;
            try{
                var b=entryBody;
                var rho=new double[401];
                for(int i=0;i<400;i++){
                    double h=b.atmosphereDepth*i/400;
                    rho[i]=b.GetDensity(b.GetPressure(h),b.GetTemperature(h));
                }
                // Read the actual air motion on two axes to avoid assuming a world-axis convention.
                Vector3d a=b.getRFrmVel(b.position+new Vector3d(b.Radius,0,0))/b.Radius;
                Vector3d d=b.getRFrmVel(b.position+new Vector3d(0,b.Radius,0))/b.Radius;
                V3 spin=new V3(d.z,-a.z,a.y);
                var approach=new State(Inertial(ship.CoMD-b.position),Inertial(ship.obt_velocity));
                var model=new EntryMath(b.Radius,b.gravParameter,b.atmosphereDepth,b.sphereOfInfluence,spin,rho,ballistic,approach,
                    previewCircle?b.atmosphereDepth+aboveAirKm*1000.0:0);
                initialPe=model.CurrentPe;
                snapshot=Planetarium.GetUniversalTime();
                if(initialPe<b.atmosphereDepth)currentPath=model.Predict(initialPe);
                if(previewCircle){
                    prediction=model.CircularPlan(OrbitBounds.OuterLimit(b));return;
                }
                double target=b.Radius*apFactor;
                prediction=model.Solve(target);
                if(!prediction.Bound)secondary=model.Fallback(target);
            }catch(Exception ex){entryIssue=ex.Message;}
        }
        static string Result(EntryPass pass)
        {
            if(pass==null)return "不入大气";
            switch(pass.Outcome){
                case EntryOutcome.Captured:return "远点 "+(pass.Ap/1000).ToString("F0")+" km";
                case EntryOutcome.NoExit:return "未穿出或抬轨空间不足";
                case EntryOutcome.Escape:return "逃逸";
                case EntryOutcome.BeyondSOI:return "远点超出引力范围";
                default:return "预报超时";
            }
        }
        void DrawEntry()
        {
            if(!CanPreviewEntry()||ship.mainBody!=entryBody){ResetEntry();return;}
            Label(15,45,425,28,"大气辅助捕获预报   /   无升力弹道",16,Aqua);
            Label(15,77,425,24,"按质量 ÷ 有效阻力面积设定弹道系数。数值为假设。",13,Muted);
            Label(15,108,235,28,"弹道系数   "+ballistic+" kg/m²",15,Pale);
            if(Key(259,108,86,28,"−25")){ballistic=Math.Max(25,ballistic-25);EstimateEntry();}
            if(Key(352,108,86,28,"+25")){ballistic=Math.Min(20000,ballistic+25);EstimateEntry();}
            string goal=previewCircle?"圆轨道 "+(entryBody.atmosphereDepth/1000+aboveAirKm).ToString("F0"):
                "椭圆远点 "+(entryBody.Radius*apFactor/1000).ToString("F0");
            if(Key(15,146,235,28,goal+" km  ›")){previewCircle=!previewCircle;EstimateEntry();}
            if(Key(259,146,86,28,previewCircle?"−10 km":"−1 R")){
                if(previewCircle)aboveAirKm=Math.Max(10,aboveAirKm-10);else apFactor=Math.Max(1,apFactor-1);
                EstimateEntry();
            }
            if(Key(352,146,86,28,previewCircle?"+10 km":"+1 R")){
                if(previewCircle)aboveAirKm=Math.Min(5000,aboveAirKm+10);else apFactor=Math.Min(20,apFactor+1);
                EstimateEntry();
            }
            Label(15,188,425,26,string.Format("当前真空近点 {0:F2} km   {1}",initialPe/1000,Result(currentPath)),14,Pale);
            if(prediction!=null){
                var n=prediction.Nominal;
                Label(15,223,425,25,string.Format("目标真空近点 {0:F3} km   实际最低约 {1:F3} km",n.Pe/1000,n.Minimum/1000),14,Aqua);
                Label(15,256,425,25,string.Format("峰值动压 {0:F1} kPa    阻力过载 {1:F2} g",n.Q,n.G),14,Pale);
                Label(15,288,425,25,string.Format("纯动力捕获 {0:F1}    穿出后抬近点 {1:F1} m/s",prediction.Vacuum,n.Lift),14,Pale);
                Label(15,321,425,25,"阻力 −10%   "+Result(prediction.Weak),14,prediction.Bound?Pale:Amber);
                Label(15,350,425,25,"阻力 +10%   "+Result(prediction.Strong),14,prediction.Bound?Pale:Amber);
                if(previewCircle)Label(15,383,425,25,string.Format("出气远点 {0:F0} km   改瞄 {1:F2}   圆化 {2:F1} m/s",
                    n.Ap/1000,prediction.AeroAim,prediction.Vacuum+prediction.VacuumAim-prediction.Net-prediction.AeroAim-n.Lift),14,Aqua);
                else if(secondary!=null)Label(15,383,425,25,string.Format("备选近点 {0:F3} km   远点 {1:F0} km",secondary.Nominal.Pe/1000,secondary.Nominal.Ap/1000),14,Aqua);
                else if(!prediction.Bound)Label(15,383,425,25,"偏差测试未通过，未找到较低远点备选。",14,Amber);
            }else Label(15,237,425,28,entryIssue,14,Amber);
            string net=prediction==null?"":"已过纯动力方案瞄准高度，仅显示制动对照";
            if(prediction!=null&&Transfers.TransferMath.Valid(prediction.Net)){
                net=string.Format("含改瞄净省 {0:F1} m/s   ",prediction.Net)+(prediction.Bound?
                    "偏差测试最少省 "+prediction.WorstNet.ToString("F1")+" m/s":"阻力偏差可能导致捕获失败");
            }
            Label(15,417,425,24,net,13,prediction!=null&&prediction.WorstNet>0?Aqua:Amber);
            Label(15,446,425,26,"未验证热防护、地形、卫星遭遇或结构安全。",14,Amber);
            Label(15,479,425,25,"静态预报 · "+Interval(Planetarium.GetUniversalTime()-snapshot)+"前   不会点火或创建节点",13,Muted);
            if(Key(15,524,202,36,"重新计算",true))EstimateEntry();
            if(Key(232,524,207,36,"返回"))ResetEntry();
        }
    }
}
