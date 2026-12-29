using System;
using UnityEngine;
using QingLan.Transfers;

namespace QingLan
{
    public sealed partial class FlightPanel
    {
        bool showAnalysis;
        int analysisPage,analyzedCount,analyzedStage;
        uint analyzedControl;
        float analysisDue;
        string analysisError;
        VesselAnalysis analysis;
        void SampleVehicle(){
            if(!ship.loaded||ship.packed||ship.HoldPhysics||ship.ReferenceTransform==null){
                analysis=null;analysisDue=0;analysisError="等待物理加载，请回到正常速度";return;
            }
            if(Time.unscaledTime<analysisDue&&analyzedCount==ship.parts.Count&&
                analyzedControl==ship.referenceTransformId&&analyzedStage==ship.currentStage)return;
            analysisDue=Time.unscaledTime+.75f;
            analyzedCount=ship.parts.Count;analyzedControl=ship.referenceTransformId;analyzedStage=ship.currentStage;
            try{analysis=new VesselAnalysis(ship,true);analysisError=null;}
            catch(Exception e){analysis=null;analysisError="暂时无法读取 · "+e.Message;}
        }
        void Fact(int row,string title,string value,bool warn=false){
            float y=125+row*38;
            Label(15,y,127,27,title,14,Muted);
            Label(142,y,299,27,value,14,warn?Amber:Pale);
        }
        static string Trio(Vector3 v){
            return string.Format("{0:F2}    {1:F2}    {2:F2}",v.x,v.y,v.z);
        }
        void Ability(int row,string title,string reason,string ok){
            Fact(row,title,reason??ok,reason!=null);
        }
        void DrawAnalysis(){
            SampleVehicle();
            if(Key(15,46,134,31,"任务条件",analysisPage==0))analysisPage=0;
            if(Key(161,46,134,31,"动力与控制",analysisPage==1))analysisPage=1;
            if(Key(307,46,134,31,"结构与环境",analysisPage==2))analysisPage=2;
            Label(15,85,426,27,ship.vesselName+"    /    "+ship.mainBody.bodyName+"    ·    "+ship.parts.Count+" 件",15,Aqua);
            Box(15,117,426,1,Surface);
            if(analysis==null)Label(15,164,426,40,analysisError,14,Amber);
            else{
                var a=analysis;var d=a.Drive;
                if(analysisPage==0){
                    string vacuum=InAir(ship)||ship.LandedOrSplashed?"需要进入太空":null;
                    string orbit=vacuum??(ship.situation!=Vessel.Situations.ORBITING||ship.orbit.PeA<=ship.mainBody.atmosphereDepth?
                        "需要安全的有界轨道":null);
                    string drive=a.Issue(.965);
                    string rcs=a.FreePorts==0?"无空闲接口":a.WheelMin<=0?"缺少三轴反作用轮":
                        a.Authority<.015?"六向 RCS 或制动力不足":null;
                    var t=FlightGlobals.fetch.VesselTarget;
                    var other=t==null?null:t.GetVessel();
                    string target=other==null||other==ship||other.mainBody!=ship.mainBody?"请指定同天体轨道目标":
                        other.situation!=Vessel.Situations.ORBITING?"目标未在轨":null;
                    string common=ship.IsControllable?null:"当前载具不可控";
                    Ability(0,"轨道规划",orbit,"可搜索转移窗口");
                    Ability(1,"机动节点",common??vacuum??drive,"动力可用，需核对节点");
                    Ability(2,"远程交会",common??orbit??target??drive,"可搜索交会窗口");
                    Ability(3,"近距离对接",common??vacuum??rcs??target,"本船具备硬件，待配对");
                    Ability(4,"双舱分离",a.SplitCount<0?"接口拓扑不明确":a.SplitCount>1?"存在多处分离候选":
                        a.Split==null?"未找到独立着陆舱":a.Split.crossfeed||a.Split.otherNode.crossfeed?
                        "需关闭跨舱供油":!FlightLimits.Supported(ship)?"当前环境不支持分离":null,"已识别，需检查轨道和姿态");
                    Ability(5,"无大气着陆",common??(!FlightLimits.Airless(ship)?"需在无大气天体上空":
                        a.SplitCount!=0?"请核对独立舱段":a.VerticalIssue(false)??(
                        d.Thrust/d.Mass<1.9*a.Gravity?"末段推重比不足":null)),"需预演落点与余量");
                    Ability(6,"无大气返航",common??(!ship.Landed||ship.mainBody.atmosphere?"需在无大气天体着陆":
                        a.VerticalIssue(true)??rcs??(d.Thrust/d.Mass<=1.4*a.Gravity?
                        "起飞推重比不足":null)),"可检查目标和起飞窗口");
                    Fact(7,"地面发射",a.StageInfo??"需在支持的发射台分析");
                    Fact(8,"大气捕获",a.Shields>0?"有烧蚀模块，热安全待评估":"需单独核对防热与阻力",true);
                    Fact(9,"开裂式阻力舵",a.HasRudders?"已识别两组对称舵面":"未识别成对专用舵面");
                }else if(analysisPage==1){
                    string issue=d.Problem(.965);
                    Fact(0,"总质量 / 已启用",string.Format("{0:F3} t    {1} / {2} 台发动机",d.Mass,a.Active.Length,a.All.Length));
                    Fact(1,"当前压强 / 真空",string.Format("{0:F2} / {1:F2} kN",d.LocalThrust,d.Thrust));
                    Fact(2,"推重比 / 比冲",string.Format("{0:F2}    真空 {1:F1} s",d.LocalThrust/(d.Mass*a.Gravity),d.Isp));
                    Fact(3,"当前组合 Δv",issue??string.Format("{0:F1} m/s   可用推进剂 {1:F3} t",d.Budget,d.Fuel),issue!=null);
                    Fact(4,"偏心 / 力矩",d.Thrust>0?string.Format("{0:F1} mm     {1:F2} kN·m",1000*d.Offset,d.Moment.Len):"未启用主机");
                    Fact(5,"三轴轮力矩",Trio(a.Wheels)+"  kN·m");
                    Fact(6,"六向可用下限",a.Authority.ToString("F3")+" m/s²",a.Authority<.015);
                    for(int i=0;i<3;i++)Fact(7+i,"RCS  "+("XYZ"[i])+"  正 / 负",
                        string.Format("{0:F3} / {1:F3} m/s²",a.Six[i],a.Six[i+3]),Math.Min(a.Six[i],a.Six[i+3])<.015);
                }else{
                    Fact(0,"重心 XYZ",Trio(a.Center)+"  m");
                    Fact(1,"惯量 XYZ",Trio(a.Inertia)+"  t·m²");
                    Fact(2,"控制 / 级间",a.Commands+" 个控制部件    "+a.Decouplers+" 个分离器");
                    Fact(3,"接口 / 支架",a.FreePorts+" / "+a.PortCount+" 空闲    "+a.Legs+" 个支架");
                    Fact(4,"姿控设备",a.JetCount+" 组 RCS    "+a.Gimbals+" 组万向节");
                    Fact(5,"气动 / 热防护",a.Surfaces+" 个舵面    "+a.Shields+" 个烧蚀模块");
                    Fact(6,"电量 / 单组元",string.Format("{0:F1} EC    {1:F2} 单位",a.Electricity,a.Mono));
                    Fact(7,"重力 / 自转",string.Format("{0:F3} m/s²    {1:F0} s",a.Gravity,ship.mainBody.rotationPeriod));
                    Fact(8,"动压 / 密度",string.Format("{0:F2} kPa    {1:F4} kg/m³",a.Air.Q,a.Air.Rho));
                    Fact(9,"实测升力 / 阻力",string.Format("{0:F2} / {1:F2} kN",a.Air.Lift,a.Air.Drag));
                }
            }
            Label(15,504,426,24,analysisPage==0?"只检查当前条件。燃料、轨道和通道由执行器复核。":
                analysisPage==1?"Δv 按当前发动机组合及供给估算，未计分级和补给。":"重心以控制点为原点，惯量读取游戏当前值。",13,Muted);
            if(Key(15,537,130,35,"刷新"))analysisDue=0;
            if(Key(158,537,283,35,"返回任务页",true)){showAnalysis=false;analysis=null;}
        }
    }
}
