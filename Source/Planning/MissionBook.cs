using System;
using System.Collections.Generic;
namespace QingLan.Transfers
{
    internal enum Job { Launch, Tour, Orbit, Moon, Land, Meet, Joint }
    internal sealed class MissionLeg
    {
        internal readonly Job Kind;
        internal readonly string From,To;
        internal readonly double Pe,Ap;
        internal MissionLeg(Job action,string origin,string goal,double altitude=0,double apo=0)
        {
            Kind=action;From=origin;To=goal;Pe=altitude;Ap=apo==0?altitude:apo;
        }
        internal bool CanAerocapture(double depth,bool moonAssist)
        {
            return (Kind==Job.Tour&&!moonAssist||Kind==Job.Moon)&&Pe==Ap&&depth>0&&Pe>=depth+10000;
        }
        internal bool Final {get{return Kind==Job.Land||Kind==Job.Meet;}}
        internal string Label
        {
            get{
                if(Kind==Job.Land)return To+"  自主着陆";
                if(Kind==Job.Meet)return "交会 · 1 km 伴飞";
                string tag=Kind==Job.Joint?"联合转移":Kind==Job.Launch?"自动发射":Kind==Job.Tour?"星际转移":Kind==Job.Moon?"卫星捕获":"变轨";
                return tag+"  "+To+"  "+(Pe/1000).ToString("F0")+(Ap==Pe?"":" × "+(Ap/1000).ToString("F0"))+" km";
            }
        }
    }
    internal sealed class MissionBook
    {
        const int Max=6;
        readonly string source;
        readonly bool pad;
        readonly List<MissionLeg> legs=new List<MissionLeg>();
        internal int Index{get;private set;}
        internal int Count{get{return legs.Count;}}
        internal bool Running{get;private set;}
        internal bool Closed{get;private set;}
        internal bool Complete{get{return Closed&&Index==Count&&Count!=0;}}
        internal string End{get{return Count==0?source:legs[Count-1].To;}}
        internal MissionLeg this[int i]{get{return legs[i];}}
        internal MissionLeg Next{get{return Running?legs[Index]:null;}}
        internal bool CanEdit{get{return !Running&&!Closed&&Count<Max&&(Count==0||!legs[Count-1].Final);}}
        internal MissionBook(string current,bool launch){source=current;pad=launch;}
        static void Need(bool ok,string message){if(!ok)throw new InvalidOperationException(message);}
        internal void Add(Job action,string target,double height=0,double apo=0)
        {
            Need(CanEdit&&!string.IsNullOrEmpty(target),"队列已满或已经设置终点");
            string origin=End;
            Need(action!=Job.Launch||Count==0&&pad,"只能从发射台起飞");
            Need((action!=Job.Tour&&action!=Job.Joint)||Count==0,"星际方案须作为起点");
            Need(!pad||Count!=0||action==Job.Launch||action==Job.Tour||action==Job.Joint,"请先设置发射");
            Need((action==Job.Moon||action==Job.Tour||action==Job.Joint)==(origin!=target),"任务中心天体不匹配");
            if(action==Job.Land){
                Need(target=="Mun"||target=="Minmus"||target=="Tylo"||target=="Vall","该天体不支持自主着陆");
            }else if(action!=Job.Meet){
                Need(height>0&&TransferMath.Valid(height+apo)&&(apo==0||apo>=height),"目标轨道高度无效");
                Need(action!=Job.Launch||height>=80000&&height<=160000,"停泊高度需为 80–160 km");
            }
            legs.Add(new MissionLeg(action,origin,target,height,apo));
        }
        internal void Undo()
        {
            Need(!Running&&!Closed&&Count>0,"不能修改当前队列");
            legs.RemoveAt(Count-1);
        }
        internal void Begin(string body)
        {
            Need(!Running&&!Closed&&Count>0&&body==source,"任务为空或起点已改变");
            Running=true;
        }
        internal void Abort(){Running=false;Closed=true;}
        internal void Advance(bool success,string body,double pe,double ap,double inclination,bool landed)
        {
            Need(Running,"任务已停止");
            var leg=Next;
            try{
                Need(success&&leg.To==body,"上一步失败或进入错误的引力范围");
                if(leg.Kind==Job.Land)Need(landed,"尚未触地");
                else{
                    Need(!landed&&pe>0&&ap>=pe&&TransferMath.Valid(pe+ap+inclination),"没有形成稳定轨道");
                    if(leg.Kind!=Job.Meet){
                        double tol=leg.Kind==Job.Launch?2000:1000;
                        Need(Math.Abs(pe-leg.Pe)<=tol&&Math.Abs(ap-leg.Ap)<=tol,"交接轨道高度超差");
                    }
                }
                if(++Index==Count)Abort();
            }catch{Abort();throw;}
        }
        internal static double LandingReserve(string world)
        {
            switch(world){case "Mun":return 850;case "Minmus":return 330;
                case "Vall":return 1200;case "Tylo":return 2950;default:return 0;}
        }
        internal static bool Affordable(double available,double cost,double reserve)
        {
            return cost>=0&&reserve>=0&&TransferMath.Valid(available+cost+reserve)&&available>=cost*1.04+reserve+30;
        }
    }
}
