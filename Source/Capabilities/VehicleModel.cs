using System;
using System.Collections.Generic;

namespace QingLan.Transfers
{
    // Pure calculations, independent of KSP part identifiers. Units are
    // tonnes, kN, kN m, metres and seconds in the control point frame.
    internal sealed class DriveModel
    {
        struct Resource { internal double Available,Rate; }
        readonly Dictionary<int,Resource> feeds=new Dictionary<int,Resource>();
        internal double Mass,Thrust,LocalThrust,MassRate;
        internal double Alignment=1;
        internal V3 Force,Moment;
        internal string Fault;
        internal void Reject(string why){if(Fault==null)Fault=why;}
        internal void Engine(double thrust,double vacuumIsp,double localIsp){
            if(!(thrust>0&&vacuumIsp>0&&localIsp>=0)){Reject("推力或比冲无效");return;}
            Thrust+=thrust;
            LocalThrust+=thrust*localIsp/vacuumIsp;
            MassRate+=thrust/(vacuumIsp*9.80665);
        }
        internal void Nozzle(V3 arm,V3 direction,double thrust){
            if(!(direction.Len>.9&&thrust>=0)){Reject("喷口方向或推力权重异常");return;}
            if(thrust==0)return;
            var d=direction.Unit;
            Alignment=Math.Min(Alignment,d.Y);
            Force+=d*thrust;
            Moment+=arm.Cross(d*thrust);
        }
        // KSP returns connected totals for each engine. Pool demand, never
        // add those totals together. This underestimates isolated tank banks.
        internal void Feed(int id,double available,double unitsPerSecond){
            if(!(available>=0&&unitsPerSecond>0)){Reject("推进剂流量异常");return;}
            Resource f;
            if(!feeds.TryGetValue(id,out f))f.Available=available;
            f.Available=Math.Min(available,f.Available);
            f.Rate+=unitsPerSecond;feeds[id]=f;
        }
        internal double Endurance{
            get{
                double seconds=double.PositiveInfinity;
                foreach(var r in feeds.Values)seconds=Math.Min(seconds,r.Available/r.Rate);
                return seconds;
            }
        }
        internal double Offset{
            get{return Force.Len>0?Moment.Cross(Force.Unit).Len/Force.Len:0;}
        }
        internal double Fuel {get{return Endurance*MassRate;}}
        internal double Isp {get{return MassRate>0?Thrust/(9.80665*MassRate):0;}}
        internal string Problem(double alignment){
            if(Fault!=null)return Fault;
            if(!(Mass>0&&Thrust>0&&MassRate>0))return "请启用主发动机";
            if(!(Alignment>=alignment&&Force.Y>0))return "推力方向与控制点不符";
            if(!(Fuel>0&&Fuel<Mass&&TransferMath.Valid(Fuel)))return "无可用推进剂或供给不明";
            return null;
        }
        internal double Budget{
            get{return Fuel>0&&Fuel<Mass&&MassRate>0?Thrust/MassRate*Math.Log(Mass/(Mass-Fuel)):0;}
        }
        internal Power Power {get{return new Power{Mass=Mass,Thrust=Thrust,Isp=Isp};}}
    }

    [Flags]
    internal enum Equipment { None=0,Command=1,Motor=2,Feet=4,Port=8 }
    internal static class ModuleTree
    {
        internal const Equipment Lander=Equipment.Command|Equipment.Motor|Equipment.Feet|Equipment.Port;
        // A single tree edge must split the vessel into exactly two controlled
        // sections. Reject invalid topology and ambiguous multi-lander cases.
        internal static int Identify(int[] parent,int[] peer,Equipment[] equipment,out int possible){
            possible=0;
            int n=parent.Length,result=-1,roots=0;
            if(n==0||peer.Length!=n||equipment.Length!=n)return -1;
            var children=new List<int>[n];
            for(int i=0;i<n;i++)children[i]=new List<int>();
            int root=-1;
            for(int i=0;i<n;i++){
                int p=parent[i];
                if(p==-1){root=i;roots++;}
                else if(p<0||p>=n||p==i)return -1;
                else children[p].Add(i);
            }
            if(roots!=1)return -1;
            var order=new List<int>{root};
            for(int j=0;j<order.Count;j++)order.AddRange(children[order[j]]);
            if(order.Count!=n)return -1;
            var side=new bool[n];
            for(int i=0;i<n;i++){
                int p=parent[i];
                if(p<0||peer[i]!=p||peer[p]!=i||(equipment[i]&equipment[p]&Equipment.Port)==0)continue;
                Equipment a=0,b=0;
                foreach(int j in order){
                    side[j]=j==i||parent[j]>=0&&side[parent[j]];
                    if(side[j])a|=equipment[j];else b|=equipment[j];
                }
                if((a&b&Equipment.Command)==0)continue;
                if((a&b&Equipment.Feet)!=0){possible=-1;return -1;}
                if((a&Lander)==Lander&&(b&Equipment.Feet)==0){result=i;possible++;}
                if((b&Lander)==Lander&&(a&Equipment.Feet)==0){result=p;possible++;}
            }
            return possible==1?result:-1;
        }
    }
}
