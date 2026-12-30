using System;
using System.Text;
using System.Collections.Generic;
using System.Globalization;
using UnityEngine;
using QingLan.Transfers;

namespace QingLan.Diagnostics
{
    // All KSP reads happen on the main thread. No resource requests or graph rebuilds.
    internal sealed class FlightTelemetry {
        const string PartsHeader="persistentId,name,stage,massT,coreK,coreLimit,skinK,skinLimit,shielded,qKPa,resources";
        readonly HashSet<Part> feeds=new HashSet<Part>();
        readonly double[] amounts=new double[8];
        internal string Parts,Summary;
        int sequence;
        void Feed(Part p){
            feeds.Add(p);
            if(p.crossfeedPartSet!=null)feeds.UnionWith(p.crossfeedPartSet.GetParts());
        }
        static int Resource(string name){
            switch(name){
                case "LiquidFuel":return 0;case "Oxidizer":return 1;
                case "MonoPropellant":return 2;case "ElectricCharge":return 3;
                default:return -1;
            }
        }
        string ReadParts(Vessel v,bool full,out double thrust,out double heat){
            double power=0;string hottest="";heat=0;
            StringBuilder table=full?new StringBuilder(PartsHeader).AppendLine():null;
            Array.Clear(amounts,0,amounts.Length);
            feeds.Clear();
            for(int i=0;i<v.parts.Count;i++){
                Part p=v.parts[i];if(p==null)continue;
                for(int j=0;j<p.Modules.Count;j++){
                    var e=p.Modules[j] as ModuleEngines;
                    if(e==null)continue;
                    power+=e.finalThrust;
                    if(e.EngineIgnited)Feed(p);
                }
            }
            if(feeds.Count==0&&v.rootPart!=null)Feed(v.rootPart);
            for(int i=0;i<v.parts.Count;i++){
                Part p=v.parts[i];if(p==null)continue;
                double fraction=Math.Max(p.maxTemp>0?p.temperature/p.maxTemp:0,
                    p.skinMaxTemp>0?p.skinTemperature/p.skinMaxTemp:0);
                if(fraction>heat){heat=fraction;hottest=p.name+"#"+p.persistentId;}
                StringBuilder res=full?new StringBuilder():null;
                foreach(PartResource a in p.Resources){
                    int n=Resource(a.resourceName);
                    if(n>=0){
                        amounts[n]+=a.amount;
                        if(a.flowState&&(n>=2||feeds.Contains(p)))amounts[n+4]+=a.amount;
                    }
                    if(full)res.AppendFormat(CultureInfo.InvariantCulture,"{0}={1:R}/{2:R} flow={3};",
                        a.resourceName,a.amount,a.maxAmount,a.flowState);
                }
                if(full&&table.Length<990000)table.AppendLine(FlightRecord.Csv(p.persistentId,p.name,p.inverseStage,p.mass,
                    p.temperature,p.maxTemp,p.skinTemperature,p.skinMaxTemp,p.ShieldedFromAirstream,p.dynamicPressurekPa,res.ToString()));
            }
            feeds.Clear();thrust=power;
            if(full)Parts=table.ToString();
            return hottest;
        }
        internal string Read(FlightStamp stamp,Vessel v,FlightSnapshot view,bool full){
            Parts=PartsHeader+"\n";Summary="载具不可用。";
            var head=FlightRecord.Csv(DateTime.UtcNow.ToString("O"),stamp.Ut,stamp.Frame,stamp.Physics,++sequence,
                HighLogic.LoadedScene,HighLogic.SaveFolder,FlightDriver.Pause,TimeWarp.CurrentRate,TimeWarp.CurrentRateIndex);
            if(v==null)return head+new string(',',FlightRecord.Fields.Split(',').Length-10)+","+FlightRecord.Plan(view);
            double thrust,heat;
            string hottest;
            try{hottest=ReadParts(v,full,out thrust,out heat);}finally{feeds.Clear();}
            var o=v.orbit;
            var q=v.ReferenceTransform!=null?v.ReferenceTransform.rotation:Quaternion.identity;
            var omega=v.angularVelocity;
            var target=FlightGlobals.fetch==null?null:FlightGlobals.fetch.VesselTarget;
            string name="";
            if(target!=null)try{name=target.GetName();}catch{name="?";}
            var data=FlightRecord.Csv(v.id,v.persistentId,v.vesselName,v.vesselType,v.situation,v.mainBody==null?"":v.mainBody.name,
                v.Landed,v.packed,v.parts.Count,v.GetCrewCount(),v.altitude,v.radarAltitude,v.srfSpeed,v.obt_speed,
                o==null?double.NaN:o.ApA,o==null?double.NaN:o.PeA,o==null?double.NaN:o.eccentricity,
                o==null?double.NaN:o.inclination,o==null?double.NaN:o.period,v.totalMass,thrust,v.ctrlState.mainThrottle,
                v.currentStage,amounts[0],amounts[1],amounts[2],amounts[3],amounts[4],amounts[5],amounts[6],amounts[7],
                v.ActionGroups[KSPActionGroup.RCS],v.ActionGroups[KSPActionGroup.SAS],
                q.x,q.y,q.z,q.w,omega.x,omega.y,omega.z,name,target==null?"":target.GetType().Name,
                hottest,heat,v.dynamicPressurekPa,v.mach,v.atmDensity,v.geeForce,v.referenceTransformId);
            if(full)Summary=string.Format(CultureInfo.InvariantCulture,
                "载具 {0} · {1} · {2} 件 · 海拔 {3:F1} m · Pe/Ap {4:F1}/{5:F1} m\nLF {6:F2} OX {7:F2} MP {8:F2} EC {9:F2} · 油门 {10:P1} · 最热 {11} {12:P2}\n{13}",
                v.vesselName,v.situation,v.parts.Count,v.altitude,o==null?double.NaN:o.PeA,o==null?double.NaN:o.ApA,
                amounts[0],amounts[1],amounts[2],amounts[3],v.ctrlState.mainThrottle,hottest,heat,view==null?"手动飞行":view.Status);
            return head+","+data+","+FlightRecord.Plan(view);
        }
    }
}
