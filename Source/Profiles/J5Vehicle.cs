using System;
using System.Linq;
using UnityEngine;
namespace QingLan.Transfers
{
    internal static class J5Vehicle
    {
        internal static readonly string[] Names={"probeStackLarge","InflatableHeatShield","rtg","rtg","batteryBankLarge",
            "asasmodule1-2","Rockomax16.BW","Rockomax64.BW","asasmodule1-2","asasmodule1-2","asasmodule1-2",
            "asasmodule1-2","asasmodule1-2","asasmodule1-2","asasmodule1-2","liquidEngine2-2.v2",
            "Decoupler.2","Rockomax64.BW","Rockomax32.BW","liquidEngineMainsail.v2","Decoupler.2",
            "Size3To2Adapter.v2","Size3LargeTank","Size3LargeTank","Size3EngineCluster"};
        internal static bool Matches(Vessel v)
        {
            int n=v.parts.Count;
            return (n==16||n==25)&&v.parts.Select(p=>p.name.Split(' ')[0]).SequenceEqual(Names.Take(n))&&
                v.parts[1].parent==v.parts[0]&&v.parts[1].FindAttachNode("top")!=null&&
                v.parts[1].FindAttachNode("top").attachedPart==null;
        }
        internal static bool Ready(Vessel v)
        {
            var shield=v.parts[1];
            var areas=shield.DragCubes.WeightedArea;
            return areas!=null&&areas.Length>=4&&areas[3]>70&&areas[2]>70;
        }
        internal static void Deploy(Vessel v)
        {
            BurnControl.Require(Matches(v)&&v.parts.Count==16&&v.mainBody.bodyName=="Jool"&&
                Vector3.Dot(v.parts[1].transform.up,v.ReferenceTransform.up)<-.995f,"QL-J5A 盾面、控制点或构型不符");
            if(Ready(v))return;
            var module=v.parts[1].FindModuleImplementing<ModuleAnimateGeneric>();
            BurnControl.Require(module!=null&&module.animTime<.01f&&!v.parts[1].ShieldedFromAirstream,"请复核充气盾状态");
            module.Toggle();
        }
        internal static double Temperature(CelestialBody b,double h,V3 direction)
        {
            float lat=(float)(Math.Asin(Math.Min(1,Math.Abs(direction.Unit.Z)))*180/Math.PI);
            double bias=b.latitudeTemperatureBiasCurve.Evaluate(lat);
            return b.GetTemperature(h)+bias*b.atmosphereTemperatureSunMultCurve.Evaluate((float)h);
        }
    }
}
