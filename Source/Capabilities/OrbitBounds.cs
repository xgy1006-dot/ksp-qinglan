using System;
namespace QingLan.Transfers {
    internal static class OrbitBounds {
        internal static double OuterLimit(CelestialBody body)
        {
            double limit=.95*body.sphereOfInfluence;
            foreach(var b in FlightGlobals.Bodies)if(b!=body&&b.orbit!=null&&b.orbit.referenceBody==body)
                limit=Math.Min(limit,body.Radius+b.orbit.PeA-b.sphereOfInfluence-500000);
            return limit;
        }
        internal static string DeltaText(double dv){
            return dv<.01?(dv*1000).ToString("F3")+" mm/s":dv.ToString("F3")+" m/s";
        }
    }
}
