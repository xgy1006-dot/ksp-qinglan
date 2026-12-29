using System;
namespace QingLan.Transfers {
    internal static class FlightLimits {
        internal static double InnerEdge(CelestialBody planet)
        {
            double edge=planet.sphereOfInfluence;
            bool found=false;
            foreach(var b in FlightGlobals.Bodies){
                if(b==planet||b.orbit==null||b.orbit.referenceBody!=planet)continue;
                edge=Math.Min(edge,b.orbit.PeA+planet.Radius-b.sphereOfInfluence);
                if(b.bodyName=="Laythe")found=true;
            }
            BurnControl.Require(found&&edge>planet.Radius,"无法确认 Jool 卫星边界");
            return edge;
        }
        internal static bool Airless(Vessel v)
        {
            var b=v.mainBody;
            return b!=null&&!b.atmosphere&&b.hasSolidSurface&&b.pqsController!=null&&!v.LandedOrSplashed;
        }
        internal static bool Supported(Vessel v)
        {
            if(!Airless(v))return false;
            string b=v.mainBody.bodyName;
            return b=="Mun"||b=="Minmus"||b=="Tylo"||b=="Vall";
        }
        internal static bool Ready(ModuleDockingNode p){
            return p!=null&&p.nodeTransform!=null&&p.part!=null&&p.part.rb!=null&&!p.IsDisabled&&
                p.otherNode==null&&p.dockedPartUId==0&&p.state=="Ready";
        }
    }
}
