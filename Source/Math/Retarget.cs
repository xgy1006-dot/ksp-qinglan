using System;
using System.Collections.Generic;
namespace QingLan.Transfers
{
    internal static class Retarget
    {
        internal static V3 Solve(double mu,State a,V3 aim,double dt,double floor)
        {
            var arcs=new List<Arc>();V3 best=new V3(double.NaN,0,0);
            TransferMath.Solve(mu,a.R,aim,a.R.Cross(a.V),dt,0,arcs);
            double cost=double.PositiveInfinity;
            foreach(var arc in arcs){
                if(arc.MinR<floor||arc.Start.Dot(a.V)<0)continue;
                V3 change=arc.Start-a.V;
                if(change.Len<cost){cost=change.Len;best=change;}
            }
            return best;
        }
        // Constrain both periapsis and the projected normal to the planned B-plane.
        internal static V3 Flyby(State a,double mu,double rp,V3 pole)
        {
            double r=a.R.Len,v2=a.V.Dot(a.V);
            if(!(a.R.Dot(a.V)<0&&r>rp&&rp>0))return new V3(double.NaN,0,0);
            double vt=rp/r*Math.Sqrt(v2+2*mu*(1/rp-1/r));
            return pole.Cross(a.R).Unit*vt-a.R.Unit*Math.Sqrt(v2-vt*vt)-a.V;
        }
    }
}
