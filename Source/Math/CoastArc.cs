using System;
namespace QingLan.Transfers
{
    // Kepler segment with signed time relative to periapsis. No Unity state.
    internal struct CoastArc
    {
        readonly double a,e,b,n;
        readonly V3 p,q;
        internal readonly double Peri,Time,Energy;
        internal CoastArc(State s,double gm)
        {
            V3 h=s.R.Cross(s.V),ev=s.V.Cross(h)/gm-s.R.Unit;
            e=ev.Len;p=e<1e-10?s.R.Unit:ev.Unit;q=h.Unit.Cross(p);
            Energy=s.V.Dot(s.V)-2*gm/s.R.Len;
            a=gm/Math.Abs(Energy);n=Math.Sqrt(Math.Abs(Energy))/a;
            Peri=h.Dot(h)/(gm*(1+e));b=a*Math.Sqrt(Math.Abs(1-e*e));
            double y=s.R.Dot(q)/b;
            if(Energy>0)Time=(e*y-Math.Sign(y)*Math.Log(Math.Abs(y)+Math.Sqrt(1+y*y)))/n;
            else Time=(Math.Atan2(y,s.R.Dot(p)/a+e)-e*y)/n;
        }
        internal double Period {get{return Energy<0?2*Math.PI/n:double.PositiveInfinity;}}
        internal double AtRadius(double r)
        {
            if(Energy>0){
                double c=(1+r/a)/e,s=Math.Sqrt(c*c-1);
                return (e*s-Math.Log(c+s))/n;
            }
            double f=Math.Acos((1-r/a)/e);
            return (f-e*Math.Sin(f))/n;
        }
        internal State At(double dt)
        {
            double m=(Time+dt)*n;
            if(Energy<0){
                m=Math.IEEERemainder(m,2*Math.PI);
                double f=m+Math.Sign(m)*.85*e;
                for(int i=0;i<18;i++){
                    double u=(f-e*Math.Sin(f)-m)/(1-e*Math.Cos(f));f-=u;
                    if(Math.Abs(u)<1e-13)break;
                }
                double c=Math.Cos(f),s=Math.Sin(f);
                return new State(p*(a*(c-e))+q*(b*s),(q*(b*c)-p*(a*s))*(n/(1-e*c)));
            }
            double z=Math.Sign(m)*Math.Log(2*Math.Abs(m)/e+1.8);
            for(int j=0;j<24;j++){
                double u=(e*Math.Sinh(z)-z-m)/(e*Math.Cosh(z)-1);z-=u;
                if(Math.Abs(u)<1e-13)break;
            }
            double ch=Math.Cosh(z),sh=Math.Sinh(z);
            return new State(p*(a*(e-ch))+q*(b*sh),(q*(b*ch)-p*(a*sh))*(n/(e*ch-1)));
        }
    }
}
