using System;
namespace QingLan.Transfers
{
    internal static class EllipseBurn
    {
        internal static double Speed(double mu,double pe,double ap)
        {
            if(!(mu>0&&pe>0&&ap>pe*1.1&&TransferMath.Valid(mu+pe+ap)))throw new ArgumentException("椭圆捕获目标无效");
            return Math.Sqrt(2*mu*ap/(pe*(pe+ap)));
        }
        internal static double Ap(State x,double mu)
        {
            double s=2/x.R.Len-x.V.Dot(x.V)/mu;
            if(!(s>0))return double.PositiveInfinity;
            return (1+(x.V.Cross(x.R.Cross(x.V))/mu-x.R.Unit).Len)/s;
        }
        // Match the apsides of the powered endpoint. Work in relative seconds to
        // preserve sub-frame ignition shifts even at large KSP universal times.
        internal static FiniteBurn Fit(double ut,State peri,double mu,double ap,Power engine)
        {
            double pe=peri.R.Len;
            double dv=peri.V.Len-Speed(mu,pe,ap);
            if(!(dv>.01&&Math.Abs(peri.V.Dot(peri.R.Unit))<.05&&engine.Accel>0&&engine.Isp>0))
                throw new ArgumentException("到达速度不足或不在近点");
            V3 axis=peri.V.Unit*(-1);
            CoastArc orbit=new CoastArc(peri,mu);
            double lead=engine.Lead(dv)+.045*engine.Time(dv);
            Func<double,double,V3> evaluate=(delta,start)=>{
                double d=engine.Time(delta);
                if(!(start>=0&&start<=d&&d*Math.Sqrt(mu/(pe*pe*pe))<.48))
                    throw new ArgumentException("捕获燃烧弧或点火时刻超限");
                var end=FiniteBurn.Integrate(orbit.At(-start),mu,engine,axis,d,96);
                var arc=new CoastArc(end,mu);
                return new V3(arc.Peri-pe,Ap(end,mu)-ap,0);
            };
            for(int i=0;i<15;i++){
                var e=evaluate(dv,lead);
                if(Math.Abs(e.X)<.5&&Math.Abs(e.Y)<.5)
                    return new FiniteBurn{Start=ut-lead,Impulse=axis*dv,Duration=engine.Time(dv),PositionMiss=e.Len};
                double h=Math.Min(.01,dv*.001),k=Math.Min(.05,engine.Time(dv)*.01);
                V3 f=(evaluate(dv+h,lead)-e)/h,g=(evaluate(dv,lead+k)-e)/k;
                double det=f.X*g.Y-f.Y*g.X;
                if(Math.Abs(det)<1e-8)break;
                dv+=(g.X*e.Y-g.Y*e.X)/det;
                lead+=(f.Y*e.X-f.X*e.Y)/det;
            }
            throw new ArgumentException("椭圆捕获未收敛");
        }
        // Tangential speed needed to attain the requested apoapsis, retaining
        // the predicted radial speed. Use this only near the first periapsis.
        internal static V3 Error(State end,double mu,double ap)
        {
            double r=end.R.Len,vr=end.V.Dot(end.R.Unit);
            if(!(r>0&&r<.96*ap))throw new ArgumentException("捕获制动位置异常");
            double vt=Math.Sqrt((2*mu*(1/r-1/ap)-vr*vr)/(1-r*r/(ap*ap)));
            V3 tangential=end.V-end.R.Unit*vr;
            return tangential.Unit*vt-tangential;
        }
    }
}
