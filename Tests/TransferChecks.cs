using System;
using System.Collections.Generic;
using QingLan.Transfers;

class TransferChecks
{
    static int tests;
    static readonly List<Arc> roots=new List<Arc>();
    static void Check(bool ok,string message)
    {
        if(!ok)throw new Exception(message);
        Console.WriteLine("PASS "+message); tests++;
    }
    // Independent universal Kepler propagation. Solve the universal anomaly by bisection.
    static State Kepler(double mu,V3 r,V3 v,double dt)
    {
        double a=2/r.Len-v.Dot(v)/mu,x=0,C=0,S=0,lo=0,hi=Math.Sqrt(mu)*dt/r.Len;
        for(int i=0;i<116;i++)
        {
            x=i==0?hi:.5*(lo+hi);
            double z=a*x*x,t=Math.Sqrt(Math.Abs(z));
            if(Math.Abs(z)<1e-4){C=.5-z/24+z*z/720-z*z*z/40320;S=1.0/6-z/120+z*z/5040-z*z*z/362880;}
            else if(z>0){ C=(1-Math.Cos(t))/z; S=(t-Math.Sin(t))/(z*t); }
            else{ C=(1-Math.Cosh(t))/z; S=(t-Math.Sinh(t))/(z*t); }
            double f=r.Dot(v)/Math.Sqrt(mu)*x*x*C+(1-a*r.Len)*x*x*x*S+r.Len*x-dt*Math.Sqrt(mu);
            if(f<0){lo=x;if(x==hi)hi*=2;}else hi=x;
        }
        V3 pos=r*(1-x*x*C/r.Len)+v*(dt-x*x*x*S/Math.Sqrt(mu));
        return new State(pos,r*((a*x*x*x*S-x)*Math.Sqrt(mu)/(r.Len*pos.Len))+v*(1-x*x*C/pos.Len));
    }
    static void RoundTrip(double mu,V3 a,V3 b,double time,int turns,int expect)
    {
        TransferMath.Solve(mu,a,b,new V3(0,0,1),time,turns,roots);
        Check(roots.Count==expect,"branches "+expect+" at "+time.ToString("G7"));
        foreach(Arc r in roots)
        {
            State s=Kepler(mu,a,r.Start,time);
            if(!((s.R-b).Len<1e-6*b.Len&&(s.V-r.End).Len<1e-6*r.End.Len))
                throw new Exception("endpoint error "+(s.R-b).Len);
        }
    }
    static void Main()
    {
        double mu=3.5316e12;V3 x=new V3(1,0,0),y=new V3(0,1,0);
        double dt;Arc arc;
        State initial=new State(x*680000,y*TransferMath.Circular(mu,680000));
        Check(TransferMath.ToRadius(mu,initial,720000,out arc,out dt) &&
            Math.Abs((arc.Start-initial.V).Len-32.326886)<1e-5 &&
            Math.Abs(TransferMath.Circular(mu,720000)-arc.End.Len-31.868186)<1e-5 &&
            Math.Abs(dt-979.064218)<1e-5,"80 to 120 km Hohmann");
        RoundTrip(mu,x*680000,x*(-720000),dt,0,2);
        Check((roots[0].Start-arc.Start).Len<1e-5,"180 degrees, supplied normal");
        TransferMath.ToRadius(mu,new State(x*720000,y*2200+x*80),680000,out arc,out dt);
        Check(Math.Abs(arc.Start.X)<1e-9 && arc.End.Len>TransferMath.Circular(mu,680000),"inward and radial cancellation");
        // Published Vallado and Molniya examples in km, seconds, km/s (see sources in guide).
        RoundTrip(398600.4418,new V3(5000,10000,2100),new V3(-14600,2500,7000),3600,0,2);
        Check((roots[0].Start-new V3(-5.9925,1.9254,3.2456)).Len<.00012,"Vallado arrival geometry");
        RoundTrip(398600.4418,new V3(22592.145603,-1599.915239,-19783.950506),new V3(1922.067697,4054.157051,-8925.727465),36000,1,6);
        Check(roots.Exists(r=>r.Turns==1 && (r.Start-new V3(.50335770,.61869408,-1.57176904)).Len<1e-5)
           &&roots.Exists(r=>r.Turns==1 && (r.Start-new V3(-2.45759553,1.16945801,.43161258)).Len<1e-5),"both Molniya one-revolution solutions");
        RoundTrip(1,x,y,5*Math.PI,2,10);
        RoundTrip(1,x,y,.7,2,2);
        RoundTrip(1,x,y,Math.PI/2,0,2);
        Check(Math.Abs(roots[0].MinR-1)<1e-8 && roots[1].MinR<.99,"collision screening on flown arc");
        RoundTrip(1,x,x*(-1),4.0/3,0,2);
        RoundTrip(1,x,x*(-9.999)+y*1e-6,36,0,2);
        RoundTrip(1,x,x*2,5,0,0);
        RoundTrip(1,x,y,-1,1,0);
        Check(!TransferMath.Valid(TransferMath.BurnTime(1,0,1,1)) &&
            TransferMath.BurnTime(10,100,300,100)<10,"burn time estimate");
        Console.WriteLine(tests+" transfer checks; all returned arcs repropagated");
    }
}
