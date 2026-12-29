using System;
using System.Globalization;
using System.IO;
using System.Linq;
using QingLan.Transfers;
class EllipseChecks
{
    static double worstPe,worstAp,largestDelta;
    static int cases;
    static void Replay(State p,double mu,double epoch,Power power,FiniteBurn burn,double ap,double lag,double scale)
    {
        const double dt=.04;
        V3 axis=burn.Impulse.Unit;
        var initial=new CoastArc(p,mu);
        double t=burn.Start-epoch;
        State start=initial.At(t);
        var ideal=FiniteBurn.Integrate(start,mu,power,axis,burn.Duration,120);
        var target=new CoastArc(ideal,mu);
        double elapsed=lag;
        State x=initial.At(t+elapsed);
        for(int k=0;k<6000;k++){
            double along=axis.Dot(target.At(elapsed-burn.Duration).V-x.V);
            if(along<12*power.Accel){
                double seconds=power.Time(Math.Max(0,along));
                var end=FiniteBurn.Integrate(x,mu,power,axis,seconds,8);
                along=Math.Max(0,along)+EllipseBurn.Error(end,mu,ap).Dot(axis);
            }
            double f=PrecisionGuidance.Fraction(along,power.Accel,dt);
            if(f==0)break;
            var motor=power;motor.Thrust*=f*scale;
            x=FiniteBurn.Integrate(x,mu,motor,axis,dt,1);
            power.Mass-=dt*motor.Thrust/power.Ve;
            elapsed+=dt;
        }
        double low=new CoastArc(x,mu).Peri,high=EllipseBurn.Ap(x,mu);
        if(Math.Abs(high-ap)>1000&&cases<40)Console.WriteLine("miss {0} {1} {2} dt {3} a {4}",lag,scale,high-ap,elapsed-burn.Duration,power.Accel);
        worstPe=Math.Max(worstPe,Math.Abs(low-p.R.Len));worstAp=Math.Max(worstAp,Math.Abs(high-ap));
        if(!(low>6210000&&high<23460354&&power.Mass>8.13&&elapsed<burn.Duration*1.5+3))throw new Exception("unsafe");
        cases++;
    }
    static int Main()
    {
        System.Threading.Thread.CurrentThread.CurrentCulture=CultureInfo.InvariantCulture;
        var rows=File.ReadAllLines("Records/Capture/elliptical.csv").Skip(1).Select(s=>s.Split(','));
        foreach(string line in File.ReadAllLines("Records/Capture/incoming.csv")){
            var data=line.Split(',');
            double[] a=data.Skip(1).Select(s=>double.Parse(s)).ToArray();
            var power=new Power{Mass=a[0],Thrust=250,Isp=350};
            double mu=a[1],epoch=a[2];
            var peri=new State(new V3(a[3],a[4],a[5]),new V3(a[6],a[7],a[8]));
            foreach(var row in rows.Where(s=>s[0]==data[0])){
                double ap=6000000+double.Parse(row[5])*1000;
                var plan=EllipseBurn.Fit(epoch,peri,mu,ap,power);
                largestDelta=Math.Max(largestDelta,Math.Abs(plan.Impulse.Len-double.Parse(row[6])));
                Console.WriteLine("{0} gap {1} dV {2:F5} lead {3:F4} s",data[0],row[4],plan.Impulse.Len,epoch-plan.Start);
                foreach(double lag in new[]{-.02,0,.25})foreach(double scale in new[]{.99,1,1.01})
                    Replay(peri,mu,epoch,power,plan,ap,lag,scale);
            }
        }
        Console.WriteLine("closed loop {0} max Pe error {1:F4} m Ap error {2:F4} m reference cost difference {3:F6} m/s",cases,worstPe,worstAp,largestDelta);
        return cases==108&&worstPe<1000&&worstAp<1000&&largestDelta<.01?0:1;
    }
}
