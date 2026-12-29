using System;
using System.Collections.Generic;
using QingLan.Transfers;
class RendezvousChecks
{
    const double mu=3.5316e12;
    static void Require(bool valid,string why){if(!valid)throw new Exception(why);}
    static State Orbit(double peri,double ecc,double inc,double anomaly)
    {
        var p=new State(new V3(peri,0,0),new V3(0,Math.Cos(inc),Math.Sin(inc))*Math.Sqrt(mu*(1+ecc)/peri));
        var arc=new CoastArc(p,mu);return arc.At(anomaly*arc.Period);
    }
    static void Main()
    {
        double strong=RendezvousGuard.Handover(.4,0);
        double weak=RendezvousGuard.Handover(.02,0);
        Require(strong>RendezvousGuard.Limit&&strong<weak&&weak<1500,"adaptive standoff");
        Require(RendezvousGuard.Handover(.02,.008)>weak,"station rotation");
        System.Threading.Thread.CurrentThread.CurrentCulture=System.Globalization.CultureInfo.InvariantCulture;
        State start=Orbit(690000,0,0,0);
        for(int j=0;j<120;j++){
            // Both vessels cross the same point at a non-grid time.
            var target=new CoastArc(Orbit(690000,.05,.2+j*.018,0),mu);
            var own=new CoastArc(start,mu);
            double seconds=11.349+j*9.41;
            Require(!RendezvousGuard.Clear(own.At(-seconds),target.At(-seconds),mu,seconds+200,671000),"missed collision");
        }
        Console.WriteLine("PASS 120 crossing trajectories rejected");
        int matched=0,blocked=0;
        var arcs=new List<Arc>();
        var power=new Power{Thrust=120,Mass=8,Isp=340};
        foreach(double inc in new[]{0.0,.04,.18})foreach(double ecc in new[]{0.0,.12,.25}){
            var target=new CoastArc(Orbit(730000,ecc,inc,.22),mu);
            double cost=1e9,error=0,speed=0;
            for(int i=0;i<40;i++){
                double ut=i*92.3;
                var ship=new CoastArc(start,mu).At(ut);
                for(int k=0;k<35;k++){
                    double dt=420+k*104;
                    var other=target.At(ut+dt);
                    double lag=1000/other.V.Len;
                    var goal=target.At(ut+dt-lag);
                    TransferMath.Solve(mu,ship.R,goal.R,new V3(0,0,1),dt,1,arcs);
                    foreach(var arc in arcs){
                        double dv=(arc.Start-ship.V).Len+(goal.V-arc.End).Len;
                        if(dv>=cost||arc.MinR<671000)continue;
                        if(!RendezvousGuard.Clear(new State(ship.R,arc.Start),target.At(ut),mu,dt,671000)){blocked++;continue;}
                        var incoming=new CoastArc(new State(goal.R,arc.End),mu);
                        V3 impulse=goal.V-arc.End;
                        if(impulse.Len>800)continue;
                        try{
                            var burn=FiniteBurn.Solve(0,impulse,power,mu,incoming.At,u=>target.At(ut+dt-lag+u));
                            var ignition=incoming.At(burn.Start);
                            if(!RendezvousGuard.Brake(ignition,target.At(ut+dt+burn.Start),mu,power,burn)){blocked++;continue;}
                            State off=FiniteBurn.Integrate(ignition,mu,power,burn.Impulse.Unit,burn.Duration,256);
                            State refState=target.At(ut+dt+burn.Start+burn.Duration);
                            speed=(off.V-refState.V).Len;
                            error=Math.Abs((off.R-refState.R).Len-1000);
                            cost=dv;
                        }catch(ArgumentException){continue;}
                    }
                }
            }
            Console.WriteLine("inc {0:F3} ecc {1:F2} nominal dV {2:F2} range error {3:F2} m relative {4:F3} m/s",inc,ecc,cost,error,speed);
            if(cost<1e9&&error<300&&speed<8)matched++;
        }
        Console.WriteLine("PASS {0}/9 matches, {1} rejected candidate checks",matched,blocked);
        Require(matched==9,"missing match");
    }
}
