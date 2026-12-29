using System;
using System.Linq;
using System.IO;
using System.Globalization;
using QingLan.Transfers;
internal static class NavigationChecks
{
    static void Check(bool ok,string msg){if(!ok)throw new Exception(msg);}
    static State Add(State a,State b){return new State(a.R+b.R,a.V+b.V);}
    static State Sub(State a,State b){return new State(a.R-b.R,a.V-b.V);}
    static State Advance(State x,double g,double dt){return new CoastArc(x,g).At(dt);}
    static V3 Noise(Random random,double scale)
    {
        return new V3(random.NextDouble()-.5,random.NextDouble()-.5,random.NextDouble()-.5).Unit*scale;
    }
    static Tour Roundtrip(Tour t,double gm)
    {
        var p=t.Stops.Last();
        var c=new NavRecord{Vessel="QLJ5",Body="Jool",Control=33,Stage=0,Parts=9,Phase="MoonTransfer",UT=p.Entry,
            Wake=p.Entry+15000,Used=1524,Ascent=3412,Mass=31,Leg=t.Legs.Length-1,Course=1,Moon=0,LocalMu=p.Body.Mu,
            CentralMu=gm,Second=122,Impulse=new V3(1,2,3),Snapshot=p.In,Route=t,Split=true,Sas=true,Gimbals="11"};
        string text=c.Pack();var again=NavRecord.Unpack(text);
        Check(again.Route.Route==t.Route&&again.Route.Total==t.Total&&again.Route.Moons.Length==2&&again.Used==1524&&
            again.Ascent==3412&&again.Impulse.Z==3&&again.Second==122&&again.Phase=="MoonTransfer"&&again.Sas&&again.Gimbals=="11","roundtrip");
        var ellipse=t.Elliptical(22960354.188867);
        c.Route=ellipse;
        var resumed=NavRecord.Unpack(c.Pack());
        Check(resumed.Route.CaptureAp==ellipse.CaptureAp&&resumed.Route.Last==ellipse.Last&&
            resumed.Route.Total<t.Total&&again.Route.CaptureAp==0&&t.CaptureAp==0,"elliptical resume");
        Console.WriteLine("PASS elliptical and legacy circular checkpoints");
        State now=Advance(p.In,p.Body.Mu,500);
        Check(again.Fits("QLJ5","Jool",33,9,0,31,p.Entry+500,now),"resume");
        Check(!again.Fits("QLJ5","Jool",33,9,0,31,c.Wake,now)&&!again.Fits("QLJ5","Jool",33,9,0,31,p.Entry-50,now)
            &&!again.Fits("QLJ5","Jool",33,9,0,31,p.Entry+500,p.In)&&!again.Fits("other","Jool",33,9,0,31,p.Entry+500,now)
            &&!again.Fits("QLJ5","Tylo",33,9,0,31,p.Entry+500,now)&&!again.Fits("QLJ5","Jool",33,9,0,30,p.Entry+500,now)
            &&!again.Fits("QLJ5","Jool",33,8,0,31,p.Entry+500,now)&&!again.Fits("QLJ5","Jool",34,9,0,31,p.Entry+500,now),"invalid resume");
        bool blocked=false;
        try{NavRecord.Unpack(text.Substring(0,text.Length-40));}catch(EndOfStreamException){blocked=true;}
        Check(blocked,"truncated data");
        Console.WriteLine("PASS coast record "+t.Route+" "+text.Length+" chars, rejected invalid state & corrupt data");
        return again.Route;
    }
    internal static void Run(Tour route,double gm)
    {
        var t=Roundtrip(route,gm);
        var final=t.Stops.Last();
        var rng=new Random(707);
        double g=final.Body.Mu,worst=0,largest=0,high=0,miss=0;
        for(int i=0;i<100;i++){
            State ship=Add(final.In,new State(Noise(rng,1000),Noise(rng,.01)));
            double now=final.Entry,spent=0;
            foreach(Passage p in t.Moons){
                double t0=now+58;
                ship=Advance(ship,g,t0-now);
                State moon=p.Body.At(p.Entry);
                V3 aim=moon.R+p.In.R;
                V3 dv=Retarget.Solve(g,ship,aim,p.Entry-t0,final.Body.Safe);
                Check(dv.Len<45,"moon targeting "+dv.Len);
                spent+=dv.Len;ship.V+=dv;
                State hit=Sub(Advance(ship,g,p.Entry-t0),moon);
                double err=(hit.R-p.In.R).Len;
                Check(err<1,"Lambert miss "+err);miss=Math.Max(miss,err);
                double m=p.Body.Mu;
                hit=Add(hit,new State(Noise(rng,100),Noise(rng,.01)));
                State a=Advance(hit,m,42);
                V3 trim=Retarget.Flyby(a,m,p.Radius,p.In.R.Cross(p.In.V).Unit);
                Check(trim.Len<35,"flyby trim");spent+=trim.Len;
                a.V+=trim+Noise(rng,.0001);
                var coast=new CoastArc(a,m);
                Check(Math.Abs(coast.Peri-p.Radius)<300,"unsafe flyby");
                double dt=coast.AtRadius(p.Body.Soi)-coast.Time;
                now=p.Entry+42+dt;
                ship=Add(coast.At(dt),p.Body.At(now));
                ship=Add(ship,new State(Noise(rng,100),Noise(rng,.01)));
            }
            ship=Advance(ship,g,58);
            double errPe=Math.Abs(new CoastArc(ship,g).Peri-final.Radius);
            largest=Math.Max(largest,errPe);
            V3 adjust=Retarget.Flyby(ship,g,final.Radius,ship.R.Cross(ship.V).Unit);
            Check(adjust.Len<80&&errPe<1500000,"final retarget");
            ship.V+=adjust+Noise(rng,.0001);
            var arrival=new CoastArc(ship,g);
            high=Math.Max(high,Math.Abs(arrival.Peri-final.Radius));
            worst=Math.Max(worst,spent+adjust.Len);
            Check(Math.Abs(arrival.Peri-final.Radius)<500&&arrival.Time<-500,"unsafe planet entry");
            if(i==0){
                State peri=arrival.At(-arrival.Time);
                double v=TransferMath.Circular(g,peri.R.Len);
                V3 dv=peri.V.Unit*v-peri.V;
                var target=new CoastArc(new State(peri.R,peri.V+dv),g);
                var engine=new Power{Mass=30.9,Thrust=250,Isp=350};
                var burn=FiniteBurn.Solve(0,dv,engine,g,u=>arrival.At(u-arrival.Time),u=>target.At(u));
                State end=FiniteBurn.Integrate(arrival.At(burn.Start-arrival.Time),g,engine,burn.Impulse.Unit,burn.Duration,512);
                var orbit=new CoastArc(end,g);
                double lo=orbit.Peri,hi=-2*g/orbit.Energy-lo;
                Console.WriteLine("  constant-direction finite burn "+burn.Impulse.Len+" m/s, untrimmed Pe/Ap errors "+(lo-final.Radius)+" / "+(hi-final.Radius));
            }
        }
        Console.WriteLine("PASS 100 handoff trials max pre/post Pe error {0:F3}/{1:F3} m, max extra correction {2:F5} m/s, max Lambert miss {3:F5} m",largest,high,worst,miss);
    }
}
