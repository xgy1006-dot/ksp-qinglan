using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.IO;
using System.Text.RegularExpressions;
using QingLan.Transfers;
class MoonSearchChecks
{
    const double Mu=282528004209995.25,Safe=6201000,SOI=2455985185,Park=6250000;
    static void Check(bool ok,string msg){if(!ok)throw new Exception(msg);}
    static V3 Read(string[] x,int i){return new V3(double.Parse(x[i]),double.Parse(x[i+1]),double.Parse(x[i+2]));}
    internal static World Body(string[] f){
        double r=double.Parse(f[3]);
        return new World(f[0],double.Parse(f[2]),r,r+(f[0]=="Laythe"?65000:f[0]=="Tylo"?25000:15000),
              double.Parse(f[4]),Mu,0,new State(Read(f,5),Read(f,8)));
    }
    static double Element(string text,string key){
        return double.Parse(Regex.Match(text,@"\b"+key+@" = (\S+)").Groups[1].Value);
    }
    internal static State ExitState(out double clock,bool vall=false){
        string save=File.ReadAllText(vall?"Records/VallLive/QLVall01/exit.sfs":"Records/J5Live/QLJ5A_Live01/after1.sfs");
        double ut=Element(save,"UT"),a=Element(save,"SMA"),e=Element(save,"ECC"),d=Math.PI/180;
        double inc=Element(save,"INC")*d,arg=Element(save,"LPE")*d;
        // moons.csv uses the planetarium angle of Flyby/bodies.csv at the reference epoch.
        var f=File.ReadLines("Flyby/bodies.csv").First(line=>line.StartsWith("Kerbin,")).Split(',');
        double theta=Math.Atan2(double.Parse(f[6]),double.Parse(f[5]))-179.908753682*d-
             double.Parse(f[1])*Math.Sqrt(double.Parse(File.ReadLines("Flyby/bodies.csv").First(line=>line.StartsWith("Sun,")).Split(',')[2])/Math.Pow(13599840256,3));
        double n=Element(save,"LAN")*d+theta;
        var u=new V3(Math.Cos(n),Math.Sin(n),0);
        var v=new V3(-Math.Sin(n)*Math.Cos(inc),Math.Cos(n)*Math.Cos(inc),Math.Sin(inc));
        var p=u*Math.Cos(arg)+v*Math.Sin(arg);var q=v*Math.Cos(arg)-u*Math.Sin(arg);
        var orbit=new CoastArc(new State(p*(a*(1-e)),q*Math.Sqrt(Mu*(1+e)/(a*(1-e)))),Mu);
        State x=orbit.At(ut-Element(save,"EPH")+Element(save,"MNA")*orbit.Period/(2*Math.PI));
        Check(Math.Abs(x.R.Len-(vall?6200043.669:6200611.904))<1,"save UT");
        clock=ut;return x;
    }
    static MoonStart Saved(){
        double ut;var x=ExitState(out ut);
        return MoonStart.FromExit(x,ut,1505.13723687559,Mu,Park,22960354,"after1");
    }
    static int Main(){try{Run();return 0;}catch(Exception e){Console.WriteLine(e.Message+" "+e.StackTrace);return 1;}}
    static double maxPatch,maxPe,maxSpeed;
    static State Propagate(State s,double mu,double dt,double step){
        return FiniteBurn.Integrate(s,mu,new Power{Thrust=0,Isp=350,Mass=30},new V3(),dt,(int)Math.Ceiling(dt/step));
    }
    static void Verify(MoonPlan z,World m,double height,double until){
        Check(z.Total>0&&z.Depart>=z.Start.UT&&z.Entry>z.Depart&&z.Arrival>z.Entry&&z.Arrival<until,"timeline");
        Check(z.MinR>=Safe&&z.MaxR<SOI,"transfer bounds");
        if(z.HoldAp>0){
            State s=z.Start.At;
            var v=s.V.Unit*Math.Sqrt(2*Mu/(s.R.Len*(1+s.R.Len/z.HoldAp)));
            Check(Math.Abs((v-s.V).Len-z.Prep)<.0001,"holding burn");
            var at=Propagate(new State(s.R,v),Mu,z.Depart-z.Start.UT,1.5);
            Check((at.R-z.From.R).Len<1&&(at.V-z.From.V).Len<.002,"departure continuity");
        }
        var end=Propagate(new State(z.From.R,z.From.V+z.Injection),Mu,z.Entry-z.Depart,2);
        var body=m.At(z.Entry);
        var rel=new State(end.R-body.R,end.V-body.V);
        double miss=(rel.R-z.In.R).Len;
        Check(miss<1&&Math.Abs(rel.R.Len-m.Soi)<1&&rel.R.Dot(rel.V)<0,"SOI mismatch "+miss);
        var atPe=Propagate(rel,m.Mu,z.Arrival-z.Entry,.4);
        double err=Math.Abs(atPe.R.Len-m.Radius-height);
        double speed=(atPe.V-z.AtPeri.V).Len;
        maxPatch=Math.Max(maxPatch,miss);maxPe=Math.Max(maxPe,err);maxSpeed=Math.Max(maxSpeed,speed);
        Check(err<2&&speed<.02,"arrival mismatch "+err+" "+speed);
        var circle=new CoastArc(new State(atPe.R,atPe.V+z.Brake),m.Mu);
        Check(circle.Energy<0&&Math.Abs(circle.Peri-m.Radius-height)<20&&
             Math.Abs(-2*m.Mu/circle.Energy-circle.Peri-m.Radius-height)<20,"circularization");
    }
    static void Run(){
        System.Threading.Thread.CurrentThread.CurrentCulture=CultureInfo.InvariantCulture;
        World[] moons=File.ReadLines("Records/Capture/moons.csv").Skip(1).Select(x=>Body(x.Split(','))).ToArray();
        var route=NavRecord.Unpack(File.ReadAllText("Records/J5Live/tour.txt").Trim()).Route;
        var source=MoonStart.FromTour(route);
        var saved=Saved();
        // Replay a co-departing variant all the way from its last moon's SOI exit.
        var via=NavRecord.Unpack(File.ReadAllText("Records/J5Live/tour.txt").Trim()).Route;
        var patches=File.ReadLines("Records/Capture/passes.csv").Where(x=>x.StartsWith("passive-Tylo-Laythe,"))
            .Select(line=>line.Split(',')).ToArray();
        via.Moons=patches.Skip(1).Select(f=>new Passage{Body=moons.First(b=>b.Name==f[1]),
            Entry=double.Parse(f[2]),Peri=double.Parse(f[3]),Exit=double.Parse(f[4]),Radius=double.Parse(f[5]),
            In=new State(Read(f,7),Read(f,10)),Out=new State(Read(f,13),Read(f,16))}).ToArray();
        via.Stops.Last().Peri=double.Parse(patches[0][3]);via.Trim=double.Parse(patches[0][22]);
        var same=MoonStart.Arrivals(route,new List<Tour>{via,route,via},true);
        Check(same.Length==2&&MoonStart.Arrivals(via,new List<Tour>{route},false).Length==1,"arrival selection");
        var assist=same[1];
        var refPe=File.ReadLines("Records/Capture/incoming.csv").First().Split(',');
        Check((assist.At.R-Read(refPe,4)).Len<2,"assisted periapsis");
        via.Stops[0].Peri+=90;
        Check(MoonStart.Arrivals(route,new List<Tour>{via},true).Length==1,"window mismatch");
        var atm=File.ReadLines("Records/J5A/air.csv").Select(s=>s.Split(',').Select(double.Parse).ToArray()).ToArray();
        var temp=atm.Select(a=>a[2]+a[3]*30).ToArray();
        var rho=atm.Select((a,i)=>a[1]*1000/(J5Drag.Gas*temp[i])).ToArray();
        var model=new EntryMath(6000000,Mu,200000,SOI,new V3(0,0,2*Math.PI/36000),rho,31045.22,source.Incoming,250000,J5Drag.Profile(temp,200000));
        var vall=moons.First(m=>m.Name=="Vall");
        var compare=new MoonSearch(Mu,Safe,SOI,moons,vall,100000,source.UT+12*21600,source);
        var nominal=compare.AirStart(model,source.Incoming,source.InUT,source.Paid,6000000,200000,Park);
        var calibrated=compare.AirStart(model,source.Incoming,source.InUT,source.Paid,6000000,200000,Park,route);
        double finite=MoonSearch.J5Departure(route);
        Console.WriteLine("QL-J5A two burns median {0:F3}, impulsive {1:F3}, flight 1505.820 m/s",finite,route.First);
        Check(Math.Abs(finite-1505.82031)<5&&MoonSearch.J5Departure(via)==0,"departure allowance");
        Check(nominal.ReferenceExit==null&&calibrated.ReferenceExit!=null&&nominal.UT==calibrated.UT&&
            nominal.AirPe==calibrated.AirPe&&nominal.Paid==calibrated.Paid,"reference changed nominal plan");
        Check(!MoonSearch.MatchesReference(source.Incoming,Mu,6000000,200000,Park+100000,
              model.Predict(nominal.AirPe),source.Paid),"calibration outside corridor");
        compare.Air=()=>calibrated;
        compare.Run();
        var choice=compare.Best.First(z=>z.Start==calibrated&&z.Kind=="椭圆调相");
        Check(!compare.Best.Any(z=>z.Start==calibrated.ReferenceExit)&&choice.ReferenceTotal>0&&
              !compare.Options(choice.Total-1).Contains(choice),"reference leaked into budget");
        double observed=3509.13325080211;
        Check(Math.Abs(choice.ReferenceTotal-observed)<10&&Math.Abs(choice.Total-observed)>100,"Vall preview comparison");
        Console.WriteLine("Vall nominal {0:F3}, QL-J5A reference {1:F3}, flight {2:F3} m/s",choice.Total,choice.ReferenceTotal,observed);
        bool reject=false;
        try{new MoonSearch(Mu,Safe,SOI,moons,vall,1000,source.UT+10,source);}catch(ArgumentException){reject=true;}
        Check(reject,"unsafe altitude");
        var stop=new MoonSearch(Mu,Safe,SOI,moons,vall,100000,source.UT+1000,source){Cancel=true};
        stop.Run();Check(stop.Done&&stop.Best.Count==0,"cancel");
        var late=new MoonSearch(Mu,Safe,SOI,moons,vall,100000,source.UT+10,source);
        late.Run();Check(late.Error!=null&&late.Best.Count==0,"deadline");
        var hazard=vall.At(source.UT);
        Check(!late.Clear(hazard,source.UT,100,null,hazard.R.Len),"unplanned SOI not blocked");
        int n=0;
        using(var file=new StreamWriter("Records/Satellite/routes.csv")){
            file.WriteLine("target,source,mode,paid,prep,inject,brake,total,timeDaysFromReference,holdApKm,departUT,entryUT,captureUT,soiErrorM,airAimKm,dx,dy,dz");
            foreach(var m in moons){
                bool outer=m.Name=="Pol"||m.Name=="Bop";
                double until=source.UT+(outer?48:12)*21600;
                var job=new MoonSearch(Mu,Safe,SOI,moons,m,100000,until,outer?new[]{saved}:new[]{source,saved,assist});
                if(!outer)job.Air=()=>job.AirStart(model,source.Incoming,source.InUT,source.Paid,6000000,200000,Park);
                job.Run();
                Check(job.Done&&job.Progress==100&&job.Error==null&&job.AirNote==null,m.Name+" "+job.Error+" "+job.AirNote);
                Check(job.Options(1).Count==0,"budget");
                double prev=double.PositiveInfinity;
                foreach(var p in job.Options(5157.85)){
                    Check(p.Total<=5157.85&&p.Arrival<prev,"dominated alternative");prev=p.Arrival;
                }
                foreach(var z in job.Best){
                    Verify(z,m,100000,until);n++;
                    file.WriteLine(string.Join(",",new object[]{m.Name,z.Start.Label,z.Kind,z.Start.Paid,z.Prep,z.Injection.Len,
                        z.Brake.Len,z.Total,(z.Arrival-source.UT)/21600,z.HoldAp>0?(z.HoldAp-6000000)/1000:0,z.Depart,z.Entry,
                        z.Arrival,z.Error,z.Start.AirPe/1000,z.Injection.X,z.Injection.Y,z.Injection.Z}));
                }
                var best=job.Best.First(z=>z.Start==saved);
                var low=job.Best.Find(z=>z.Start==saved&&z.Kind=="先圆化");
                if(!outer){
                    Check(low!=null&&best.Total<low.Total&&best.Total<5157.85,"no gain");
                    Check(job.Best.Any(z=>z.Start==assist)&&job.Best.Any(z=>z.Start.AirPe>0)&&job.Best.Any(z=>z.Start==source),"missing family");
                }
                Console.WriteLine("{0} best {1:F2} circular-first {2:F2} saving {3:F2} hold ap {4:F2} km",m.Name,best.Total,
                    low==null?double.NaN:low.Total,low==null?double.NaN:low.Total-best.Total,(best.HoldAp-6000000)/1000);
            }
        }
        Console.WriteLine("RK4 verified {0} routes, max SOI {1:F5} m, capture {2:F5} m, velocity {3:F7} m/s",n,maxPatch,maxPe,maxSpeed);
    }
}
