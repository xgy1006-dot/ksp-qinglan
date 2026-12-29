using System;
using System.IO;
using System.Globalization;
using System.Linq;
using QingLan.Transfers;
class MissionChecks
{
    static void Check(bool ok,string why){if(!ok)throw new Exception(why);}
    static int accepted,rejected;
    static void Reject(Action call)
    {
        try{call();}catch(InvalidOperationException){rejected++;return;}
        throw new Exception("incorrect transition accepted");
    }
    static MissionBook Local()
    {
        var b=new MissionBook("Kerbin",true);
        b.Add(Job.Launch,"Kerbin",90000);
        b.Add(Job.Orbit,"Kerbin",140000);
        b.Add(Job.Moon,"Mun",20000);
        b.Add(Job.Land,"Mun");
        return b;
    }
    static void Sequence()
    {
        Check(new AeroConfig(true,80).Coefficient(28)==350&&new AeroConfig(false,350).Coefficient(31)==350,"beta conversion");
        Check(new MissionLeg(Job.Tour,"Kerbin","Jool",250000).CanAerocapture(200000,false)
            &&!new MissionLeg(Job.Tour,"Kerbin","Jool",250000).CanAerocapture(200000,true)
            &&!new MissionLeg(Job.Tour,"Kerbin","Jool",250000,16960354).CanAerocapture(200000,false)
            &&!new MissionLeg(Job.Orbit,"Duna","Duna",80000).CanAerocapture(50000,false)
            &&new MissionLeg(Job.Moon,"Jool","Laythe",70000).CanAerocapture(50000,true)
            &&!new MissionLeg(Job.Moon,"Jool","Laythe",53000).CanAerocapture(50000,false)
            &&!new MissionLeg(Job.Moon,"Kerbin","Mun",30000).CanAerocapture(0,false),"aero eligibility");
        var joint=new MissionBook("Kerbin",true);
        joint.Add(Job.Joint,"Vall",100000);
        joint.Add(Job.Orbit,"Vall",25000);
        joint.Add(Job.Land,"Vall");
        joint.Begin("Kerbin");
        joint.Advance(true,"Vall",99998,100001,11,false);
        Check(joint.Next.Kind==Job.Orbit&&joint.Next.From=="Vall","joint handover");
        var shortLeg=new MissionBook("Jool",false);
        shortLeg.Add(Job.Joint,"Vall",100000);
        Reject(()=>shortLeg.Add(Job.Joint,"Tylo",100000));
        shortLeg.Begin("Jool");
        Reject(()=>shortLeg.Advance(true,"Jool",100000,100000,0,false));
        Check(shortLeg.Closed&&!shortLeg.Complete,"joint wrong SOI");
        var b=Local();
        Reject(()=>b.Add(Job.Meet,"Mun"));
        b.Undo();b.Add(Job.Land,"Mun");
        Reject(()=>b.Begin("Duna"));
        b.Begin("Kerbin");Reject(()=>b.Undo());
        b.Advance(true,"Kerbin",90100,90250,.1,false);
        b.Advance(true,"Kerbin",139990,140020,.1,false);
        b.Advance(true,"Mun",19992,20036,97,false);
        b.Advance(true,"Mun",0,0,97,true);
        Check(b.Complete&&!b.Running,"finish");accepted++;
        Reject(()=>b.Advance(true,"Mun",0,0,0,true));
        var rng=new Random(445);
        foreach(string body in new[]{"Tylo","Vall"}){
            foreach(double ap in new[]{250000,16960354.188867}){
                for(int i=0;i<120;i++){
                    var j=new MissionBook("Kerbin",i%2==0);
                    j.Add(Job.Tour,"Jool",250000,ap);
                    j.Add(Job.Moon,body,25000);
                    j.Add(Job.Land,body);
                    j.Begin("Kerbin");
                    j.Advance(true,"Jool",250000-rng.Next(1000),ap+rng.Next(1000),12,false);
                    j.Advance(true,body,25000-rng.Next(140),25000+rng.Next(140),rng.Next(180),false);
                    j.Advance(true,body,0,0,0,true);
                    Check(j.Complete,"multi-stage");accepted++;
                }
            }
        }
        var meet=new MissionBook("Kerbin",false);
        meet.Add(Job.Orbit,"Kerbin",150000);meet.Add(Job.Meet,"Kerbin");meet.Begin("Kerbin");
        meet.Advance(true,"Kerbin",149990,150001,.1,false);
        meet.Advance(true,"Kerbin",151000,172000,15,false);Check(meet.Complete,"meet");accepted++;
        for(int stage=0;stage<4;stage++){
            for(int k=0;k<4;k++){
                var line=Local();line.Begin("Kerbin");
                for(int j=0;j<stage;j++){
                    var item=line.Next;line.Advance(true,item.To,item.Pe,item.Ap,80,false);
                }
                var part=line.Next;
                if(k==3){line.Abort();Reject(()=>line.Begin("Kerbin"));}
                else Reject(()=>line.Advance(k!=0,k==1?"Eve":part.To,1,2,0,false));
                Check(line.Closed&&!line.Running&&!line.Complete&&line.Index==stage,"fail closed");
            }
        }
        var draft=new MissionBook("Kerbin",false);
        Reject(()=>draft.Add(Job.Land,"Kerbin"));Reject(()=>draft.Add(Job.Launch,"Kerbin",90000));
        Reject(()=>draft.Add(Job.Moon,"Kerbin",25000));Reject(()=>draft.Add(Job.Orbit,"Duna",90000));
        Reject(()=>draft.Add(Job.Orbit,"Kerbin",double.NaN));
        for(int i=0;i<6;i++)draft.Add(Job.Orbit,"Kerbin",100000+1000*i);
        Reject(()=>draft.Add(Job.Meet,"Kerbin"));
        Check(MissionBook.Affordable(4200,1200,850)&&!MissionBook.Affordable(3000,1300,2950)
              &&!MissionBook.Affordable(double.NaN,1,0),"budget");
        Console.WriteLine("Queue transitions {0} success, {1} rejected, launch orbit transfer rendezvous landing stop and budget PASS",accepted,rejected);
    }
    static void RecordedTransfer()
    {
        var row=File.ReadLines("Records/MunFlight.csv").Last(s=>s.Contains(",Mun,")).Split(',');
        double pe=double.Parse(row[8]),ap=double.Parse(row[9]),inc=double.Parse(row[15]),mass=double.Parse(row[3]);
        var b=new MissionBook("Kerbin",false);
        b.Add(Job.Moon,"Mun",30000);b.Add(Job.Land,"Mun");b.Begin("Kerbin");
        b.Advance(true,row[13],pe,ap,inc,false);
        Check(b.Next.Kind==Job.Land&&inc>.15,"inclined handover");
        var mun=new AirlessWorld(200000,65138397520.78,138984.3766,(pe+ap)/2,0,null);
        double v=Math.Sqrt(mun.Mu/(mun.Radius+mun.Parking)),i=inc*Math.PI/180;
        // Hypothetical 40% Terrier, unknown longitude and surface. No gear assumed in flight.
        Func<double,LandingRoute> solve=budget=>LandingRoute.Search(mun,0,0,v*Math.Sin(i),24/mass,345,2,
            budget,(x,y)=>850,v*Math.Cos(i));
        var full=solve(1500);
        bool blocked=false;
        try{solve(583.18);}catch(InvalidOperationException){blocked=true;}
        Check(blocked&&full.Path.Total>583.18,"reject depleted Mun lander");
        b.Abort();Check(!b.Complete&&b.Index==1,"keep capture result");
        Console.WriteLine("Mun historical orbit {0:F2}/{1:F2} inc {2:F4}, representative descent {3:F2} m/s > 583.18 rejected",pe,ap,inc,full.Path.Total);
    }
    static void Air()
    {
        var density=File.ReadAllLines("Records/Entry/density.csv").First(s=>s.StartsWith("Jool,")).Split(',').Skip(1).Select(double.Parse).ToArray();
        int count=0;
        using(var stress=new StreamWriter("Records/Mission/sensitivity.csv")){
        stress.WriteLine("route,mass_kg,area_m2,beta,plan,using_350_outcome,using_350_ap");
        Directory.CreateDirectory("Records/Mission");
        using(var output=new StreamWriter("Records/Mission/circle.csv"))
        using(var f=new StreamWriter("Records/Mission/entry.csv")){
        output.WriteLine("route,beta,pe,aim,ap,raise,g,q,lift,close,total,min_saving,err_pe,err_ap");
        f.WriteLine("route,beta,pe,vacuum,aim,raise,net,worst,ap,min_ap,max_ap,g,peak_speed");
        foreach(var row in File.ReadAllLines("Records/Passive/routes.csv").Skip(1).Select(s=>s.Split(','))
              .Where(a=>a[1]=="Jool"&&(a[0]=="direct"||a[0]=="passive"))){
            var d=row.Skip(8).Take(6).Select(double.Parse).ToArray();
            var entry=new State(new V3(d[0],d[1],d[2]),new V3(d[3],d[4],d[5]));
            double cost=double.Parse(File.ReadLines("Records/Capture/elliptical.csv").First(s=>s.StartsWith(row[0]+",")).Split(',')[1]);
            double mass=48130*Math.Exp(-cost/(350*9.80665));
            Func<double,EntryMath> proxy=k=>new EntryMath(density[1],density[0],density[2],2455985185,new V3(0,0,density[3]),density.Skip(4).ToArray(),k,entry,250000);
            var refPe=proxy(350).CircularPlan(22960354).Nominal.Pe;
            foreach(double area in new[]{Math.PI*1.25*1.25,10,20,40,80,100,120}){
                double k=mass/area;
                string status="candidate";
                try{proxy(k).CircularPlan(22960354);}catch(InvalidOperationException){status="fallback";}
                var bad=proxy(k).Predict(refPe);
                stress.WriteLine(string.Join(",",new object[]{row[0],mass,area,k,status,bad.Outcome,bad.Ap}));
                if(area<5)Check(status=="fallback"&&bad.Outcome!=EntryOutcome.Captured,"compact stage must be rejected");
            }
            foreach(double beta in new[]{125,350,800,new AeroConfig(true,80).Coefficient(mass/1000)}){
                var model=new EntryMath(density[1],density[0],density[2],2455985185,new V3(0,0,density[3]),density.Skip(4).ToArray(),beta,entry,250000);
                var c=model.CircularPlan(22960354);
                var n=c.Nominal;
                double spent=double.Parse(File.ReadLines("Records/Capture/elliptical.csv").First(s=>s.StartsWith(row[0]+",")).Split(',')[1]);
                var power=new Power{Mass=48.13*Math.Exp(-(spent+c.AeroAim)/(350*9.80665)),Thrust=250,Isp=350};
                double worst=double.PositiveInfinity;
                foreach(var p in new[]{c.Strong,c.Weak,n}){
                    var burns=EntryMath.TrimCosts(p.Exit,density[0],density[1]+250000,power);
                    worst=Math.Min(worst,c.Vacuum+c.VacuumAim-c.AeroAim-burns[0]-burns[1]);
                    Check(Math.Max(Math.Abs(burns[2]),Math.Abs(burns[3]))<100&&worst>0,"circle residual");
                    if(p!=n)continue;
                    double total=spent+c.AeroAim+burns[0]+burns[1];
                    output.WriteLine(string.Join(",",new object[]{row[0],beta,n.Pe,c.AeroAim,n.Ap,n.Lift,n.G,n.Q,burns[0],burns[1],total,worst,burns[2],burns[3]}));
                    Console.WriteLine("CIRC {0} {1} total {2:F2} worst saving {3:F2} lift {4:F2} close {5:F2} error {6:F3}/{7:F3} m",row[0],beta,total,worst,burns[0],burns[1],burns[2],burns[3]);
                }
                Reject(()=>model.CircularPlan(density[1]+255000));
                Reject(()=>model.CircularPlan(density[1]+n.Ap-10));
                var solution=model.Solve(16960354.188867);
                var a=solution.Nominal;
                var start=new State(entry.R,entry.V+model.Aim(a.Pe));
                var approach=new CoastArc(start,density[0]);
                var actual=approach.At(-approach.AtRadius(density[1]+density[2])-approach.Time);
                var desired=model.Boundary(a.Pe);
                Check((actual.R-desired.R).Len<1&&(actual.V-desired.V).Len<.005,"independent entry state");
                Check(Math.Abs(solution.Net-(solution.Vacuum+solution.VacuumAim-solution.AeroAim-a.Lift))<.005&&
                    solution.Net>0&&(!solution.Bound||solution.WorstNet<=solution.Net),"matched budget");
                Console.WriteLine("{0} beta {1} pe {2:F3} km vacuum {3:F2} aim {4:F3} raise {5:F2} net {6:F2} worst {7:F2} peak {8:F2}g ap range {9:F0}..{10:F0} km",
                    row[0],beta,a.Pe/1000,solution.Vacuum+solution.VacuumAim,solution.AeroAim,a.Lift,solution.Net,solution.WorstNet,a.G,
                    solution.Strong.Ap/1000,solution.Weak.Ap/1000);
                f.WriteLine(string.Join(",",new object[]{row[0],beta,a.Pe,solution.Vacuum+solution.VacuumAim,
                    solution.AeroAim,a.Lift,solution.Net,solution.WorstNet,a.Ap,solution.Strong.Ap,solution.Weak.Ap,a.G,a.PeakSpeed}));
                count++;
            }
        }
        }
        }
        Check(count==8,"case count");
        Console.WriteLine("8 circular plans, 24 finite trims, 16 corridor rejections and 14 area sensitivity cases PASS");
    }
    static void Sweep()
    {
        int total=0,reject=0;
        double worst=0;
        foreach(var line in File.ReadAllLines("Records/Entry/density.csv")){
            var a=line.Split(',');
            string name=a[0];
            var d=a.Skip(1).Select(double.Parse).ToArray();
            double mu=d[0],r=d[1],top=d[2],goal=top+(name=="Jool"?50000:20000);
            double soi=name=="Laythe"?3723645:name=="Jool"?2455985185.0:name=="Duna"?47921949:name=="Eve"?85109365:84159286;
            double limit=name=="Jool"?22960354:name=="Duna"?2300000:name=="Kerbin"?9500000:soi*.95;
            int ok=0;
            for(int i=0;i<6;i++){
                double beta=new[]{125,350,800}[i%3],angle=i<3?.2:2.85;
                double vinf=name=="Jool"?2200:name=="Duna"?750:1400;
                double rp=r+goal,dist=soi*.94,vt=rp/dist*Math.Sqrt(vinf*vinf+2*mu/rp);
                var input=new State(new V3(dist,0,0),new V3(-Math.Sqrt(vinf*vinf+2*mu/dist-vt*vt),vt*Math.Cos(angle),vt*Math.Sin(angle)));
                var model=new EntryMath(r,mu,top,soi,new V3(0,0,d[3]),d.Skip(4).ToArray(),beta,input,goal);
                total++;
                EntryPlan p;
                try{p=model.CircularPlan(limit);}
                catch(InvalidOperationException e){Console.WriteLine("Fallback {0} {1} {2}",name,i,e.Message);reject++;continue;}
                Check(p.Bound&&p.WorstNet>0,"invalid safe case");
                foreach(var pass in new[]{p.Nominal,p.Strong,p.Weak}){
                    var costs=EntryMath.TrimCosts(pass.Exit,mu,r+goal,new Power{Thrust=250,Mass=30,Isp=350});
                    worst=Math.Max(worst,Math.Max(Math.Abs(costs[2]),Math.Abs(costs[3])));
                    Check(costs[0]+costs[1]+p.AeroAim<p.Vacuum+p.VacuumAim,"loss");
                }
                ok++;
            }
            Console.WriteLine("{0} preflight candidate {1}/6",name,ok);
        }
        Console.WriteLine("{0} synthetic, {1} fallback, worst abs radius error {2:F3} m",total,reject,worst);
        Check(total==30&&reject<total&&worst<900,"sweep");
    }
    static int Main()
    {
        System.Threading.Thread.CurrentThread.CurrentCulture=CultureInfo.InvariantCulture;
        try{Sequence();RecordedTransfer();Air();Sweep();return 0;}catch(Exception ex){Console.WriteLine(ex.Message+" "+ex.StackTrace);return 1;}
    }
}
