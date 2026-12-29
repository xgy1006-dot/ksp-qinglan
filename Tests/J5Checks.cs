using System;
using System.IO;
using System.Globalization;
using System.Linq;
using QingLan.Transfers;
class J5Checks
{
    const string Dir="Records/J5A/";
    const double Mu=282528004209995,R=6000000,Goal=6250000,Top=200000,Ve=350*9.80665;
    static void Need(bool ok,string why){if(!ok)throw new Exception(why);}
    static double N(string x){return double.Parse(x);}
    static void Ascent(){
        var parts=File.ReadLines(Dir+"stack.csv").Skip(1).Select(x=>x.Split(',')).Select(a=>
            new PadPart{Parent=int.Parse(a[2]),Stage=int.Parse(a[4]),Action=(PadAction)Enum.Parse(typeof(PadAction),a[5]),
                Mass=N(a[6]),Fuel=N(a[7]),Ox=N(a[8]),Thrust=N(a[9]),Isp=N(a[10]),Sea=N(a[11]),X=N(a[12]),Z=N(a[13])}).ToArray();
        var s=LaunchStack.Read(parts,4);
        Need(s.Stages.Count==3&&Math.Abs(s.Stages[2].Start-48.13)<.001&&Math.Abs(s.Stages[2].Fuel-37.42)<.001,"stack");
        var p=AscentMath.Optimize(s,90000);
        int ok=0;
        foreach(double drag in new[]{.8,1,1.2,1.4,1.5})
        foreach(double power in new[]{.97,1,1.02})
        foreach(double lag in new[]{.3,.7,1.1}){
            var a=AscentMath.Simulate(s,p,.20,drag,power,lag);
            if(a!=null&&a.Final==1&&Math.Abs(a.Ap-90000)<2000&&a.PeakG<3.6)ok++;
        }
        Console.WriteLine("Generic ascent envelope {0}/45, final stage {1} turn {2} scale {3} slope {4} parking {5:F1} upper dV {6:F2}",ok,p.Final,p.Turn,p.Scale,p.Slope,p.Ap,s.Stages[2].DV);
        Need(ok>=40,"ascent");
    }
    static double[][] data;
    static EntryMath Model(State x,double mass,double bias,double angle){
        var temp=data.Select(a=>a[2]+a[3]*bias).ToArray();
        var rho=data.Select((a,i)=>a[1]*1000/(J5Drag.Gas*temp[i])).ToArray();
        return new EntryMath(R,Mu,Top,2455985185,new V3(0,0,2*Math.PI/36000),rho,mass,x,250000,
            J5Drag.Profile(temp,Top,angle*Math.PI/180));
    }
    static void Repeat(EntryMath model,EntryPass p,double band,double spent,double mass,string route){
        double cost=spent;
        var engine=new Power{Mass=48.13*Math.Exp(-spent/Ve),Thrust=250,Isp=350};
        using(var f=new StreamWriter(Dir+route+"-"+band.ToString("F2")+".csv")){
            f.WriteLine("pass,aimPe,minHeight,ap,q,g,heat,spent,lift,close,total,leftKg,prepare_s");
            for(int k=1;k<=6;k++){
                var coast=new CoastArc(p.Exit,Mu);
                double t=coast.Period*.5-coast.Time;
                var ap=coast.At(t);
                var trim=EntryMath.TrimCosts(p.Exit,Mu,Goal,engine);
                double total=cost+trim[0]+trim[1];
                f.WriteLine(string.Join(",",new object[]{k,p.Pe,p.Minimum,p.Ap,p.Q,p.G,p.HeatIndex,cost,trim[0],trim[1],total,48130*Math.Exp(-total/Ve)-10710,t}));
                var next=model.NextPass(ap,engine.Mass*1000/mass,band);
                if(next==null)break;
                var dv=EntryMath.AtApsis(ap,Mu,R+next.Pe);
                var after=new CoastArc(new State(ap.R,ap.V+dv),Mu);
                var burn=FiniteBurn.Solve(t,dv,engine,Mu,u=>coast.At(u),u=>after.At(u-t));
                Need(burn.Start>60,"no turn");
                var end=FiniteBurn.Integrate(coast.At(burn.Start),Mu,engine,burn.Impulse.Unit,burn.Duration,100);
                var orbit=new CoastArc(end,Mu);
                Need(Math.Abs(orbit.Peri-R-next.Pe)<10,"retarget drift");
                cost+=burn.Impulse.Len;engine.Mass*=Math.Exp(-burn.Impulse.Len/Ve);
                var actual=orbit.At(-orbit.Time);
                var actualAp=orbit.At(.5*orbit.Period-orbit.Time);
                p=model.FromApoapsis(actualAp,actual.R.Len-R,1,engine.Mass*1000/mass);
                Need(p.Outcome==EntryOutcome.Captured,"lost");
            }
        }
    }
    static void Sweep(State x,string route,EntryMath nominal,double mass,double pe,double spent)
    {
        int valid=0,miss=0;
        using(var f=new StreamWriter(Dir+route+"-sweep.csv")){
            f.WriteLine("bias,scale,aimError,pass,ap,q,g,outcome,total");
            foreach(double bias in new[]{-20,0,15,30,45})
            foreach(double scale in new[]{.9,1,1.1})
            foreach(int off in new[]{-10,10}){
                int latitude=bias==-20?70:bias==0?58:bias==15?45:0;
                double estimate=N(File.ReadLines(Dir+"latitude.csv").Skip(latitude).First().Split(',')[1]);
                nominal=Model(x,mass,estimate,0);
                pe=nominal.CircularPlan(22960354,.30).Nominal.Pe;
                var real=Model(x,mass,bias,1);
                var p=real.Predict(pe+off,scale);
                double q=p.Q,g=p.G,used=spent;
                int count=1;
                var engine=new Power{Mass=mass/1000,Thrust=250,Isp=350};
                for(;count<5;count++){
                    if(p.Outcome!=EntryOutcome.Captured||p.Ap+R>22960354)break;
                    var coast=new CoastArc(p.Exit,Mu);
                    var ap=coast.At(coast.Period*.5-coast.Time);
                    var next=nominal.NextPass(ap,engine.Mass*1000/mass,.30);
                    if(next==null)break;
                    var dv=EntryMath.AtApsis(ap,Mu,R+next.Pe);
                    used+=dv.Len;engine.Mass*=Math.Exp(-dv.Len/Ve);
                    p=real.FromApoapsis(ap,next.Pe+off,scale,engine.Mass*1000/mass);
                }
                string result=p.Ap+R>=22960354?"outside":p.Outcome.ToString();
                if(result=="Captured"){
                    var trim=EntryMath.TrimCosts(p.Exit,Mu,Goal,engine);
                    used+=trim[0]+trim[1];valid++;
                }else{miss++;used=double.NaN;}
                f.WriteLine(string.Join(",",new object[]{bias,scale,off,count,p.Ap,q,g,result,used}));
            }
        }
        Console.WriteLine("{0} sensitivity {1} reached {2} out of corridor",route,valid,miss);
        Need(valid==30,"nominal corridor failure");
    }
    static int Main(){
        System.Threading.Thread.CurrentThread.CurrentCulture=CultureInfo.InvariantCulture;
        try{
            Ascent();
            data=File.ReadLines(Dir+"air.csv").Select(s=>s.Split(',').Select(N).ToArray()).ToArray();
            foreach(double m in new[]{6.0,8,10,12})Console.WriteLine("Mach {0} shield {1:F3} stack {2:F3}",m,J5Drag.FaceSum(m,0,1,2),J5Drag.FaceSum(m,0,0,16));
            using(var f=new StreamWriter(Dir+"compare.csv")){
                f.WriteLine("route,band,mass,pe,ap,q,g,cda,aim,lift,close,total,leftKg,errPe,errAp,peakHeight,weakAp,strongAp,worstTotal,heat");
                foreach(string route in new[]{"direct","passive"}){
                    var d=File.ReadLines("Records/Passive/routes.csv").First(s=>s.StartsWith(route+",Jool,")).Split(',').Skip(8).Take(6).Select(N).ToArray();
                    var x=new State(new V3(d[0],d[1],d[2]),new V3(d[3],d[4],d[5]));
                    double spent=N(File.ReadLines("Records/Capture/saved.csv").First(s=>s.StartsWith(route+",")).Split(',')[1]);
                    double mass=48130*Math.Exp(-spent/Ve);
                    var model=Model(x,mass,30,0);
                    foreach(double band in new[]{.05,.1,.15,.20,.25,.30,.35,.40}){
                        EntryPlan p;
                        try{p=model.CircularPlan(22960354,band);
                            model=Model(x,mass*Math.Exp(-p.AeroAim/Ve),30,0);p=model.CircularPlan(22960354,band);}catch(InvalidOperationException ex){Console.WriteLine(route+" reject "+band+" "+ex.Message);continue;}
                        var engine=new Power{Mass=mass/1000*Math.Exp(-p.AeroAim/Ve),Thrust=250,Isp=350};
                        if(band==.3)Sweep(x,route,model,mass*Math.Exp(-p.AeroAim/Ve),p.Nominal.Pe,spent+p.AeroAim);
                        if(band>=.20&&band<=.30)Repeat(model,p.Nominal,band,spent+p.AeroAim,mass*Math.Exp(-p.AeroAim/Ve),route);
                        double worst=0;
                        foreach(var a in new[]{p.Weak,p.Strong,p.Nominal}){
                            var trim=EntryMath.TrimCosts(a.Exit,Mu,Goal,engine);
                            double total=spent+p.AeroAim+trim[0]+trim[1];
                            worst=Math.Max(worst,total);
                            if(a!=p.Nominal)continue;
                            double left=48130*Math.Exp(-total/Ve)-10710;
                            Console.WriteLine("{0} {1} pe {2:F3} ap {3:F0} q {4:F2} g {5:F2} CdA {6:F1} dV {7:F2} left {8:F0} worst {9:F2}",route,band,a.Pe/1e3,a.Ap/1e3,a.Q,a.G,a.PeakArea,total,left,worst);
                            f.WriteLine(string.Join(",",new object[]{route,band,mass,a.Pe,a.Ap,a.Q,a.G,a.PeakArea,p.AeroAim,trim[0],trim[1],total,left,trim[2],trim[3],a.AtPeakG,p.Weak.Ap,p.Strong.Ap,worst,a.HeatIndex}));
                        }
                    }
                }
            }
            return 0;
        }catch(Exception e){Console.WriteLine(e);return 1;}
    }
}
