using System;
using System.Collections.Generic;
using System.Linq;
using System.Globalization;
using System.IO;
using System.Threading.Tasks;
using QingLan.Transfers;

partial class GeneralChecks {
    const string Dir="Tests/AeroGeneral/";
    static string folder="Records/AeroCapture/General/";
    static double N(string s){return double.Parse(s,CultureInfo.InvariantCulture);}
    static IEnumerable<string[]> Read(string file){return File.ReadLines(Dir+file+".csv").Skip(1).Where(x=>x.Length>0).Select(x=>x.Split(','));}
    static BrakeVehicle Vehicle(string[] row){
        var parts=new List<ThermalPart>();
        foreach(var a in Read("parts").Where(s=>s[0]==row[0])){
            double kg=N(a[3]),c=kg*800*N(a[6]),skin=N(a[7]);
            for(int j=1;j<=int.Parse(a[2]);j++)
                parts.Add(new ThermalPart{Id=a[1]+"-"+j,Kg=kg,CoreLimit=N(a[4]),SkinLimit=N(a[5]),
                    SkinCapacity=c*skin,CoreCapacity=c*(1-skin),Face=N(a[8]),Radiator=N(a[9]),
                    Exposure=N(a[10]),Emissivity=N(a[11]),Conductance=N(a[12]),Initial=N(a[13]),SourceW=N(a[14])});
        }
        return new BrakeVehicle{Name=row[0],Shield=row[1],Dry=parts.Sum(p=>p.Kg)/1000,Area=N(row[3]),Parts=parts.ToArray(),
            Engine=new Power{Mass=N(row[2]),Thrust=N(row[4]),Isp=N(row[5])}};
    }
    static AtmosphereTable Body(string[] input){
        var lines=File.ReadAllLines(Dir+input[0]+".csv");
        var x=lines[0].Split(',');
        return new AtmosphereTable{Name=x[0],Mu=N(x[1]),Radius=N(x[2]),Top=N(x[3]),Spin=new V3(0,0,N(x[4])),
            Soi=N(x[5]),Outer=N(input[1]),Density=lines.Skip(2).Select(s=>N(s.Split(',')[3])).ToArray()};
    }
    class Case {
        internal string Name,Type;
        internal AtmosphereTable Body;
        internal BrakeVehicle Ship;
        internal BrakeLimits L;
        internal State Start;
        internal BrakeResult Result;
        internal AeroFeasibility Solver(){return new AeroFeasibility(Body,Ship,Start,L);}
    }
    static Case Make(string[] body,BrakeVehicle v,string[] scenario){
        var b=Body(body);
        // Optional historical control, confined to the fixture. Each gas has its own sound speed.
        var vehicle=Read("vehicles").Single(u=>u[0]==v.Name);
        if(vehicle.Length>6&&vehicle[6]==b.Name+":J5Drag")
            v.CdA=J5Drag.Profile(File.ReadLines(Dir+b.Name+".csv").Skip(2).Select(s=>N(s.Split(',')[2])).ToArray(),b.Top);
        string type=scenario[0];
        bool bound=type=="bound"||type=="circle";
        double goal=b.Top+N(body[3]),ra=b.Radius+goal+b.Radius*N(scenario[1]),rp=b.Radius+goal;
        double inc=N(body[4])*Math.PI/180,vi=N(body[2])*N(scenario[2]);
        if(type=="circle")rp=ra;
        var x=new State(new V3(rp,0,0),new V3(0,Math.Cos(inc),Math.Sin(inc))*
            (bound?EntryMath.Tangent(b.Mu,rp,ra):Math.Sqrt(vi*vi+2*b.Mu/rp)));
        if(!bound){
            var c=new CoastArc(x,b.Mu);
            x=c.At(-c.AtRadius(Math.Min(.94*b.Soi,50*b.Radius)));
        }
        // Optional inertial SI state overrides the synthetic orbit (six extra columns).
        if(scenario.Length>=21)x=new State(new V3(N(scenario[15]),N(scenario[16]),N(scenario[17])),
            new V3(N(scenario[18]),N(scenario[19]),N(scenario[20])));
        var l=new BrakeLimits{Pe=goal,Ap=goal+N(scenario[3]),MinExitAp=goal+1000,MinHeight=.15*b.Top,
            MinExitPe=.12*b.Top,SavingFraction=N(scenario[4]),MaxPasses=int.Parse(scenario[5]),
            Q=N(scenario[6]),G=N(scenario[7]),Speed=N(scenario[8]),Temperature=N(scenario[9]),
            AirSeconds=N(scenario[10]),TotalAir=N(scenario[11]),Duration=N(scenario[12]),Budget=N(scenario[13]),
            Direct=type!="pre",CaptureAps=bound||type=="direct"?new double[0]:
                scenario[14].Split('|').Select(q=>goal+N(q)*b.Radius).ToArray()};
        return new Case{Name=b.Name+"-"+v.Name+"-"+type,Type=type,Body=b,Ship=v,L=l,Start=x};
    }
    static void Row(TextWriter f,params object[] data){
        f.WriteLine(string.Join(",",Array.ConvertAll(data,x=>x==null?"":Convert.ToString(x,CultureInfo.InvariantCulture))));
    }
    static void Output(Case c,TextWriter summary,TextWriter legs,TextWriter components,TextWriter failed){
        var result=c.Result;
        string rejected=string.Join(";",result.Reject.OrderByDescending(p=>p.Value).Select(k=>k.Key+"="+k.Value).ToArray());
        foreach(var p in result.Failures){
            var x=p.Legs.LastOrDefault()??new BrakeLeg();
            Row(failed,c.Name,c.Type=="bound"||c.Type=="circle"?"bound":p.CaptureAp==0?"direct":"pre",p.CaptureAp,p.Offset,p.Later,p.Test,p.Reason,p.Legs.Count,x.Aim,x.Minimum,x.Ap,x.Q,x.G,x.V,x.Stress,x.Critical,x.AirTotal,x.Total);
        }
        var best=result.Minimum;
        foreach(string rank in new[]{"minimum","extra","noGain"}){
            var opt=rank=="minimum"?best:result.Conservative;
            if(rank=="noGain"){
                if(result.Extra!="no-risk-gain")continue;
                opt=result.ByCount[best.N+1];
            }
            if(opt==null&&rank=="extra")continue;
            var m=opt==null?new BrakeOption():opt;
            var t=opt==null?new BrakePath():m.Nominal;
            object[] fields={c.Name,c.Body.Name,c.Ship.Name,c.Ship.Shield,c.Type,c.Ship.Engine.Mass*1000/c.Ship.Area,
                rank,opt==null?"reject":m.Mode,m.N,t.Legs.Count,result.Extra,m.CaptureAp,m.Offset,m.Later,result.Vacuum,
                t.PreDV,t.Spent,t.Saving,t.Remaining,t.Seconds,t.Air,m.Heat,m.Risk,m.WorstQ,m.WorstG,m.Speed,
                m.WorstAir,m.WorstSeconds,m.WorstDV,opt==null?0:m.LeastSaving,opt==null?0:m.Remaining,rejected};
            if(opt==null)for(int j=11;j<fields.Length-1;j++)if(j!=14)fields[j]=null;
            Row(summary,fields);
            if(opt==null)continue;
            int i=0;
            foreach(var p in c.Solver().Profiles(m.CaptureAp,m.Offset,m.N,true,m.Later)){
                if(!p.Passed||p.Legs.Count!=m.Paths[i++].Legs.Count)throw new Exception("non-repeatable");
                foreach(var a in p.Legs){
                    Row(legs,c.Name,rank,p.Test,a.N,a.Aim,a.Minimum,a.Pe,a.Ap,a.Ecc,a.Inclination,a.EnergyIn,a.Energy,a.Q,a.G,a.V,
                        a.Heat,a.Stress,a.Critical,a.SkinPeak,a.CorePeak,a.Seconds,a.AirTotal,a.Coast,a.Elapsed,a.Spent,a.Trim,
                        a.Total,a.Finish,a.FinalPe,a.FinalAp,a.Remaining,a.Reason,p.Vacuum,p.Saving,a.PostHeat);
                    foreach(var z in a.Components)Row(components,c.Name,rank,p.Test,a.N,z.Part.Id,z.StartSkin,z.StartCore,
                        z.PeakSkin,z.PeakCore,z.Ratio,z.Skin,z.Core);
                }
            }
        }
    }
    static void Resolution(Case[] cases){
        using(var w=File.CreateText(folder+"fine.csv")){
            w.WriteLine("case,rank,test,n,success,why,worstHeat,deltaHeat,deltaDV,maxApDiff");
            foreach(var c in cases){
                foreach(var opt in new[]{c.Result.Minimum,c.Result.Conservative}){
                    if(opt==null)continue;
                    var rank=opt==c.Result.Minimum?"minimum":"extra";
                    c.L.Step=.05;int k=0;
                    foreach(var p in c.Solver().Profiles(opt.CaptureAp,opt.Offset,opt.N,false,opt.Later)){
                        var prior=opt.Paths[k++];
                        var ap=p.Legs.Zip(prior.Legs,(x,y)=>Math.Abs(x.Ap-y.Ap)).DefaultIfEmpty(0).Max();
                        Row(w,c.Name,rank,p.Test,p.Legs.Count,p.Passed,p.Reason,p.Heat,p.Heat-prior.Heat,p.Spent-prior.Spent,ap);
                    }
                    c.L.Step=.2;
                }
            }
        }
    }
    static int Main(string[] args){
        System.Threading.Thread.CurrentThread.CurrentCulture=CultureInfo.InvariantCulture;
        try{
            if(args.Length==0)Boundaries();
            if(args.Length==1&&args[0]=="--checks") {Boundaries();return 0;}
            bool parity=args.Length==1&&args[0]=="Parity";
            var cases=(from d in Read("bodies") from v in Read("vehicles") from s in Read("missions")
                      select Make(d,Vehicle(v),s)).Where(c=>args.Length==0||parity||c.Name.Contains(args[0])).ToArray();
            if(cases.Length==0)throw new ArgumentException("no matching cases");
            if(parity)foreach(var c in cases)c.L.SavingFraction=0;
            if(args.Length>0){
                if(args[0].Any(x=>!char.IsLetterOrDigit(x)&&x!='-'))throw new ArgumentException("invalid filter");
                folder+=args[0]+"/";
            }
            Directory.CreateDirectory(folder);
            var sw=System.Diagnostics.Stopwatch.StartNew();
            Parallel.ForEach(cases,new ParallelOptions{MaxDegreeOfParallelism=8},c=>{
                System.Threading.Thread.CurrentThread.CurrentCulture=CultureInfo.InvariantCulture;
                c.Result=c.Solver().Solve();
                var m=c.Result.Minimum;
                Console.WriteLine("{0:F1} {1} {2}",sw.Elapsed.TotalSeconds,c.Name,m==null?
                   string.Join(" ",c.Result.Reject.OrderByDescending(x=>x.Value).Take(3).Select(x=>x.Key+"="+x.Value)):
                   m.Mode+" n="+m.N+" "+c.Result.Extra+" heat="+m.Heat.ToString("F3")+" save="+m.LeastSaving.ToString("F1"));
            });
            using(var summary=File.CreateText(folder+"matrix.csv"))
            using(var legs=File.CreateText(folder+"passes.csv"))
            using(var parts=File.CreateText(folder+"components.csv"))
            using(var failed=File.CreateText(folder+"reject.csv")){
                summary.WriteLine("case,body,vehicle,shield,initial,beta,rank,mode,nCap,nNom,alternative,preAp,offset,later,vacuum,preDV,dv,save,leftT,seconds,air,heatWorst,risk,qWorst,gWorst,speedWorst,airWorst,timeWorst,dvWorst,saveMin,leftMin,rejectCounts");
                legs.WriteLine("case,rank,test,n,aimPe,minHeight,exitPe,exitAp,ecc,incDeg,energyIn,energyOut,qKPa,g,speed,nominalHeat,stressHeat,part,peakSkin,peakCore,air,airTotal,coast,elapsed,dv,trim,closeDV,closeTime,finalPe,finalAp,leftT,whyContinue,vacuum,planSaving,throughTrimHeat");
                parts.WriteLine("case,rank,test,n,id,skinStart,coreStart,skinPeak,corePeak,ratio,skinEnd,coreEnd");
                failed.WriteLine("case,mode,preAp,offset,later,test,reason,n,aimPe,minHeight,ap,q,g,speed,heat,part,airTotal,closeDV");
                foreach(var c in cases)Output(c,summary,legs,parts,failed);
            }
            if(!parity)Resolution(cases);
            Console.WriteLine("screened "+cases.Length+" in "+sw.Elapsed.TotalSeconds+" s");
            return 0;
        }catch(Exception e){Console.WriteLine(e);return 1;}
    }
}
