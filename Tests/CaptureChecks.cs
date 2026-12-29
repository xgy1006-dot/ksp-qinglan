using System;
using System.IO;
using System.Linq;
using System.Collections.Generic;
using System.Globalization;
using QingLan.Transfers;
class CaptureChecks
{
    static readonly Dictionary<string,World> all=new Dictionary<string,World>();
    static double gm;
    static V3 Vec(double[] a,int i){return new V3(a[i],a[i+1],a[i+2]);}
    static State Read(double[] a,int i){return new State(Vec(a,i),Vec(a,i+3));}
    static string Values(params double[] a){return string.Join(",",a.Select(v=>v.ToString("R")));}
    static string Str(State s){return Values(s.R.X,s.R.Y,s.R.Z,s.V.X,s.V.Y,s.V.Z);}
    static void Main(string[] args){
        System.Threading.Thread.CurrentThread.CurrentCulture=CultureInfo.InvariantCulture;
        string folder="Records/Capture/";
        string[] lines=File.ReadAllLines("Flyby/bodies.csv");
        gm=double.Parse(lines.First(v=>v.StartsWith("Sun," )).Split(',')[2]);
        foreach(string row in lines.Skip(1).Concat(File.ReadAllLines(folder+"moons.csv").Skip(1))){
            var f=row.Split(',');string key=f[0];
            if(key=="Sun"||key=="Vessel")continue;
            double[] a=f.Skip(1).Select(double.Parse).ToArray();
            double margin=key=="Jool"?201000:key=="Tylo"?25000:key=="Laythe"?65000:15000;
            bool sat=new[]{"Tylo","Laythe","Vall","Bop","Pol"}.Contains(key);
            if(!sat&&!new[]{"Kerbin","Eve","Duna","Jool"}.Contains(key))continue;
            all[key]=new World(key,a[1],a[2],a[2]+margin,a[3],sat?all["Jool"].Mu:gm,a[0],Read(a,4));
        }
        var h=all["Kerbin"];
        var work=new AssistSearch(h,all["Jool"],new List<World>(),gm,262201000,double.PositiveInfinity,h.Epoch+180,3*h.Period,690000,6250000);
        work.Satellites=new[]{"Tylo","Laythe","Vall","Bop","Pol"}.Select(s=>all[s]).ToArray();
        int ok=0;
        using(var w=new StreamWriter(folder+(args.Length>1?"smoke.csv":"passes.csv"))){
            w.AutoFlush=true;
            w.WriteLine("case,body,entry,peri,exit,rp,turn,inX,inY,inZ,inVX,inVY,inVZ,outX,outY,outZ,outVX,outVY,outVZ,startVX,startVY,startVZ,trim,capture");
            foreach(var tag in new[]{"passive","direct"}){
                var list=new List<Passage>();
                foreach(string line in File.ReadLines("Records/Passive/routes.csv").Where(l=>l.StartsWith(tag+","))){
                    var f=line.Split(',');var a=f.Skip(2).Select(double.Parse).ToArray();World b=all[f[1]];
                    list.Add(new Passage{Body=b,Entry=a[0],Peri=a[1],Exit=a[2],Radius=b.Radius+a[3],Turn=a[4],In=Read(a,6),Out=Read(a,12)});
                }
                int n=list.Count-1;
                var route=new Tour{Stops=list.ToArray(),Legs=new Arc[n],Corrections=new double[n],
                    Last=TransferMath.ExcessBurn(all["Jool"].Mu,6250000,Math.Sqrt(new CoastArc(list[n].In,all["Jool"].Mu).Energy))};
                foreach(string pair in new[]{"Tylo","Laythe","Vall","Tylo-Laythe","Tylo-Vall"}){
                    var moons=pair.Split('-');
                    var result=work.CaptureVia(route,all[moons[0]],moons.Length==1?null:all[moons[1]],int.Parse(args[0])*(moons.Length==1?1:3));
                    if(result==null){Console.WriteLine(tag+" "+pair+" no improvement");continue;}
                    var s=result.Legs[n-1].Start;
                    Console.WriteLine("{0} {1} trim {2:F3} brake {3:F3} saving {4:F3} alts {5}",tag,pair,result.Trim,result.Last,route.Last-result.Total,string.Join("/",result.Moons.Select(p=>(p.Radius-p.Body.Radius).ToString("F0"))));
                    foreach(Passage p in new[]{result.Stops[n]}.Concat(result.Moons))
                        w.WriteLine(tag+"-"+pair+","+p.Body.Name+","+Values(p.Entry,p.Peri,p.Exit,p.Radius,p.Turn)+","+Str(p.In)+","+Str(p.Out)+","+Values(s.X,s.Y,s.Z,result.Trim,result.Last));
                    if(pair=="Tylo-Laythe")NavigationChecks.Run(result,gm);
                    if(tag=="passive"&&(pair=="Tylo"||pair=="Tylo-Laythe"))ok++;
                }
            }
        }
        if(ok!=2)throw new Exception("Missing Tylo solutions");
    }
}
