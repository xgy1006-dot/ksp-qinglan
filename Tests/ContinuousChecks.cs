using System;
using System.Collections.Generic;
using System.IO;
using System.Globalization;
using QingLan.Transfers;

class ContinuousChecks
{
    static void Check(bool ok){if(!ok)throw new Exception("MGA validation failed");}
    static void Main(string[] args)
    {
        System.Threading.Thread.CurrentThread.CurrentCulture=CultureInfo.InvariantCulture;
        var rows=new Dictionary<string,double[]>();
        foreach(string line in File.ReadAllLines(args[0])){
            var f=line.Split(',');
            if(f[0]=="name"||f.Length<11)continue;
            rows[f[0]]=Array.ConvertAll(new List<string>(f).GetRange(1,10).ToArray(),double.Parse);
        }
        double mu=rows["Sun"][1];
        var worlds=new Dictionary<string,World>();
        foreach(string name in new[]{"Kerbin","Eve","Duna","Jool","Moho","Dres","Eeloo"}){
            double[] x=rows[name];
            State s=new State(new V3(x[4],x[5],x[6]),new V3(x[7],x[8],x[9]));
            double margin=name=="Kerbin"?71000:name=="Eve"?91000:name=="Jool"?201000:name=="Duna"?51000:10000;
            World w=worlds[name]=new World(name,x[1],x[2],x[2]+margin,x[3],mu,x[0],s);
            Check((w.At(x[0]).R-s.R).Len<.01&&(w.At(x[0]+w.Period).V-s.V).Len<1e-6);
        }
        World home=worlds["Kerbin"];
        bool rejected=false;
        try{
            new AssistSearch(home,worlds["Duna"],new List<World>(),mu,262201000,double.PositiveInfinity,
                home.Epoch,home.Period,home.Radius+1000,420000);
        }catch(ArgumentException){rejected=true;}
        Check(rejected);
        var cancelled=new AssistSearch(home,worlds["Duna"],new List<World>(),mu,262201000,
            double.PositiveInfinity,home.Epoch,home.Period,690000,420000);
        cancelled.Cancel=true;cancelled.Run();
        Check(cancelled.Done&&cancelled.Results.Count==0&&cancelled.Error==null);
        foreach(string name in new[]{"Jool"}){
            var target=worlds[name];
            var work=new AssistSearch(home,target,new List<World>(worlds.Values),mu,262201000,
                double.PositiveInfinity,home.Epoch+180,3*home.Period,home.Radius+90000,
                target.Radius+(name=="Jool"?250000:100000),true);
            work.Run();
            if(work.Error!=null)throw new Exception(work.Error);
            var best=work.Choices(5,false);
            Check(best.Count>0&&work.Progress==100);
            using(var file=new StreamWriter(args[1])){
                file.WriteLine("case,body,entry,peri,exit,altitude,turn,dv,rx,ry,rz,vx,vy,vz,ox,oy,oz,ux,uy,uz,legx,legy,legz");
                foreach(string tag in new[]{"direct","legacy","passive","minimum","shorter"}){
                    Tour t=tag=="direct"?work.Choices(0,false)[0]:tag=="passive"?best[0]:
                           tag=="legacy"?work.Results.Find(r=>r.Route=="Kerbin → Duna → Eve → Jool"&&Math.Abs(r.Depart-279726312.27)<5&&Math.Abs(r.Total-4834.79344)<.01):
                           tag=="shorter"?best[best.Count-1]:work.Results[0];
                    Check(t!=null);
                    Console.WriteLine("{0} {1} departure UT {2:F2} total {3:F5} first {4:F5} last {5:F5} trims {6:E3} elapsed {7:F2}",
                        tag,t.Route,t.Depart,t.Total,t.First,t.Last,t.Trim,(t.Arrival-home.Epoch)/21600);
                    for(int i=0;i<t.Stops.Length;i++){
                        Passage p=t.Stops[i];
                        V3 v=p.In.V,r=p.In.R,o=p.Out.R,u=p.Out.V,l=i<t.Legs.Length?t.Legs[i].Start:new V3();
                        var data=new[]{p.Entry,p.Peri,p.Exit,p.Radius-p.Body.Radius,p.Turn,i<t.Legs.Length?t.Corrections[i]:0,
                            r.X,r.Y,r.Z,v.X,v.Y,v.Z,o.X,o.Y,o.Z,u.X,u.Y,u.Z,l.X,l.Y,l.Z};
                        file.WriteLine(tag+","+p.Body.Name+","+string.Join(",",Array.ConvertAll(data,a=>a.ToString("R"))));
                        if(i>0&&i<t.Legs.Length&&tag=="passive"){
                            Check(p.Radius>=p.Body.Safe&&Math.Abs(v.Len-u.Len)<1e-6);
                            Check((l-p.Body.At(p.Exit).V-u).Len<.01);
                        }
                    }
                }
            }
            Check(best[0].Trim<.01&&best[0].Total<work.Choices(0,false)[0].Total);
            if(args.Length>2){
                var moons=new List<World>();
                foreach(string row in File.ReadAllLines(args[2])){
                    var f=row.Split(',');if(f[0]=="name")continue;
                    double[] a=Array.ConvertAll(new List<string>(f).GetRange(1,10).ToArray(),double.Parse);
                    double margin=f[0]=="Tylo"?25000:f[0]=="Laythe"?65000:15000;
                    var w=new World(f[0],a[1],a[2],a[2]+margin,a[3],target.Mu,a[0],
                        new State(new V3(a[4],a[5],a[6]),new V3(a[7],a[8],a[9])));
                    moons.Add(new World(w.Name,w.Mu,w.Radius,w.Safe,w.Soi,target.Mu,home.Epoch,w.At(home.Epoch)));
                }
                work.Satellites=moons.ToArray();
                work.AddCaptures();
                var via=work.Choices(6,false)[0];
                Check(via.Moons.Length==2&&via.Total<best[0].Total-900&&work.Choices(0,false)[0].Moons.Length==0);
                Check(via.Moons[0].Entry>via.Stops[via.Legs.Length].Entry&&via.Moons[1].Exit<via.Arrival);
                Console.WriteLine("PASS planner satellite filter "+via.Route+" total "+via.Total);
            }
        }
    }
}
