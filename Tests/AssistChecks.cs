using System;
using System.Collections.Generic;
using System.IO;
using System.Globalization;
using QingLan.Transfers;

class AssistChecks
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
        foreach(string name in new[]{"Duna","Moho","Jool","Eeloo","Eve"}){
            var target=worlds[name];
            var work=new AssistSearch(home,target,new List<World>(worlds.Values),mu,262201000,
                double.PositiveInfinity,home.Epoch+180,3*home.Period,home.Radius+90000,
                target.Radius+(name=="Jool"?250000:100000));
            var timer=System.Diagnostics.Stopwatch.StartNew();
            work.Run();
            Console.WriteLine("{0}  {1} candidates in {2}ms {3}",name,work.Results.Count,timer.ElapsedMilliseconds,work.Error);
            Check(work.Done&&work.Error==null&&work.Progress==100);
            foreach(Tour z in work.Results){
                Check(z.Depart>=work.Start&&z.Depart<=work.End&&z.First>0&&z.Last>0);
                double n=Math.Sqrt(home.Mu/Math.Pow(work.Park,3));
                double launch=z.Launch(.3,21549.42518309,home.Epoch,n);
                double coast=z.Depart-launch-210;
                double phase=.3+(launch-home.Epoch)*2*Math.PI/21549.42518309+Math.PI/10+n*coast;
                Check(coast>=179.999&&Math.Abs(z.DepartureAxis.Z)<1e-7);
                Check((z.DepartureAxis-new V3(Math.Cos(phase),Math.Sin(phase),0)).Len<1e-6);
                if(name=="Jool"&&z.First<2000&&z.First>1500){
                    double off=z.SplitLead();
                    double ksc=z.Launch(.3,21549.42518309,home.Epoch,n,true);
                    double initial=z.Depart-off-ksc-210;
                    double phi=.3+(ksc-home.Epoch)*2*Math.PI/21549.42518309+Math.PI/10+n*initial;
                    Check(initial>=180&&(z.DepartureAxis-new V3(Math.Cos(phi),Math.Sin(phi),0)).Len<1e-6);
                }
                double sum=z.First+z.Last;
                for(int i=0;i<z.Legs.Length;i++){
                    Passage a=z.Stops[i],b=z.Stops[i+1];
                    Check(a.Exit<b.Entry&&b.Entry<b.Peri&&b.Peri<b.Exit&&b.Radius>=b.Body.Safe);
                    Check(Math.Abs(b.In.R.Len-b.Body.Soi)<.01&&Math.Abs(b.Out.R.Len-b.Body.Soi)<.01);
                    Check(Math.Abs(b.In.V.Len-b.Out.V.Len)<1e-6&&b.In.R.Dot(b.In.V)<0&&b.Out.R.Dot(b.Out.V)>0);
                    Check((b.In.R.Cross(b.In.V)-b.Out.R.Cross(b.Out.V)).Len<.1);
                    State s=a.Body.At(a.Exit),t=b.Body.At(b.Entry);
                    Check((z.Legs[i].End-t.V-b.In.V).Len<1e-6&&z.Legs[i].MinR>work.Floor);
                    sum+=(z.Legs[i].Start-s.V-a.Out.V).Len;
                }
                Check(Math.Abs(sum-z.Total)<1e-6&&Math.Abs(z.Stops[z.Legs.Length].Radius-work.Capture)<.25);
            }
            foreach(int filter in new[]{-1,0,1,2,3}){
                var list=work.Choices(filter,false);
                Check(list.Count>0);
                var flights=work.Choices(filter,true);
                Check(flights[0]==list[0]);
                for(int k=1;k<flights.Count;k++)Check(flights[k].Total>=flights[k-1].Total&&
                    flights[k].Arrival-flights[k].Depart<flights[k-1].Arrival-flights[k-1].Depart);
                Tour best=list[0];
                if(filter==-1)Check(work.Results[0]==best);
                if(filter==2)Check(best.Legs.Length>=3);
                if(filter==3)Check(best.Legs.Length==4);
                if(name=="Jool"&&filter==2)Check(best.Total<work.Choices(0,false)[0].Total);
                Console.WriteLine(" {0}: {1}  {2:F1} = {3:F1} + {4:F1} + {5:F1}, {6:F1} d, {7} choices",filter,best.Route,best.Total,best.First,best.Trim,best.Last,(best.Arrival-home.Epoch)/21600,list.Count);
                Check(list.Count<=4);
                for(int i=1;i<list.Count;i++)Check(list[i].Total>=list[i-1].Total&&list[i].Arrival<list[i-1].Arrival);
            }
        }
    }
}
