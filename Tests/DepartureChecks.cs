using System;
using System.IO;
using System.Linq;
using System.Globalization;
using QingLan.Transfers;
class DepartureChecks
{
    // Replay the orbit in the archived post-ascent save, including its phase.
    static State Parking(double ut,double mu){
        var lines=File.ReadLines("Records/Jool/park.sfs").SkipWhile(l=>l.Trim()!="name = QL-J5").SkipWhile(l=>!l.Trim().StartsWith("SMA = ")).Take(7);
        var el=lines.Select(l=>double.Parse(l.Split('=')[1])).ToArray();
        double rad=Math.PI/180,a=el[0],e=el[1],inc=rad*el[2],arg=rad*el[3];
        var k=File.ReadLines("Flyby/bodies.csv").First(l=>l.StartsWith("Kerbin,")).Split(',').Skip(1).Select(double.Parse).ToArray();
        double phi=Math.Atan2(k[5],k[4])-179.908753682*rad-k[0]*Math.Sqrt(1.1723327948324905e18/Math.Pow(13599840256,3));
        double lan=phi+rad*el[4];
        V3 u=new V3(Math.Cos(lan),Math.Sin(lan),0),v=new V3(-Math.Sin(lan)*Math.Cos(inc),Math.Cos(lan)*Math.Cos(inc),Math.Sin(inc));
        V3 p=u*Math.Cos(arg)+v*Math.Sin(arg),q=v*Math.Cos(arg)-u*Math.Sin(arg);
        double m=el[5]+(ut-el[6])*Math.Sqrt(mu/(a*a*a)),f=m;
        for(int i=0;i<6;i++)f-=(f-e*Math.Sin(f)-m)/(1-e*Math.Cos(f));
        double b=Math.Sqrt(1-e*e);
        return new State((p*(Math.Cos(f)-e)+q*(b*Math.Sin(f)))*a,
            (q*(b*Math.Cos(f))-p*Math.Sin(f))*(Math.Sqrt(mu/a)/(1-e*Math.Cos(f))));
    }
    static string Values(params double[] a){return string.Join(",",a.Select(x=>x.ToString("R")));}
    static string Str(V3 v){return Values(v.X,v.Y,v.Z);}
    static void Main(){
        System.Threading.Thread.CurrentThread.CurrentCulture=CultureInfo.InvariantCulture;
        double mu=3.5316e12,soi=84159286.479630485;
        var power=new Power{Mass=48.13,Isp=350,Thrust=250};
        int count=0;
        var records=new System.Collections.Generic.List<string>{"case,firstUT,secondUT,x,y,z,vx,vy,vz,dx1,dy1,dz1,dx2,dy2,dz2"};
        foreach(var tag in new[]{"passive","direct","legacy"}){
            var a=File.ReadLines("Records/Passive/routes.csv").First(s=>s.StartsWith(tag+",Kerbin,")).Split(',').Skip(2).Select(double.Parse).ToArray();
            V3 outV=new V3(a[15],a[16],a[17]);
            State arrival=new State(new V3(a[12],a[13],a[14]),outV);
            var trajectory=new CoastArc(arrival,mu);
            State target=trajectory.At(-trajectory.Time);
            V3 p=target.R.Unit,q=new V3(0,0,1).Cross(p).Unit;
            double vc=Math.Sqrt(mu/690000),lead=SplitDeparture.LeadTime(mu,690000,target.V-q*vc,q);
            double when=a[1]-(tag=="legacy"?0:lead);
            for(int i=0;i<6;i++){
                State x=Parking(when,mu);V3 pole=x.R.Cross(x.V);
                when+=Math.Atan2(x.R.Cross(p).Dot(pole.Unit),x.R.Dot(p))*x.R.Dot(x.R)/pole.Len;
            }
            if(tag=="legacy"){
                Console.WriteLine("park save predicted UT "+when.ToString("F3")+" vs flight log 279726332.750");
                if(Math.Abs(when-279726332.750)>.2)throw new Exception("wrong parking phase");
                continue;
            }
            var real=SplitDeparture.Choose(mu,671000,8000000,power,Parking(when,mu),when-a[1],target,-lead-1.6*1917-205);
            if(real==null)throw new Exception("saved orbit depart failed "+tag);
            double firstUT=a[1]+real.First.Start,secondUT=a[1]+real.Second.Start;
            State start=Parking(firstUT,mu);
            State post=FiniteBurn.Integrate(start,mu,power,real.First.Impulse.Unit,real.First.Duration,512);
            State next=new CoastArc(post,mu).At(secondUT-firstUT-real.First.Duration);
            Power reduced=power;reduced.Mass*=Math.Exp(-real.First.Impulse.Len/power.Ve);
            var adjust=SplitDeparture.Refit(next,reduced,mu,soi,outV,real.Second.Impulse);
            if(adjust==null)throw new Exception("second kick "+tag);
            Console.WriteLine("saved "+tag+" kicks "+real.First.Impulse.Len+" + "+adjust.Impulse.Len+" total "+(real.First.Impulse.Len+adjust.Impulse.Len));
            records.Add(tag+","+Values(firstUT,secondUT)+","+Str(start.R)+","+Str(start.V)+","+Str(real.First.Impulse)+","+Str(adjust.Impulse));
            for(int j=-4;j<=4;j++){
                double r=j==0?690000:690205;
                V3 z=j==0?new V3(0,0,1):new V3(.0003,.00168,1).Unit;
                State park=new State(z.Cross(p).Unit.Cross(z)*r,z.Cross(p).Unit*Math.Sqrt(mu/r));
                double offset=-lead+j*230;
                var job=new SplitDeparture(mu,671000,8000000,power,park,offset,target);
                if(!job.Solve()){Console.WriteLine("FAILED {0} {1}",tag,j);continue;}
                var drift=new CoastArc(job.AfterFirst,mu);
                double coast=job.Second.Start-job.First.Start-job.First.Duration;
                State ignition=drift.At(coast);
                ignition.V+=new V3(.2,-.3,.1);
                ignition.R+=new V3(200,-100,50);
                var engine=power;engine.Mass*=Math.Exp(-job.First.Impulse.Len/engine.Ve);
                var burn=SplitDeparture.Refit(ignition,engine,mu,soi,outV,job.Second.Impulse);
                if(burn==null)throw new Exception("refit failed");
                var result=new CoastArc(FiniteBurn.Integrate(ignition,mu,engine,burn.Impulse.Unit,burn.Duration,512),mu);
                double error=(result.At(result.AtRadius(soi)-result.Time).V-outV).Len;
                if(!(error<.0001&&result.Peri>671000))throw new Exception("invalid escape");
                Console.WriteLine("{0} phase {1:F0}s kicks {2:F2} + {3:F2} total {4:F2}, Pe {5:F1}, Ap {6:F1}, refit residual {7:E3}",tag,j*230,job.First.Impulse.Len,job.Second.Impulse.Len,job.First.Impulse.Len+job.Second.Impulse.Len,job.Peri-600000,job.Ap-600000,error);
                count++;
            }
        }
        File.WriteAllLines("Records/Capture/parking.csv",records);
        if(count!=18)throw new Exception("failed departures");
    }
}
