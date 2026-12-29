using System;
using QingLan.Transfers;
class ApproachChecks
{
    static int runs,passed,trackedPass,trackedFail;
    static double worstGap,worstTouch,worstMass=1;
    static void Sim(string name,double radius,double mu,double period,double park)
    {
        var w=new AirlessWorld{Radius=radius,Mu=mu,Period=period,Parking=park};
        foreach(double twr in new[]{2.2,3,4.5}){
            const double isp=340;
            var p=ApproachMath.Optimize(w,twr,isp);
            if(p==null)throw new Exception(name+" no plan");
            Console.WriteLine("{0} TWR {1:F1} Pe {2:F0} lead {3:F1} depart {4:F1} brake {5:F1} terminal {6:F1} total {7:F1} fuel {8:F1}% hand {9:F1} range {10:F2} km",
                name,twr,p.Peri,p.Lead,p.First,p.Brake,p.Terminal,p.Total,100*(1-p.MassFraction),p.Hand,p.Range/1000);
            foreach(double scale in new[]{.99,1,1.01})foreach(double dt in new[]{-.25,0,.25}){
                foreach(double lag in new[]{.28,.55,.8}){
                    var tracked=ApproachMath.Fly(w,twr,isp,p.Peri,p.Lead,.04,scale,dt,p,false,lag);
                    if(tracked!=null)trackedPass++;
                    else if(trackedFail++<8)Console.WriteLine("lag fail {0} {1} {2} {3}",name,twr,lag,scale);
                }
                runs++;
                var a=ApproachMath.Fly(w,twr,isp,p.Peri,p.Lead,.025,scale,dt,p);
                if(a==null){Console.WriteLine("  rejected {0} {1}",scale,dt);continue;}
                worstGap=Math.Max(worstGap,Math.Abs(a.Drift));worstTouch=Math.Max(worstTouch,a.Touch);
                worstMass=Math.Min(worstMass,a.MassFraction);
                if(Math.Abs(a.Drift)<10&&a.Touch<.5&&a.MassFraction>.3&&
                   Math.Abs(a.Total+isp*9.80665*Math.Log(a.MassFraction))<.001)passed++;
            }
        }
    }
    static int Preview(string[] args)
    {
        if(args.Length!=6){
            Console.Error.WriteLine("body  parking_km  wet_t  dry_and_reserve_t  thrust_kN  Isp_s");
            return 2;
        }
        double[] a=new double[5];
        for(int i=0;i<a.Length;i++)if(!double.TryParse(args[i+1],out a[i])||!(a[i]>0&&TransferMath.Valid(a[i])))return 2;
        var w=new AirlessWorld();
        double h=1000*a[0],reserve=a[2]/a[1];
        switch(args[0]){
            case "Mun": w=new AirlessWorld(200000,65138397520.78,138984.3766,h,reserve,null);break;
            case "Minmus": w=new AirlessWorld(60000,1765800026.31,40400,h,reserve,null);break;
            case "Vall": w=new AirlessWorld(300000,207481499474,105962.0889,h,reserve,null);break;
            case "Tylo": w=new AirlessWorld(600000,2825280042100,211926.358,h,reserve,null);break;
            default: Console.Error.WriteLine("choose Mun, Minmus, Vall or Tylo");return 2;
        }
        double twr=a[3]/a[1]/w.G;
        Console.WriteLine("OFFLINE ONLY. Eastward equatorial circular orbit. No terrain or attitude dynamics. TWR {0:F2}",twr);
        if(twr>12||a[4]>2000||a[4]<100||h>150000){Console.WriteLine("outside model range");return 2;}
        var p=ApproachMath.Optimize(w,twr,a[4]);
        if(p==null){Console.WriteLine("No feasible solution in search. Check TWR, parking orbit and fuel reserve.");return 1;}
        Console.WriteLine("Pe {0:F0} m  brake lead {1:F1} s  handoff {2:F1} m  elapsed {3:F1} s",p.Peri,p.Lead,p.Hand,p.Time);
        Console.WriteLine("dV {0:F1} + {1:F1} + {2:F1} = {3:F1} m/s  fuel {4:F3} t  margin above dry + reserve {5:F3} t",
            p.First,p.Brake,p.Terminal,p.Total,(1-p.MassFraction)*a[1],p.MassFraction*a[1]-a[2]);
        return 0;
    }
    static int Main(string[] args)
    {
        System.Threading.Thread.CurrentThread.CurrentCulture=System.Globalization.CultureInfo.InvariantCulture;
        if(args.Length>0)return Preview(args);
        Sim("Mun",200000,65138397520.78,138984.3766,20000);
        Sim("Minmus",60000,1765800026.31,40400,12000);
        Sim("Vall",300000,207481499474,105962.0889,25000);
        Sim("Tylo",600000,2825280042100,211926.358,30000);
        Console.WriteLine("fixed-site {0}/{1} worst touchdown {2:F4} gap {3:F3} minimum final fraction {4:F4}",passed,runs,worstTouch,worstGap,worstMass);
        var mun=new AirlessWorld{Radius=200000,Mu=65138397520.78,Parking=20000,Period=138984.3766};
        var flat=ApproachMath.Optimize(mun,3,340);
        mun.Terrain=x=>Math.Max(0,2400*(1-Math.Abs(x-550000)/8000));
        var blocked=ApproachMath.Fly(mun,3,340,flat.Peri,flat.Lead,.04);
        var alternate=ApproachMath.Optimize(mun,3,340);
        if(blocked!=null||alternate==null)return 2;
        Console.WriteLine("ridge: old path rejected, Pe {0} -> {1}, dV {2:F1} -> {3:F1}",flat.Peri,alternate.Peri,flat.Total,alternate.Total);
        mun.Terrain=x=>18900;
        if(ApproachMath.Optimize(mun,3,340)!=null)return 3;
        mun.Terrain=null;mun.MinimumMass=.90;
        if(ApproachMath.Optimize(mun,3,340)!=null)return 4;
        Console.WriteLine("PASS impassable terrain and fuel reserve rejection");
        Console.WriteLine("lag results {0} passed {1} failed",trackedPass,trackedFail);
        return trackedFail==0&&passed==runs&&runs==108?0:1;
    }
}
