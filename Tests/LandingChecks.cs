using System;
using System.Globalization;
using QingLan.Transfers;
class LandingChecks
{
    static double D(Random r,double a,double b){return a+(b-a)*r.NextDouble();}
    static void Check(bool ok,string why){if(!ok)throw new Exception(why);}
    static void Simulate(string name,double radius,double mu,double period,int seed,bool noisy)
    {
        var rng=new Random(seed);
        int success=0,rejected=0;
        double maxGap=0,maxSide=0,maxDown=0,maxDv=0;
        V3 omega=new V3(0,0,2*Math.PI/period);
        V3 site=new V3(radius,0,0);
        for(int i=0;i<100;i++){
            double g=mu/radius/radius,thrust=g*D(rng,1.95,4.8);
            double wet=D(rng,2,15),mass=wet,force=thrust*mass;
            double h=D(rng,250,5200),x=D(rng,-.22,.22)*h,y=D(rng,-.18,.18)*h;
            double sx=D(rng,-.04,.04),sy=D(rng,-.04,.04);
            double limit=Math.Min(42,Math.Sqrt(g*h)*.48);
            double down=D(rng,.12,.64)*Math.Sqrt(2*g*h);
            V3 r=new V3(radius,x,y).Unit*(radius+h+sx*x+sy*y);
            V3 v=new V3(-down,D(rng,-limit,limit),D(rng,-limit,limit));
            V3 actual=r.Unit;
            double time=0;
            double bias=noisy?D(rng,-.7,.7):0,lag=noisy?D(rng,.4,1.1):.28;
            double scale=noisy?D(rng,.975,1.025):1;
            V3 survey=noisy?new V3(0,D(rng,-1,1),D(rng,-1,1)):new V3();
            for(int k=0;k<50000;k++){
                double dt=.04;
                V3 up=r.Unit;
                double ground=radius+sx*r.Y+sy*r.Z;
                var s=new LandingSample{Up=up,Gravity=mu/r.Dot(r),Available=force/mass,
                    Velocity=v,Height=r.Len-ground,TargetHeight=r.Len-radius,ToSite=site-r};
                if(s.Height<=0){
                    double speed=-v.Dot(up),side=(v+up*speed).Len,gap=(r-site).Len;
                    maxGap=Math.Max(maxGap,gap);maxDown=Math.Max(maxDown,speed);maxSide=Math.Max(maxSide,side);
                    maxDv=Math.Max(maxDv,340*9.80665*Math.Log(wet/mass));
                    if(gap<10&&speed<=.5&&side<.1)success++;
                    else if(rejected++<3)Console.WriteLine("miss #{0} t {1:F1} gap {2:F3} v {3:F3}/{4:F3}",i,time,gap,speed,side);
                    break;
                }
                s.Height+=bias+(noisy?D(rng,-.07,.07):0);
                s.TargetHeight+=bias;s.ToSite+=survey;
                Descent d=LandingMath.Guide(s);
                V3 aim=d.Demand.Len>.0001?d.Demand.Unit:up;
                double angle=Math.Acos(Math.Min(1,Math.Max(-1,actual.Dot(aim))));
                if(angle>.000001){
                    V3 tangent=(aim-actual*actual.Dot(aim)).Unit;
                    double turn=Math.Min(angle,Math.Min(.8*dt,angle*dt/lag));
                    actual=actual*Math.Cos(turn)+tangent*Math.Sin(turn);
                }
                double f=force*scale*LandingMath.Throttle(d,s.Available,Math.Cos(angle))*D(rng,.99,1.01);
                V3 accel=actual*(f/mass)-up*s.Gravity-omega.Cross(v)*2-omega.Cross(omega.Cross(r));
                r+=v*dt+accel*(.5*dt*dt);v+=accel*dt;
                mass-=dt*f/(340*9.80665);
                time+=dt;
                Check(mass>wet*.25,"fuel");
            }
        }
        Console.WriteLine("{0} success {1}/100 max site {2:F4} m down {3:F4} side {4:F4} max dV {5:F1}",name,success,maxGap,maxDown,maxSide,maxDv);
        if(success!=100)errors++;
    }
    static int errors;
    static void Main()
    {
        Console.OutputEncoding=System.Text.Encoding.UTF8;
        System.Threading.Thread.CurrentThread.CurrentCulture=CultureInfo.InvariantCulture;
        foreach(bool noise in new[]{false,true}){
        Console.WriteLine(noise?"biased sensors, slow slew, thrust mismatch":"nominal");
        Simulate("Mun",200000,65138397520.780693,138984.376574476,32,noise);
        Simulate("Minmus",60000,1765800026.3124719,40400,33,noise);
        Simulate("Vall",300000,207481499474,105962.088893924,34,noise);
        Simulate("Tylo",600000,2825280042100,211926.35802123,35,noise);
        }
        double slope;
        double[] rim={.1,-.1,.1,-.1,.2,0,0,-.2};
        Check(LandingMath.SurfaceScore(0,rim,6,out slope)<5,"flat");
        rim[7]=1;
        Check(double.IsInfinity(LandingMath.SurfaceScore(0,rim,6,out slope)),"ledge");
        var s=new LandingSample{Up=new V3(1,0,0),Gravity=2,Available=5,Height=500,TargetHeight=500};
        Check(LandingMath.CanStart(s),"safe start");s.Velocity=new V3(-125,0,0);
        Check(!LandingMath.CanStart(s)&&LandingMath.Guide(s).Late,"late");
        s.Velocity=new V3(0,52,0);Check(!LandingMath.CanStart(s),"lateral");
        s.Velocity=new V3();s.ToSite=new V3(0,222,0);Check(!LandingMath.CanStart(s),"out of reach");
        for(int i=1;i<30;i++){
            double d=i*5,g=1.63,a=2.5;
            double z=LandingMath.StopHeight(d,g,a,340);
            Check(z>0&&z<d*d/(2*(a-g)),"brake height");
        }
        Check(LandingMath.Slope(10,0,0,0,5)>44,"slope");
        Check(double.IsInfinity(LandingMath.StopHeight(100,2,1,300)),"TWR");
        Check(errors==0,"landing trials");
    }
}
