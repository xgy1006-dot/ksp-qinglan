using System;
using QingLan.Transfers;

class LandingRouteChecks
{
    const double Deg=180/Math.PI;
    static int passed,failed;
    static double worstGap,worstDown,worstSide,worstHand;
    static bool Fly(AirlessWorld b,LandingRoute route,double acceleration,double bias,double lag,double delay,double altitude)
    {
        var p=route.Path;
        var power=new Power{Mass=10,Thrust=10*acceleration,Isp=340};
        double r=b.Radius+b.Parking+altitude,rp=route.World.Radius+p.Peri;
        double mu=b.Mu,omega=2*Math.PI/b.Period;
        double speed=Math.Sqrt(2*mu*rp/(r*(r+rp)));
        State x=new State(new V3(r,0,0),new V3(.04,Math.Sqrt(mu/r),0));
        State y=new State(x.R,new V3(0,speed,0));
        var before=new CoastArc(x,mu);
        var after=new CoastArc(y,mu);
        var burn=FiniteBurn.Solve(0,y.V-x.V,power,mu,ut=>before.At(ut),ut=>after.At(ut));
        var z=FiniteBurn.Integrate(before.At(burn.Start),mu,power,burn.Impulse.Unit,burn.Duration,160);
        power.Mass-=power.Thrust*burn.Duration/power.Ve;
        var coast=new CoastArc(z,mu);
        double t=p.Coast+delay;
        if(Math.Abs(coast.Peri-rp)>250)return false;
        z=coast.At(t-burn.Start-burn.Duration);
        double dt=.04,tilt=Math.PI/2;
        bool terminal=false;
        int cursor=0;
        double initial=LandingRoute.Wrap(route.Lon-p.Range/route.World.Radius*Deg);
        for(int k=0;k<40000;k++){
            r=z.R.Len;
            V3 up=z.R.Unit,east=new V3(-up.Y,up.X,0);
            double g=mu/r/r,a=power.Accel,h=r-route.World.Radius;
            double u=z.V.Dot(up),v=z.V.Dot(east),side=v-omega*r;
            double lon=initial+Deg*(Math.Atan2(up.Y,up.X)-omega*t);
            double remaining=LandingRoute.Remaining(route.Lon,lon,route.World.Radius);
            if(h<=0){
                worstGap=Math.Max(worstGap,Math.Abs(remaining));
                worstDown=Math.Max(worstDown,-u);worstSide=Math.Max(worstSide,Math.Abs(side));
                return terminal&&Math.Abs(remaining)<10&&Math.Abs(u)<.5&&Math.Abs(side)<.1;
            }
            var s=new LandingSample{Up=up,Velocity=up*u+east*side,ToSite=east*remaining,Gravity=g,Available=a,
                Height=h,TargetHeight=h};
            if(!terminal&&Math.Abs(side)<3&&Math.Cos(tilt)>.965&&LandingMath.CanStart(s)){
                terminal=true;worstHand=Math.Max(worstHand,Math.Abs(remaining));
            }
            double target,throttle;
            if(!terminal){
                double error=p.Range-remaining-p.Reference(Math.Abs(side),ref cursor);
                var d=ApproachMath.Braking(h,g,r,v,Math.Abs(side),u,a,error);
                target=Math.Atan2(-d.X*Math.Sign(side),d.Y);
                throttle=ApproachMath.MainThrottle(d,a,Math.Abs(tilt));
                if(h<90||Math.Abs(target-tilt)>1.3)return false;
            }else{
                var d=LandingMath.Guide(s);
                target=Math.Atan2(-d.Demand.Dot(east),d.Demand.Dot(up));
                throttle=LandingMath.Throttle(d,a,Math.Cos(target-tilt));
            }
            tilt+=dt*Math.Max(-.5,Math.Min(.5,(target-tilt)/lag));
            V3 axis=up*Math.Cos(tilt)-east*Math.Sin(tilt);
            Power live=power;live.Thrust*=bias*throttle;
            z=FiniteBurn.Integrate(z,mu,live,axis,dt,1);
            power.Mass-=live.Thrust*dt/live.Ve;t+=dt;
        }
        return false;
    }
    static void Cases(string name,AirlessWorld b)
    {
        foreach(double twr in new[]{2.2,3,4.5}){
            double a=b.G*twr;
            var plan=LandingRoute.Search(b,.015,179.99,.01,a,340,2,5000,(lat,lon)=>850);
            Console.WriteLine("{0} TWR {1} site {2:F3} delay {3:F1} clearance {4:F0} m dV {5:F2}",name,twr,plan.Lon,plan.Delay,plan.Clearance,plan.Path.Total);
            foreach(double bias in new[]{.99,1.01})
            foreach(double lag in new[]{.3,.55,.8})
            foreach(double height in new[]{-100.0,0,100}){
                if(Fly(b,plan,a,bias,lag,.035,height))passed++;
                else if(failed++<8)Console.WriteLine("failed {0} {1} {2} {3}",twr,bias,lag,height);
            }
        }
    }
    static int Main()
    {
        System.Threading.Thread.CurrentThread.CurrentCulture=System.Globalization.CultureInfo.InvariantCulture;
        var mun=new AirlessWorld(200000,65138397520.78,138984.3766,20000,0,null);
        Cases("Mun",mun);
        Cases("Minmus",new AirlessWorld(60000,1765800026.31,40400,12000,0,null));
        Cases("Vall",new AirlessWorld(300000,207481499474,105962.0889,25000,0,null));
        Cases("Tylo",new AirlessWorld(600000,2825280042100,211926.358,30000,0,null));
        int rejected=0;
        for(int i=0;i<4;i++)try{
            LandingRoute.Search(mun,0,0,0,i==0?.5:5,340,2,i==1?125:6000,(lat,lon)=>i==2?double.NaN:1000+lat*3000);
        }catch(ArgumentException){rejected++;}catch(InvalidOperationException){rejected++;}
        Console.WriteLine("finite deorbit -> descent -> touchdown {0} pass {1} fail, max handoff offset {2:F2} m, final {3:F3} m down {4:F3} side {5:F3}, rejected {6}",passed,failed,worstHand,worstGap,worstDown,worstSide,rejected);
        return passed==216&&failed==0&&rejected==4?0:1;
    }
}
