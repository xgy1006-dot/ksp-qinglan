using System;
using QingLan.Transfers;

// Inertial propagation independent of the planner's rotating ground trace.
class InclinedLandingChecks
{
    const double D=Math.PI/180;
    static double maxRange,maxDown,maxSide,maxGap;
    static int passed,failed;
    static V3 Rotate(V3 v,double a){return new V3(v.X*Math.Cos(a)-v.Y*Math.Sin(a),v.X*Math.Sin(a)+v.Y*Math.Cos(a),v.Z);}
    static bool Fly(AirlessWorld b,double inc,double phase,double bias)
    {
        double r=b.Radius+b.Parking,mu=b.Mu,omega=2*Math.PI/b.Period;
        double n=Math.Sqrt(mu/(r*r*r)),accel=b.Parking>=99000?60/3.978:3*b.G;
        V3 pole=new V3(0,0,1),p=LandingRoute.Surface(0,179.999);
        V3 q=pole.Cross(p)*Math.Cos(inc)+pole*Math.Sin(inc);
        V3 start=p*Math.Cos(phase)+q*Math.Sin(phase);
        V3 velocity=(q*Math.Cos(phase)-p*Math.Sin(phase))*(r*n);
        var east=pole.Cross(start).Unit;
        var route=LandingRoute.Search(b,LandingRoute.Latitude(start),LandingRoute.Longitude(start),
            velocity.Dot(start.Cross(east)),accel,340,2,5000,(lat,lon)=>850,velocity.Dot(east));
        var plan=route.Path;
        double a=phase+n*route.Delay;
        V3 radial=p*Math.Cos(a)+q*Math.Sin(a),forward=q*Math.Cos(a)-p*Math.Sin(a);
        double rp=route.World.Radius+plan.Peri;
        State x=new State(radial*r,forward*Math.Sqrt(mu/r));
        State y=new State(x.R,forward*Math.Sqrt(2*mu*rp/(r*(r+rp))));
        var power=new Power{Mass=10,Thrust=10*accel,Isp=340};
        var before=new CoastArc(x,mu);var after=new CoastArc(y,mu);
        var burn=FiniteBurn.Solve(0,y.V-x.V,power,mu,ut=>before.At(ut),ut=>after.At(ut));
        var z=FiniteBurn.Integrate(before.At(burn.Start),mu,power,burn.Impulse.Unit,burn.Duration,160);
        power.Mass-=power.Thrust*burn.Duration/power.Ve;
        double t=plan.Coast+.025,dt=.04;
        z=new CoastArc(z,mu).At(t-burn.Start-burn.Duration);
        bool terminal=false;
        int cursor=0;
        V3 pointing=(pole.Cross(z.R)*omega-z.V).Unit;
        for(int k=0;k<40000;k++){
            V3 site=Rotate(LandingRoute.Surface(route.Lat,route.Lon),omega*(t+route.Delay))*route.World.Radius;
            r=z.R.Len;V3 up=z.R.Unit;
            double u=z.V.Dot(up),h=r-route.World.Radius,g=mu/r/r,available=power.Accel;
            V3 lateral=z.V-up*u-pole.Cross(z.R)*omega;
            double side=lateral.Len,dist=(site-z.R).Len;
            if(h<=0){
                maxGap=Math.Max(maxGap,dist);maxDown=Math.Max(maxDown,-u);maxSide=Math.Max(maxSide,side);
                return terminal&&dist<10&&Math.Abs(u)<.5&&side<.1;
            }
            var s=new LandingSample{Up=up,Velocity=up*u+lateral,ToSite=site-z.R,
                Gravity=g,Available=available,Height=h,TargetHeight=h};
            if(!terminal&&side<3&&pointing.Dot(up)>.965&&LandingMath.CanStart(s)){
                terminal=true;maxRange=Math.Max(maxRange,LandingMath.Guide(s).Range);
            }
            V3 aim;double throttle;
            if(!terminal){
                double remaining=Math.Atan2(site.Dot(lateral.Unit),site.Dot(up))*route.World.Radius;
                double error=plan.Range-remaining-plan.Reference(side,ref cursor);
                V3 d=ApproachMath.Braking(h,g,r,(z.V-up*u).Len,side,u,available,error);
                aim=(up*d.Y+lateral.Unit*d.X).Unit;
                throttle=ApproachMath.MainThrottle(d,available,Math.Acos(Math.Max(-1,Math.Min(1,pointing.Dot(up)))));
                if(h<90||aim.Dot(pointing)<Math.Cos(1.3))return false;
            }else{
                var d=LandingMath.Guide(s);
                aim=d.Demand.Len>1e-6?d.Demand.Unit:up;
                throttle=LandingMath.Throttle(d,available,aim.Dot(pointing));
            }
            double angle=Math.Acos(Math.Max(-1,Math.Min(1,aim.Dot(pointing))));
            if(angle>1e-7){
                double turn=Math.Min(.5,angle/.4)*dt;
                pointing=(pointing*Math.Cos(turn)+(aim-pointing*pointing.Dot(aim)).Unit*Math.Sin(turn)).Unit;
            }
            var live=power;live.Thrust*=throttle*bias;
            z=FiniteBurn.Integrate(z,mu,live,pointing,dt,1);
            power.Mass-=dt*live.Thrust/live.Ve;t+=dt;
        }
        return false;
    }
    static int Main()
    {
        foreach(var b in new[]{new AirlessWorld(200000,65138397520.78,138984.3766,20000,0,null),
          new AirlessWorld(60000,1765800026.31,40400,12000,0,null),new AirlessWorld(300000,207481499474,105962.0889,25000,0,null),
          new AirlessWorld(600000,2825280042100,211926.358,30000,0,null)})
        foreach(double inc in new[]{0,15,45,80,90,108,150,180}){
            int start=passed;
            foreach(double phase in new[]{0,66,89.99,171})foreach(double bias in new[]{.99,1.01}){
                if(Fly(b,inc*D,phase*D,bias))passed++;else failed++;
            }
            Console.WriteLine("radius {0} inclination {1} pass {2}/8",b.Radius,inc,passed-start);
        }
        var vall=new AirlessWorld(300000,207481499474,105962.0889,100000,0,null);
        foreach(double phase in new[]{0,66,89.99,171})foreach(double bias in new[]{.99,1.01}){
            if(Fly(vall,63.51*D,phase*D,bias))passed++;else failed++;
        }
        Console.WriteLine("3D {0} pass {1} fail max hand {2:F2} gap {3:F3} down {4:F3} side {5:F3}",passed,failed,maxRange,maxGap,maxDown,maxSide);
        return passed==264?0:1;
    }
}
