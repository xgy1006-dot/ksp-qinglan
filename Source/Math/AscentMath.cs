using System;
namespace QingLan.Transfers
{
    internal sealed class ClimbPlan
    {
        internal double Turn,Scale,Slope,Target,PeakQ,PeakG,DV,Circular,Ap,Pe,AscentTime,Remaining,Angle,MinMargin,ThrottleLoss,ActiveDV;
        internal int Final,LastAuthorized=-1;
        internal double Bend=0,Incidence=5.5,QCap=37,GCap=3.43;
        internal bool Optimized=false;
        internal ClimbPlan CopyControls(){
            return new ClimbPlan{Target=Target,Turn=Turn,Scale=Scale,Slope=Slope,Bend=Bend,Incidence=Incidence,QCap=QCap,GCap=GCap,Optimized=Optimized};
        }
        internal State AtAp;
        internal Power Engine;
    }
    // Two-dimensional rotating Kerbin model for choosing the pitch program.
    // Pressure and temperature are interpolated from the stock atmosphere knots.
    internal static class AscentMath
    {
        const double Radius=600000,Mu=3.5316e12,Omega=2*Math.PI/21549.42518309;
        internal const double MaxQ=40,MaxG=3.5;
        internal static readonly double[] heights={0,1241,2440,3597,4715,5794,6837,7843,8815,10786,12101,13417,16678,21143,26978,33594,42082,49312,56670,62301,70000};
        internal static readonly double[] press={101.325,84.029,69.681,57.78,47.909,39.721,32.932,27.301,22.632,15.368,11.873,9.173,4.842,2.05,.6906,.2202,.05768,.01754,.004592,.001497,0};
        internal static readonly double[] temps={288.15,216.65,216.65,228.65,270.65,270.65,214.65,186.95,186.95};
        internal static readonly double[] tempH={0,8815,16050,25729,37879,41129,57440,68798,70000};
        internal static double Interp(double h,double[] x,double[] y)
        {
            if(h<=0)return y[0];
            for(int i=1;i<x.Length;i++)if(h<x[i])return y[i-1]+(y[i]-y[i-1])*(h-x[i-1])/(x[i]-x[i-1]);
            return y[y.Length-1];
        }
        // Called before the director releases authority and restores 1x.
        internal static string Interlock(bool packed,int rateIndex,bool controllable)
        {
            if(!packed&&rateIndex==0&&controllable)return null;
            string why=rateIndex!=0?"上升期间时间倍率改变":packed?"上升期间载具已打包":"上升期间载具不可控";
            return why+" (packed="+packed+", index="+rateIndex+", controllable="+controllable+")";
        }
        internal static double LaunchTime(ClimbPlan p,double now,double longitude,double departure,double axis,double rotation)
        {
            double n=Math.Sqrt(Mu/Math.Pow(Radius+p.Target,3)),w=2*Math.PI/rotation;
            double delta=axis-longitude-p.Angle-w*(departure-p.AscentTime-now);
            double period=2*Math.PI/(n-w);
            double minimum=2*period;
            double coast=minimum+((delta/(n-w))%period+period)%period;
            return departure-coast-p.AscentTime;
        }
        // Initial timing seed only. Recompute the transfer from the actual
        // parking orbit once the vehicle has left the atmosphere.
        internal static double StationDelay(ClimbPlan p,double launchLongitude,double targetLongitude,double radius,double margin){
            double parking=Radius+p.Target;
            double nt=Math.Sqrt(Mu/(radius*radius*radius)),np=Math.Sqrt(Mu/(parking*parking*parking));
            if(!(radius>Radius+70000&&Math.Abs(radius-parking)>5000&&nt>Omega&&margin>=0))
                throw new ArgumentException("请把停泊轨道与目标轨道错开至少 5 km");
            double flight=Math.PI*Math.Sqrt(Math.Pow((parking+radius)*.5,3)/Mu);
            double phase=launchLongitude+p.Angle+np*margin+Math.PI-targetLongitude-nt*(p.AscentTime+margin+flight);
            double period=2*Math.PI/(nt-Omega);
            return 20+((phase/(nt-Omega)-20)%period+period)%period;
        }
        internal static double Pitch(ClimbPlan plan,double speed,double vertical,double pressure)
        {
            if(speed<plan.Turn)return 90;
            double a=Math.Max(0,90*Math.Exp(-(speed-plan.Turn)/plan.Scale)-plan.Slope*speed);
            double prograde=Math.Asin(Math.Max(-1,Math.Min(1,vertical/Math.Max(1,speed))))*180/Math.PI;
            double limit=Math.Max(5,110/Math.Max(1,pressure));
            return Math.Min(90,Math.Max(0,Math.Max(prograde-limit,Math.Min(prograde+limit,a))));
        }
        internal static double Throttle(double q,double acceleration,double vertical,double altitude)
        {
            double g=Math.Min(1,MaxG*9.81/acceleration);
            double dynamic=1;
            if(q>MaxQ*.78){
                double hold=(9.81+Math.Max(0,vertical)*Math.Max(0,vertical)/11000)/acceleration;
                dynamic=Math.Max(.18,Math.Min(1,hold+(MaxQ-q)*.09));
            }
            return Math.Min(g,altitude<500?1:dynamic);
        }
        static double Apo(double radius,double radial,double east)
        {
            double orbit=1/(2/radius-(radial*radial+east*east)/Mu);
            if(orbit<0)return double.PositiveInfinity;
            return orbit*(1+Math.Sqrt(Math.Max(0,1-radius*radius*east*east/(orbit*Mu))))-Radius;
        }
        // Midpoint quadrature in local polar coordinates, with an explicit
        // zero-thrust staging interval. Speed is inertial east plus radial.
        internal static ClimbPlan Simulate(LaunchStack vehicle,ClimbPlan seed,double step,double dragScale=1,double thrustScale=1,double lag=.55)
        {
            var plan=new ClimbPlan{Target=seed.Target,Turn=seed.Turn,Scale=seed.Scale,Slope=seed.Slope};
            double r=Radius+120,u=0,v=Omega*r,angle=0,dv=0,wait=0,actual=Math.PI/2;
            int stage=0;
            PadStage motor=vehicle.Stages[0];
            double mass=motor.Start,fuel=motor.Fuel;
            bool coastMode=false;
            for(double time=0;time<750;){
                double height=r-Radius,ap=Apo(r,u,v);
                if(!(height>=0&&u>=-5&&ap<3000000))return null;
                if(ap>=plan.Target)coastMode=true;
                if(coastMode&&ap<plan.Target-65)coastMode=false;
                if(coastMode&&height>=70500){
                    State state=new State(new V3(r,0,0),new V3(u,v,0));
                    var coast=new CoastArc(state,Mu);
                    double eta=coast.Period/2-coast.Time;
                    if(!(eta>0&&eta<650&&ap-plan.Target<4000))return null;
                    double vc=Math.Sqrt(Mu/(Radius+ap));
                    double circle=vc-v*r/(Radius+ap);
                    if(!(circle>5&&circle<1600))return null;
                    double need=mass*(1-Math.Exp(-(circle+20)/(motor.Isp*9.80665)));
                    if(need>fuel-motor.Reserve){
                        if(stage+1>=vehicle.Stages.Count)return null;
                        wait=(motor.Index-vehicle.Stages[stage+1].Index)*1.5;
                        motor=vehicle.Stages[++stage];mass=motor.Start;fuel=motor.Fuel;
                        need=mass*(1-Math.Exp(-(circle+20)/(motor.Isp*9.80665)));
                    }
                    var engine=new Power{Mass=mass,Thrust=motor.Thrust*thrustScale,Isp=motor.Isp};
                    engine.Thrust=Math.Min(engine.Thrust,MaxG*9.81*(mass-need));
                    double margin=eta-wait-engine.Lead(circle);
                    if(!(margin>18&&need<motor.Start&&fuel-need>motor.Reserve&&engine.Time(circle)*vc/(Radius+ap)<.56))return null;
                    plan.MinMargin=margin;plan.AscentTime=time+eta;plan.Circular=circle;
                    plan.DV=dv+circle;plan.Final=stage;plan.Ap=ap;plan.Pe=coast.Peri-Radius;
                    plan.ActiveDV=plan.Remaining=engine.Ve*Math.Log(mass/(mass-fuel))-circle;
                    for(int j=stage+1;j<vehicle.Stages.Count;j++)plan.Remaining+=vehicle.Stages[j].DV;
                    State high=coast.At(eta);
                    plan.AtAp=high;plan.Engine=engine;
                    plan.Angle=angle+Math.Atan2(high.R.Y,high.R.X);
                    return plan;
                }
                if(!coastMode&&fuel<=motor.Reserve+1e-7){
                    if(stage+1>=vehicle.Stages.Count)return null;
                    var next=vehicle.Stages[stage+1];
                    if(motor.Index-next.Index>2&&height<30000)return null;
                    wait=1.4*(motor.Index-next.Index-1)+.15;
                    motor=next;stage++;mass=motor.Start;fuel=motor.Fuel;
                }
                double relative=v-Omega*r,speed=Math.Sqrt(u*u+relative*relative);
                double pressure=Interp(height,heights,press),temp=Interp(height,tempH,temps);
                double rho=pressure*1000/(287.05*temp),q=.0005*rho*speed*speed;
                double pitch=Pitch(plan,speed,u,q)*Math.PI/180;
                double thrust=motor.ThrustAt(pressure/101.325)*thrustScale;
                double throttle=wait>0||coastMode?0:Throttle(q,thrust/mass,u,height);
                double rate=throttle*motor.Flow*thrustScale;
                double h=wait>0?Math.Min(wait,step):coastMode?step:Math.Min(step,(fuel-motor.Reserve)/rate);
                if(!coastMode&&ap>plan.Target-3000)h=Math.Min(h,.02);
                if(!(h>0))return null;
                if(wait>0)wait=Math.Max(0,wait-h);
                double accel=thrust*throttle/(mass-.5*h*rate);
                plan.PeakG=Math.Max(plan.PeakG,accel/9.81);plan.PeakQ=Math.Max(plan.PeakQ,q);
                if(q>MaxQ*1.12)return null;
                double mach=speed/Math.Sqrt(1.4*287.05*temp);
                double change=(pitch-actual)*(1-Math.Exp(-h/Math.Max(.02,lag)));
                actual+=Math.Max(-.20*h,Math.Min(.20*h,change));pitch=actual;
                double alpha=pitch-Math.Atan2(u,relative);
                double force=q*vehicle.CdA*dragScale/(mass*Math.Max(1,speed));
                double drag=force*(1+.7*Math.Exp(-Math.Pow((mach-1.05)/.34,2))+.844*Math.Max(0,Math.Min(1,(mach-.95)*2)));
                double lift=force*2.391*Math.Sin(alpha)*Math.Cos(alpha);
                double ax=accel*Math.Sin(pitch)-drag*u+lift*relative;
                double ay=accel*Math.Cos(pitch)-drag*relative-lift*u;
                double half=r+u*h*.5,ur=u+(ax+v*v/r-Mu/(r*r))*h*.5;
                double vt=v+(ay-u*v/r)*h*.5;
                r+=ur*h;angle+=vt/half*h;
                u+=(ax+vt*vt/half-Mu/(half*half))*h;v+=(ay-ur*vt/half)*h;
                dv+=accel*h;fuel-=rate*h;mass-=rate*h;time+=h;
                if(throttle>0)plan.ThrottleLoss+=h*(1-throttle);
            }
            return null;
        }
        internal static ClimbPlan Optimize(LaunchStack vehicle,double altitude)
        {
            if(!(altitude>=80000&&altitude<=160000))throw new ArgumentException("自动发射支持 80 至 160 km");
            ClimbPlan best=null;double score=double.PositiveInfinity;
            foreach(double start in new[]{35.0,55,75,100,130})
            foreach(double scale in new[]{440.0,520,620,720,820,940,1100,1280})
            foreach(double slope in new[]{.002,.005,.009}){
                var a=Simulate(vehicle,new ClimbPlan{Target=altitude,Turn=start,Scale=scale,Slope=slope},.65);
                if(a==null)continue;
                double value=a.Remaining-.05*a.DV-.3*a.PeakQ;
                if(-value>=score)continue;
                var b=Simulate(vehicle,a,.5,1.5,.97);
                var c=Simulate(vehicle,a,.5,.6,1.02);
                if(b==null||c==null||a.Final!=b.Final||a.Final!=c.Final)continue;
                double risk=Math.Max(0,a.Remaining-Math.Min(b.Remaining,c.Remaining));
                if(-value+risk<score){
                    var result=Simulate(vehicle,a,.1);
                    if(result==null||result.Final!=a.Final)continue;
                    score=-value+risk;best=result;
                }
            }
            if(best==null)throw new ArgumentException("未找到有圆化余量的上升轨迹 "+vehicle.Boundary);
            return best;
        }
    }
}
