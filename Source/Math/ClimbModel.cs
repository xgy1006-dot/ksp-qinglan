using System;

namespace QingLan.Transfers
{
    internal sealed class ClimbEnvironment
    {
        internal double Radius=600000,Mu=3.5316e12,Omega=2*Math.PI/21549.42518309,Pad=100,Top=70000;
        internal double Gas=287.05,Gamma=1.4;
        internal double[] PressureH=AscentMath.heights,Pressure=AscentMath.press,TempH=AscentMath.tempH,Temp=AscentMath.temps;
        internal double MaxQ=40,MaxG=3.5,MaxIncidence=8,MaxSpeed=2700,MaxFlux=650;
        internal double Lag=1.1,Slew=9,NormalSlope=2.39;
    }
    internal sealed class ClimbResult
    {
        internal ClimbPlan Plan;
        internal double Drag,Gravity,Steer,Pressure,Normal,Closure,Burn,Time,PeakAlpha,PeakFlux,PeakSpeed,Pe,Ap,Ecc,Energy,Reserve;
        internal double[] StageDV,Used,StageEnd;
    }
    internal struct ClimbPoint
    {
        internal int Stage;
        internal double Time,Altitude,Mass,Speed,Fpa,Pitch,Throttle,Q,Drag,G,DV,Pe,Ap;
    }
    internal sealed class ClimbModel
    {
        internal readonly LaunchStack Stack;
        internal readonly ClimbEnvironment Air;
        internal readonly ClimbDrag[] Profiles;
        internal string Reason;
        const double Rad=Math.PI/180;
        internal ClimbModel(LaunchStack vehicle,ClimbDrag[] profiles,ClimbEnvironment air)
        {
            Stack=vehicle;Profiles=profiles;Air=air;
            if(vehicle.Stages.Count<2||vehicle.Stages.Count>4||profiles.Length!=vehicle.Stages.Count)
                throw new ArgumentException("优化上升要求 2 至 4 个可识别串联级");
        }
        ClimbResult Reject(string reason){Reason=reason;return null;}

        // Speed-referenced pitch program. The last knot can flatten a steep climb
        // or sustain altitude on a low-thrust upper stage. Limit incidence at high q.
        internal static double Pitch(ClimbPlan p,double speed,double vertical,double q)
        {
            if(speed<p.Turn)return 90;
            double pro=Math.Asin(Math.Min(1,Math.Max(-1,vertical/Math.Max(speed,1))))/Rad;
            double request=90*Math.Exp(-(speed-p.Turn)/p.Scale)-speed*p.Slope+
                p.Bend*Math.Max(0,1-Math.Abs(speed-630)/500);
            double bound=q<1?45:Math.Min(q>=3?p.Incidence:16,Math.Max(4,92/q));
            return Math.Max(0,Math.Min(90,Math.Max(pro-bound,Math.Min(pro+bound,request))));
        }
        internal static double Throttle(ClimbPlan p,double q,double accel,double speed,double vertical,double alt)
        {
            double g=Math.Min(1,p.GCap*9.81/accel);
            if(q<.70*p.QCap||alt<500)return g;
            // d(log q)/dt = 2 a_parallel/V - vertical/H. Use a bounded
            // pressure feedback term to recover full power past the peak.
            double hold=(9.81*vertical/Math.Max(speed,1)+speed*vertical/12000)/accel;
            return Math.Min(g,Math.Max(.15,hold+.12*(p.QCap-q)));
        }
        internal ClimbResult Fly(ClimbPlan seed,double step,double dragScale=1,double thrustScale=1,
            double load=0,double fill=1,bool exact=true,bool gravityTurn=false,Action<ClimbPoint> sample=null)
        {
            Reason="";
            var a=Air;double mu=a.Mu;
            double r=a.Radius+a.Pad,u=0,v=a.Omega*r,initial=v,actual=Math.PI/2,angle=0,wait=0;
            int index=0,count=Stack.Stages.Count;
            var p=seed.CopyControls();
            var z=new ClimbResult{Plan=p,StageDV=new double[count],Used=new double[count],StageEnd=new double[count]};
            double[] start=new double[count];
            double extra=load;
            for(int i=count-1;i>=0;i--){
                var s=Stack.Stages[i];extra+=(fill-1)*s.Fuel;start[i]=s.Start+extra;
                if(!(s.Fuel*fill>s.Reserve&&start[i]>s.Fuel*fill))return Reject("推进剂或质量无效");
            }
            var motor=Stack.Stages[0];
            double mass=start[0],fuel=motor.Fuel*fill;
            if(!(p.Target>=80000&&p.Target<=160000&&step>0&&thrustScale>0&&dragScale>0&&
                motor.TWR*motor.Start*thrustScale/mass>1.08))return Reject("目标高度或起飞推重比不满足要求");
            bool coast=false;double recordAt=0;
            for(double t=0;t<750;){
                double alt=r-a.Radius,inv=2/r-(u*u+v*v)/mu;
                if(!(alt>0&&u>=-5&&inv>0))return Reject("下坠或逃逸");
                double ap=(1+Math.Sqrt(Math.Max(0,1-r*r*v*v*inv/mu)))/inv-a.Radius;
                if(ap>=p.Target)coast=true;
                if(coast&&ap<p.Target-65)coast=false;
                double east=v-a.Omega*r,speed=Math.Sqrt(u*u+east*east);
                double pressure=AscentMath.Interp(alt,a.PressureH,a.Pressure);
                double temp=AscentMath.Interp(alt,a.TempH,a.Temp);
                double rho=1000*pressure/(a.Gas*temp),q=.0005*rho*speed*speed;
                if(coast&&alt>a.Top+500&&wait<=0){
                    var begin=new State(new V3(r,0,0),new V3(u,v,0));
                    var arc=new CoastArc(begin,mu);
                    double eta=arc.Period*.5-arc.Time;
                    if(!(eta>15&&eta<650&&Math.Abs(ap-p.Target)<1900))return Reject("错过圆化点");
                    State high=arc.At(eta);
                    double circle=Math.Sqrt(mu/high.R.Len)-high.V.Len;
                    if(!(circle>5&&circle<1600))return Reject("圆化速度越界");
                    double need=mass*(1-Math.Exp(-(circle+20)/(motor.Isp*9.80665)));
                    if(need+motor.Reserve>fuel){
                        if(index+1>=count)return Reject("圆化燃料不足");
                        z.StageEnd[index]=t;
                        wait=1.45*(motor.Index-Stack.Stages[index+1].Index)+.15;
                        motor=Stack.Stages[++index];mass=start[index];fuel=motor.Fuel*fill;
                        need=mass*(1-Math.Exp(-(circle+20)/(motor.Isp*9.80665)));
                    }
                    var engine=new Power{Mass=mass,Isp=motor.Isp,Thrust=motor.Thrust*thrustScale};
                    engine.Thrust=Math.Min(engine.Thrust*PrecisionGuidance.CircularLimit(engine,circle),a.MaxG*9.81*(mass-need));
                    double margin=eta-wait-engine.Lead(circle);
                    if(!(margin>20&&fuel>need+motor.Reserve&&engine.Time(circle)*high.V.Len/high.R.Len<.5))
                        return Reject("圆化余量不足");
                    p.MinMargin=margin;p.Final=index;p.Pe=arc.Peri-a.Radius;p.Ap=ap;
                    p.AtAp=high;p.Engine=engine;p.AscentTime=t+eta;p.Angle=angle+Math.Atan2(high.R.Y,high.R.X);
                    p.Circular=circle;p.DV+=circle;
                    if(!exact)return z;
                    try{
                        var approach=new CoastArc(high,mu);
                        var goal=new CoastArc(new State(high.R,high.V+high.V.Unit*circle),mu);
                        var burn=FiniteBurn.Solve(0,high.V.Unit*circle,engine,mu,approach.At,goal.At);
                        if(eta+burn.Start-wait<18)return Reject("有限圆化对准时间不足");
                        var x=approach.At(burn.Start);
                        z.Gravity+=begin.V.Len-x.V.Len;
                        double dt=burn.Duration/96,used=engine.Thrust*dt/engine.Ve;
                        V3 dir=burn.Impulse.Unit;
                        for(int j=0;j<96;j++){
                            var end=FiniteBurn.Integrate(x,mu,engine,dir,dt,1);
                            double dv=engine.Ve*Math.Log(engine.Mass/(engine.Mass-used));
                            var mid=(x.V+end.V).Unit;
                            z.Steer+=dv*(1-mid.Dot(dir));
                            var pos=(x.R+end.R)*.5;
                            z.Gravity+=mu*dt*mid.Dot(pos.Unit)/(pos.Len*pos.Len);
                            engine.Mass-=used;x=end;
                        }
                        var orbit=new CoastArc(x,mu);
                        z.Pe=orbit.Peri-a.Radius;z.Ap=-2*mu/orbit.Energy-orbit.Peri-a.Radius;
                        z.Ecc=(z.Ap-z.Pe)/(z.Ap+z.Pe+2*a.Radius);
                        if(!(Math.Abs(z.Pe-p.Target)<2000&&Math.Abs(z.Ap-p.Target)<2000))return Reject("圆化误差超过 2 km");
                        p.Circular=engine.Ve*Math.Log(mass/engine.Mass);
                        p.DV+=p.Circular-circle;z.StageDV[index]+=p.Circular;z.Used[index]+=mass-engine.Mass;
                        z.Time=t+eta+burn.Start+burn.Duration;z.StageEnd[index]=z.Time;z.Burn+=burn.Duration;
                        p.PeakG=Math.Max(p.PeakG,engine.Accel/9.81);
                        fuel-=mass-engine.Mass;z.Reserve=fuel;
                        p.ActiveDV=p.Remaining=engine.Ve*Math.Log(engine.Mass/(engine.Mass-fuel));
                        for(int i=index+1;i<count;i++){p.Remaining+=Stack.Stages[i].DV;z.Reserve+=Stack.Stages[i].Fuel*fill;}
                        z.Closure=p.DV-(x.V.Len-initial+z.Gravity+z.Drag+z.Normal+z.Steer);
                        z.Energy=(orbit.Energy-initial*initial)*.5+mu/(a.Radius+a.Pad);
                        if(!(fuel>motor.Reserve&&p.PeakG<=a.MaxG+(p.Optimized?.001:.04)&&Math.Abs(z.Closure)<1))return Reject("末段过载、质量或积分精度不足");
                        return z;
                    }catch(ArgumentException){return Reject("有限推力圆化无解");}
                }
                if(!coast&&fuel<=motor.Reserve+1e-7){
                    if(index+1>=count)return Reject("上升燃料不足");
                    int actions=motor.Index-Stack.Stages[index+1].Index;
                    if(actions>2&&(alt<30000||q>=5))return Reject("整流罩分离过早");
                    wait=1.45*(actions-1)+.15;z.StageEnd[index]=t;
                    motor=Stack.Stages[++index];mass=start[index];fuel=motor.Fuel*fill;
                }
                double pitch=(seed.Optimized?Pitch(p,speed,u,q):AscentMath.Pitch(p,speed,u,q))*Rad;
                if(gravityTurn){
                    // Fixed pitchover, then follow air-relative prograde down to the horizon.
                    double prograde=Math.Atan2(u,east);
                    pitch=speed<65?Math.PI/2:speed<140?82*Rad:
                        Math.Max(0,prograde*Math.Min(1,Math.Max(0,(52000-alt)/30000)));
                }
                if(coast)pitch=Math.Atan2(u,Math.Max(1,speed));
                double thrust=motor.ThrustAt(pressure/101.325)*thrustScale;
                double throttle=wait>0||coast?0:seed.Optimized?Throttle(p,q,thrust/mass,speed,u,alt):AscentMath.Throttle(q,thrust/mass,u,alt);
                double flow=motor.Flow*thrustScale*throttle;
                double h=wait>0?Math.Min(wait,step):flow==0?step:Math.Min(step,(fuel-motor.Reserve)/flow);
                if(!coast&&ap>p.Target-3000)h=Math.Min(h,.02);
                if(!(h>0))return Reject("步长无效");
                wait=Math.Max(0,wait-h);
                double accel=thrust*throttle/(mass-.5*h*flow);
                double delta=(pitch-actual)*(1-Math.Exp(-h/a.Lag)),limit=a.Slew*Rad*h;
                actual+=Math.Max(-limit,Math.Min(limit,delta));
                double alpha=speed>1?actual-Math.Atan2(u,east):0;
                double mach=speed/Math.Sqrt(a.Gamma*a.Gas*temp);
                double area=q>0?Profiles[index].Area(mach,alpha,rho*speed):0;
                double drag=q*area*dragScale/(mass*Math.Max(1,speed));
                double normal=drag*a.NormalSlope*Math.Sin(alpha)*Math.Cos(alpha);
                if(sample!=null&&t>=recordAt){
                    sample(new ClimbPoint{Stage=index+1,Time=t,Altitude=alt,Mass=mass,Speed=speed,
                        Fpa=Math.Atan2(u,east)/Rad,Pitch=actual/Rad,Throttle=throttle,Q=q,Drag=drag*speed,
                        G=accel/9.81,DV=p.DV,Pe=2/inv-ap-2*a.Radius,Ap=ap});
                    recordAt+=1;
                }
                double ax=accel*Math.Sin(actual)-drag*u+normal*east;
                double ay=accel*Math.Cos(actual)-drag*east-normal*u;
                double half=r+u*h*.5,ur=u+(ax+v*v/r-mu/(r*r))*h*.5;
                double vt=v+(ay-u*v/r)*h*.5,ds=h/Math.Sqrt(ur*ur+vt*vt);
                z.Gravity+=mu*ur*ds/(half*half);
                z.Drag+=drag*(u*ur+east*vt)*ds;
                z.Normal+=normal*(u*vt-east*ur)*ds;
                z.Steer+=accel*(h-(Math.Sin(actual)*ur+Math.Cos(actual)*vt)*ds);
                z.Pressure+=(motor.Thrust*thrustScale-thrust)*throttle*h/(mass-.5*h*flow);
                r+=ur*h;angle+=vt/half*h;
                u+=(ax+vt*vt/half-mu/(half*half))*h;v+=(ay-ur*vt/half)*h;
                p.DV+=accel*h;z.StageDV[index]+=accel*h;z.Used[index]+=flow*h;
                fuel-=flow*h;mass-=flow*h;t+=h;if(flow>0)z.Burn+=h;
                p.PeakG=Math.Max(p.PeakG,accel/9.81);p.PeakQ=Math.Max(p.PeakQ,q);
                if(q>5)z.PeakAlpha=Math.Max(z.PeakAlpha,Math.Abs(alpha)/Rad);
                z.PeakSpeed=Math.Max(z.PeakSpeed,speed);
                z.PeakFlux=Math.Max(z.PeakFlux,Math.Sqrt(rho)*speed*speed*speed/1e6);
                if(q>a.MaxQ)return Reject("动压");
                if(accel>a.MaxG*9.81+(p.Optimized?0:.35))return Reject("过载");
                if(z.PeakAlpha>a.MaxIncidence)return Reject("攻角");
                if(speed>a.MaxSpeed)return Reject("空速");
                if(z.PeakFlux>a.MaxFlux)return Reject("热流代理");
            }
            return Reject("上升超时");
        }
    }
}
