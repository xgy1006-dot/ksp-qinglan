using System;
using System.Collections.Generic;
namespace QingLan.Transfers
{
    // Local, equatorial eastbound trajectory. Elevations relative to the selected site.
    internal struct AirlessWorld
    {
        internal double Radius,Mu,Period,Parking,MinimumMass,SpinProjection;
        // Along-track distance since deorbit. Use a common zero-height landing plain.
        internal Func<double,double> Terrain;
        internal bool Clear(double distance,double height)
        {
            if(Terrain==null)return true;
            double elevation=Terrain(distance);
            return elevation<=0||height>=elevation+300;
        }
        internal AirlessWorld(double radius,double mu,double period,double parking,double reserve,Func<double,double> terrain)
        {
            Radius=radius;Mu=mu;Period=period;SpinProjection=1;Parking=parking;MinimumMass=reserve;Terrain=terrain;
        }
        internal double G {get{return Mu/(Radius*Radius);}}
    }
    internal sealed class Approach
    {
        internal double Peri,Lead,First,Brake,Terminal,Time,Range,Hand,Speed,Down,MassFraction,Touch,Drift;
        internal double Coast;
        internal readonly List<double> Heights=new List<double>();
        internal readonly List<double> Speeds=new List<double>(),Distances=new List<double>();
        internal double Reference(double speed,ref int cursor)
        {
            int end=Speeds.Count-1;
            while(cursor<end-1&&Speeds[cursor+1]>speed)cursor++;
            double f=(Speeds[cursor]-speed)/Math.Max(.000001,Speeds[cursor]-Speeds[cursor+1]);
            return Distances[cursor]+Math.Max(0,Math.Min(1,f))*(Distances[cursor+1]-Distances[cursor]);
        }
        internal double Total{get{return First+Brake+Terminal;}}
    }
    internal static class ApproachMath
    {
        static double Clamp(double x,double a,double b){return Math.Max(a,Math.Min(b,x));}
        // East and upward components of commanded acceleration. Keep 7.5%
        // authority to catch a late burn, using error at equal ground speed.
        internal static V3 Braking(double h,double g,double radius,double v,double side,double up,double a,double offset)
        {
            if(!(h>0&&radius>0&&a>g&&g>0&&TransferMath.Valid(h+g+radius+v+side+up+a+offset)))
                throw new ArgumentException("主制动输入异常");
            double time=Math.Max(0,side)/(.93*a);
            double goal=-Clamp((h-850)/(time+10),.75,.45*Math.Sqrt(2*g*h));
            double radial=g-v*v/radius+(goal-up)*.16;
            double ay=Clamp(radial,0,.82*a);
            double limit=Math.Sqrt(a*a-ay*ay);
            double correction=Clamp(3*offset*limit/(side*side+225),-.12,.075);
            double ax=-Math.Min((.925+correction)*limit,Math.Max(0,side)*.75);
            return new V3(ax,ay,0);
        }
        internal static Approach Fly(AirlessWorld world,double twr,double isp,double perigee,double lead,
                                     double step,double thrustFactor=1,double early=0,Approach guide=null,bool record=false,double lag=0)
        {
            if(!(world.Radius>0&&world.Mu>0&&world.Period>0&&world.Parking>perigee&&perigee>0&&
                twr>=2&&isp>0&&step>0&&step<=.5&&thrustFactor>0&&lead+early>=0))return null;
            double mu=world.Mu,baseR=world.Radius,r0=baseR+world.Parking,rp=baseR+perigee;
            double omega=world.SpinProjection*2*Math.PI/world.Period,exhaust=isp*9.80665;
            double circular=Math.Sqrt(mu/r0),injection=circular*Math.Sqrt(2*rp/(rp+r0));
            var arc=new CoastArc(new State(new V3(r0,0,0),new V3(0,injection,0)),mu);
            double coast=arc.Period*.5-lead-early;
            if(coast<0)return null;
            if(world.Terrain!=null){
                // Samples spaced no farther than approximately 250 m along the coast.
                double interval=250/Math.Sqrt(2*mu/baseR);
                for(double t=0;t<coast;t+=interval){
                    V3 p=arc.At(t).R;
                    double phase=t==0?0:Math.Atan2(p.Y,p.X);
                    if(!world.Clear((phase-omega*t)*baseR,p.Len-baseR))return null;
                }
            }
            var x=arc.At(coast);
            var plan=new Approach{Peri=perigee,Lead=lead,Time=coast,Coast=coast,First=circular-injection};
            double r=x.R.Len,u=x.V.Dot(x.R.Unit),v=x.R.Cross(x.V).Len/r;
            double angle=Math.Atan2(x.R.Y,x.R.X)-omega*coast;
            double force=world.G*twr*thrustFactor,mass=Math.Exp(-plan.First/exhaust);
            bool terminal=false;
            double tilt=Math.PI*.5;
            int cursor=0;
            double aim=guide==null?double.NaN:guide.Range/baseR;
            // During the main burn track descent speed, leaving the remaining
            // thrust for braking. Decelerate the final metres/s with a taper
            // so that the handoff has negligible lateral speed and tilt.
            for(int k=0;k*step<2200;k++){
                double h=r-baseR,g=mu/(r*r),a=force/mass,side=v-omega*r;
                if(!world.Clear(angle*baseR,h))return null;
                if(h<=0){
                    if(!terminal||Math.Abs(u)>.5||Math.Abs(side)>.1)return null;
                    plan.Touch=-u;plan.MassFraction=mass;plan.Range=angle*baseR;
                    plan.Drift=(angle-aim)*baseR;
                    return plan;
                }
                double ax,ay;
                if(!terminal&&Math.Abs(side)<(lag>0?3:.3)&&(lag==0||Math.Abs(tilt)<.26)){
                    if(double.IsNaN(aim))aim=angle;
                    var test=new LandingSample{Up=new V3(1,0,0),Velocity=new V3(u,side,0),ToSite=new V3(0,(aim-angle)*baseR,0),
                        Height=h,TargetHeight=h,Gravity=g,Available=a};
                    if(!LandingMath.CanStart(test))return null;
                    plan.Hand=h;plan.Down=-u;plan.Speed=side;
                    terminal=true;
                }
                if(!terminal){
                    if(record){plan.Speeds.Add(side);plan.Distances.Add(angle*baseR);plan.Heights.Add(h);}
                    double offset=guide==null?0:angle*baseR-guide.Reference(side,ref cursor);
                    V3 demand=Braking(h,g,r,v,side,u,a,offset);
                    ax=demand.X;ay=demand.Y;
                    double desired=Math.Atan2(-ax,ay);
                    if(lag>0){
                        tilt+=Clamp((desired-tilt)*step/lag,-.5*step,.5*step);
                        double accelNow=MainThrottle(demand,a,tilt)*a;
                        ax=-accelNow*Math.Sin(tilt);ay=accelNow*Math.Cos(tilt);
                    }else tilt=desired;
                }else{
                    var s=new LandingSample{Up=new V3(1,0,0),Velocity=new V3(u,side,0),ToSite=new V3(0,(aim-angle)*baseR,0),
                        Height=h,TargetHeight=h,Gravity=g,Available=a};
                    var d=LandingMath.Guide(s);
                    ax=d.Demand.Y;ay=d.Demand.X;
                }
                double accel=Math.Sqrt(ax*ax+ay*ay);
                double dt=terminal?Math.Min(.04,step):step;
                double next=mass*(1-accel*dt/exhaust);
                if(!(next>Math.Max(.04,world.MinimumMass)&&next<=mass))return null;
                double dv=exhaust*Math.Log(mass/next);
                if(terminal)plan.Terminal+=dv;else plan.Brake+=dv;
                double ratio=accel>0?dv/(accel*dt):1;
                ax*=ratio;ay*=ratio;
                double midR=r+u*dt*.5,midU=u+(ay-g+v*v/r)*dt*.5,midV=v+(ax-u*v/r)*dt*.5;
                u+=dt*(ay-mu/(midR*midR)+midV*midV/midR);
                v+=dt*(ax-midU*midV/midR);
                angle+=dt*(midV/midR-omega);
                r+=dt*midU;mass=next;plan.Time+=dt;
            }
            return null;
        }
        internal static double MainThrottle(V3 d,double a,double tilt)
        {
            double f=d.Len/a;
            // As the vehicle rotates upright avoid reversing horizontal velocity.
            if(tilt>.05&&-d.X<d.Y*2)
                f=Math.Min(f,Math.Max(.12,d.Y/a)+Math.Max(0,-d.X)/(a*Math.Sin(tilt))*.65);
            return Clamp(f,0,1);
        }
        internal static Approach Optimize(AirlessWorld w,double twr,double isp)
        {
            if(!(twr>=2&&w.Parking>=9000&&w.Parking<w.Radius*.5&&isp>0&&w.MinimumMass>=0&&
                w.MinimumMass<1&&w.Period>0&&w.Mu>0&&TransferMath.Valid(twr+isp+w.Parking+w.Mu+w.Period+w.Radius)))return null;
            Approach best=null;
            double burn=Math.Sqrt(w.Mu/w.Radius)/(w.G*twr);
            foreach(double pe in new[]{1500.0,2500,4000,6000,8500})
                foreach(double fraction in new[]{.2,.45,.7,1,1.35,1.8}){
                    var trial=Fly(w,twr,isp,pe,fraction*burn,.16);
                    if(trial==null||trial.Hand<650||trial.Hand>3600)continue;
                    if(best==null||trial.Total<best.Total)best=trial;
                }
            return best==null?null:Fly(w,twr,isp,best.Peri,best.Lead,.04,1,0,null,true);
        }
    }
}
