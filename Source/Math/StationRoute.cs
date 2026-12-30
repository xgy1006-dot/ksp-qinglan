using System;

namespace QingLan.Transfers
{
    // Stage masses exclude everything above that stage. The terminal dry mass
    // includes payload and port, but not the separate monopropellant tank contents.
    internal sealed class VacuumStage
    {
        internal readonly double Dry,Fuel,Force,Isp,Arm;
        internal readonly int Engines;
        internal VacuumStage(double dry,double fuel,double force,double isp,int engines,double arm){
            Dry=dry;Fuel=fuel;Force=force;Isp=isp;Engines=engines;Arm=arm;
        }
        internal DriveModel Analyze(double mass){
            var d=new DriveModel{Mass=mass};
            for(int i=0;i<Engines;i++){
                d.Engine(Force/Engines,Isp,Isp);
                d.Nozzle(new V3(Arm,0,0),new V3(0,1,0),Force/Engines);
            }
            d.Feed(0,Fuel,d.MassRate);
            return d;
        }
    }

    internal sealed class VacuumStack
    {
        internal readonly VacuumStage[] Stages;
        internal readonly double Mono,Jet,Torque,Inertia,Rate,Port,Offset;
        internal VacuumStack(VacuumStage[] stages,double mono,double jet,double torque,double inertia,
            double rate,double port,double offset){
            Stages=stages;Mono=mono;Jet=jet;Torque=torque;Inertia=inertia;Rate=rate;Port=port;Offset=offset;
        }
        internal double Mass {
            get{double m=Mono;foreach(var s in Stages)m+=s.Dry+s.Fuel;return m;}
        }
        // Opposed, torque-balanced pairs along the three body axes.
        internal RcsAllocator Jets(double mass){
            var r=new RcsAllocator();
            for(int i=0;i<6;i++){
                double k=i<3?1:-1;
                r.Add(new V3(i%3==0?k:0,i%3==1?k:0,i%3==2?k:0),new V3(1,1,1),Jet/mass);
            }
            return r;
        }
    }

    internal sealed class StationSite
    {
        internal readonly double Mu,Radius,Spin,Deadline,Mass,Inertia;
        internal readonly V3 Site,Port;
        internal readonly State Station;
        internal StationSite(double mu,double radius,double spin,V3 site,State station,V3 port,
            double mass,double inertia,double deadline){
            Mu=mu;Radius=radius;Spin=spin;Site=site;Station=station;Port=port;
            Mass=mass;Inertia=inertia;Deadline=deadline;
        }
        internal V3 Gravity(V3 r){return r*(-Mu/Math.Pow(r.Len,3));}
        internal State Initial {get{return new State(Site,new V3(0,0,Spin).Cross(Site));}}
    }

    internal struct TrackPoint
    {
        internal V3 R,V,A;
        internal TrackPoint(V3 r,V3 v,V3 a){R=r;V=v;A=a;}
    }

    // C2 references only. Actual states come from sensors, never from this curve.
    internal sealed class StationRoute
    {
        internal readonly StationSite Site;
        internal readonly VacuumStack Vehicle;
        internal readonly V3 Pole;
        internal readonly double Parking,Angle,Lift,TurnStart,TurnEnd,Raise,Arrival;
        internal double Budget,Required,TurnCost;
        readonly double w,n,height,stationR;
        readonly V3 up,east,node,tangent,exit;
        const double Circle=2*Math.PI;
        static double Positive(double a){return a-Circle*Math.Floor(a/Circle);}
        static double Phase(V3 a,V3 b,V3 normal){return Math.Atan2(normal.Dot(a.Cross(b)),a.Dot(b));}
        internal static void Need(bool ok,string why){if(!ok)throw new InvalidOperationException(why);}

        internal StationRoute(StationSite site,VacuumStack vehicle,double durationScale=1){
            Site=site;Vehicle=vehicle;
            var goal=site.Station;
            stationR=goal.R.Len;
            Need(site.Mu>0&&site.Radius>0&&Math.Abs(site.Site.Len-site.Radius)<.01&&
                stationR>site.Radius+5000&&stationR<1.6*site.Radius,"发射点或目标高度超出范围");
            Pole=goal.R.Cross(goal.V).Unit;
            n=Math.Sqrt(site.Mu/Math.Pow(stationR,3));
            Need((goal.V-Pole.Cross(goal.R)*n).Len<1e-5&&site.Port.Dot(Pole)>=4&&
                site.Mass>0&&site.Inertia>0,"需同天体圆轨道站和无遮挡的轨道法向端口");
            height=.45*(stationR-site.Radius);
            Parking=site.Radius+height;
            w=Math.Sqrt(site.Mu/Math.Pow(Parking,3));
            up=site.Site.Unit;
            // Closest reachable plane. At the geographic singularity use
            // the station radius as a deterministic tangent, not longitude.
            V3 h=Pole-up*up.Dot(Pole);
            if(h.Len<1e-8)h=up.Cross(goal.R.Unit);
            h=h.Unit;east=h.Cross(up).Unit;
            Angle=Math.Acos(Math.Max(-1,Math.Min(1,h.Dot(Pole))));
            Lift=.94*durationScale/w;
            V3 line=h.Cross(Pole);
            node=line.Len>1e-7?line.Unit:east;
            double span=Angle<1e-7?0:Math.Max(.48,Angle*.91)*durationScale/w;
            double first=.5*w*Lift+w*(span*.5+60);
            double delta=Positive(Phase(up,node,h)-first);
            if(delta>Math.PI){node=node*(-1);delta-=Math.PI;}
            tangent=h.Cross(node);exit=Pole.Cross(node);
            TurnStart=Lift+60+delta/w;
            TurnEnd=TurnStart+span;
            double transfer=1.65*durationScale/w;
            double earliest=TurnEnd+70;
            // Arrival angle includes the integral of angular rate on the raised arc.
            double lead=Phase(node,goal.R.Unit,Pole)+n*(earliest+transfer)
                -w*(earliest-(TurnStart+TurnEnd)*.5)-.5*(w+n)*transfer;
            Raise=earliest+Positive(lead)/(w-n);
            Arrival=Raise+transfer;
            Need(Arrival+600<=site.Deadline,"相位等待超过任务时限");
            Audit();
        }

        // Quintic smoothstep and its first two derivatives and integral.
        static void Blend(double x,out double f,out double d,out double dd,out double integral){
            f=x*x*x*(10+x*(-15+6*x));d=30*x*x*(1-x)*(1-x);
            dd=60*x*(1-x)*(1-2*x);integral=x*x*x*x*(2.5+x*(-3+x));
        }
        static TrackPoint Polar(V3 u,V3 v,double a,double speed,double accel,
            double r,double dr,double ddr){
            V3 p=u*Math.Cos(a)+v*Math.Sin(a),q=v*Math.Cos(a)-u*Math.Sin(a);
            return new TrackPoint(p*r,p*dr+q*(r*speed),p*(ddr-r*speed*speed)+q*(2*dr*speed+r*accel));
        }
        internal TrackPoint At(double t){
            double x,f,d,dd,integral;
            if(t<Lift){
                x=t/Lift;Blend(x,out f,out d,out dd,out integral);
                // Positive pad clearance even before the cubic rise. Decay
                // inherited rotation with zero relative acceleration at t=0.
                double z=1-x;
                double shape=x*x*z*z*z,ds=x*z*z*(2-5*x),dds=2*z*(1-8*x+10*x*x);
                var p=Polar(up,east,w*Lift*integral,w*f,w*d/Lift,Site.Radius+height*(f+shape),
                    height*(d+ds)/Lift,height*(dd+dds)/(Lift*Lift));
                V3 spin=Site.Initial.V;
                p.R+=spin*(Lift*x*z*z*z*(1+3*x));
                p.V+=spin*(z*z*(1+2*x-15*x*x));
                p.A+=spin*(12*x*z*(5*x-3)/Lift);
                return p;
            }
            double mid=(TurnStart+TurnEnd)*.5;
            if(t<TurnEnd){
                var p=Polar(node,tangent,w*(t-mid),w,0,Parking,0,0);
                if(t<=TurnStart)return p;
                // Match the outgoing tangent coordinate, speed and acceleration
                // at the end of the burn. The normal component rotates continuously.
                double duration=TurnEnd-TurnStart,b=w*duration;
                x=(t-TurnStart)/duration;
                double y=Math.Sin(.5*b),v=b*Math.Cos(.5*b),a=-b*b*y;
                double c=10*y-4*v+.5*a,e=-15*y+7*v-a,g=6*y-3*v+.5*a;
                V3 axis=(exit-tangent)*Parking;
                p.R+=axis*(x*x*x*(c+x*(e+x*g)));
                p.V+=axis*(x*x*(3*c+x*(4*e+x*5*g))/duration);
                p.A+=axis*(x*(6*c+x*(12*e+x*20*g))/(duration*duration));
                return p;
            }
            if(t<Raise)return Polar(node,exit,w*(t-mid),w,0,Parking,0,0);
            double span=Arrival-Raise;
            x=Math.Min(1,(t-Raise)/span);Blend(x,out f,out d,out dd,out integral);
            double theta=w*(t-mid)+(n-w)*(span*integral+Math.Max(0,t-Arrival));
            double rise=stationR-Parking;
            var end=Polar(node,exit,theta,w+(n-w)*f,(n-w)*d/span,Parking+rise*f,rise*d/span,rise*dd/(span*span));
            V3 gap=Site.Port+Pole*110;
            end.R+=gap*f;end.V+=gap*(d/span);end.A+=gap*(dd/(span*span));
            return end;
        }
        internal bool Matches(State observed,double elapsed){
            State initial=Site.Station;
            double c=Math.Cos(n*elapsed),s=Math.Sin(n*elapsed);
            return (observed.R-initial.R*c-initial.V*(s/n)).Len<20&&
                (observed.V-initial.V*c+initial.R*(s*n)).Len<.3;
        }
        void Audit(){
            var s=Vehicle;
            double mass=s.Mass;
            Need(s.Stages.Length>0&&s.Port>0&&s.Inertia>0&&s.Rate>=.08,"姿控或对接口能力不足");
            Need(s.Jet>0&&s.Jets(mass).Capability(s.Torque)>=.015&&s.Mono>0&&s.Mono<mass&&240*9.80665*Math.Log(mass/(mass-s.Mono))>=50,"RCS 推力或推进剂不足");
            foreach(var stage in s.Stages){
                var motor=stage.Analyze(mass);
                Need(stage.Dry>0&&motor.Problem(.99)==null,"推进级无效");
                Need((s.Torque-motor.Offset*motor.Thrust)/s.Inertia>.012,"推力偏心超出姿控力矩余量");
                Budget+=motor.Budget;mass-=stage.Dry+stage.Fuel;
            }
            Need(s.Stages[0].Force/s.Mass>1.1*Site.Gravity(Site.Site).Len,"起飞推重比不足");
            mass=s.Mass;int j=0;
            double left=s.Stages[0].Fuel;
            foreach(var pair in new[]{new[]{0.0,Lift},new[]{TurnStart,TurnEnd},new[]{Raise,Arrival}}){
                double dt=(pair[1]-pair[0])/512;
                if(dt<=0)continue;
                for(int i=0;i<512;i++){
                    var p=At(pair[0]+dt*(i+.5));
                    Need(p.R.Len>=Site.Radius,"参考轨迹穿越地表");
                    double accel=(p.A-Site.Gravity(p.R)).Len;
                    double dv=accel*dt;Required+=dv;
                    if(pair[0]==TurnStart)TurnCost+=dv;
                    while(dv>1e-10){
                        Need(j<s.Stages.Length,"主推进剂预算不足");
                        var stage=s.Stages[j];
                        Need(accel*mass<.96*stage.Force,"有限推力无法跟踪参考弧");
                        double ve=9.80665*stage.Isp;
                        double use=mass*(1-Math.Exp(-dv/ve));
                        if(use<left){left-=use;mass-=use;break;}
                        dv-=ve*Math.Log(mass/(mass-left));mass-=left+stage.Dry;
                        if(++j<s.Stages.Length)left=s.Stages[j].Fuel;
                    }
                }
            }
            Need(Required*1.06+20<Budget,"主推进剂预算不足，含修正余量");
        }
    }
}
