using System;
using System.IO;
using System.Collections.Generic;

namespace QingLan.Transfers
{
    internal partial class StationChecks
    {
        // No feedback from this trajectory to guidance. Inputs are the raw actuator
        // samples, initial conditions and device calibration, not propagated states.
        sealed class Reference
        {
            readonly StationSite body;
            readonly VacuumStack rocket;
            internal double time,dv,mainDv,gas,burned,discarded,turn,peakPosition,peakVelocity;
            internal V3 x,v,axis,lateral,rate;
            int index;
            double tank;
            internal double Weight {get{return rocket.Mass-burned-gas-discarded;}}
            internal Reference(StationSite b,VacuumStack s,V3 right){
                body=b;rocket=s;x=b.Site;v=new V3(-x.Y*b.Spin,x.X*b.Spin,0);
                axis=x.Unit;lateral=right;rate=new V3(0,0,b.Spin);tank=s.Stages[0].Fuel;
            }
            internal State Station(){
                double frequency=body.Station.V.Len/body.Station.R.Len;
                double c=Math.Cos(time*frequency),h=Math.Sin(time*frequency);
                return new State(body.Station.R*c+body.Station.V*(h/frequency),
                    body.Station.V*c-body.Station.R*(h*frequency));
            }
            static V3 Apply(V3 p,V3 rotation){
                double half=rotation.Len/2;
                if(half<1e-18)return p;
                V3 q=rotation.Unit*Math.Sin(half);
                return p+q.Cross(q.Cross(p)+p*Math.Cos(half))*2;
            }
            V3 Acceleration(V3 point,V3 thrust,double kg){
                double r2=point.Dot(point);
                return thrust/kg-point*(body.Mu/(r2*Math.Sqrt(r2)));
            }
            // Kutta 3/8 rule, two half-steps on the long ballistic samples.
            void Integrate38(double h,V3 thrust,double m,double dm){
                V3 k1=Acceleration(x,thrust,m),u2=v+k1*(h/3);
                V3 k2=Acceleration(x+v*(h/3),thrust,m-dm/3);
                V3 u3=v+(k2-k1/3)*h,k3=Acceleration(x+(u2-v/3)*h,thrust,m-2*dm/3);
                V3 u4=v+(k1-k2+k3)*h,k4=Acceleration(x+(v-u2+u3)*h,thrust,m-dm);
                x+=(v+(u2+u3)*3+u4)*(h/8);
                v+=(k1+(k2+k3)*3+k4)*(h/8);
            }
            internal void Replay(StationCommand c,double h,int variant,StationRoute route){
                if(c.Separate){
                    Require(tank<1e-7,"reference separation with remaining fuel");
                    discarded+=rocket.Stages[index].Dry;tank=rocket.Stages[++index].Fuel;
                }
                var engine=rocket.Stages[index];
                double m=Weight,ve=engine.Isp*9.80665;
                double prop=Math.Min(tank,h*c.Throttle*engine.Force*(1+variant*.003)/ve);
                var rcs=c.Jets*(rocket.Jet*(1+.02*variant));
                double monoUse=h*(Math.Abs(rcs.X)+Math.Abs(rcs.Y)+Math.Abs(rcs.Z))/(240*9.80665);
                double dm=prop+monoUse;
                V3 dw=c.Torque*(h/rocket.Inertia),rot=(rate+dw*.5)*h;
                V3 force=axis*(prop*ve/h+rcs.X)+lateral*rcs.Y+axis.Cross(lateral)*rcs.Z;
                force=Apply(force,rot*.5);
                axis=Apply(axis,rot).Unit;lateral=Apply(lateral,rot).Unit;rate+=dw;
                if(h>.11){
                    Integrate38(h/2,force,m,dm/2);Integrate38(h/2,force,m-dm/2,dm/2);
                }else Integrate38(h,force,m,dm);
                if(dm>0){
                    double scale=Math.Log(m/(m-dm))/dm;
                    double part=(prop*ve+rcs.Len*h)*scale;
                    dv+=part;mainDv+=prop*ve*scale;
                    if(time>=route.TurnStart&&time<route.TurnEnd)turn+=part;
                }
                time+=h;burned+=prop;gas+=monoUse;tank-=prop;
            }
            internal void Compare(State measured){
                peakPosition=Math.Max(peakPosition,(measured.R-x).Len);
                peakVelocity=Math.Max(peakVelocity,(measured.V-v).Len);
                Require(x.Len>=body.Radius-.001,"reference ground crossing");
            }
        }

        static readonly List<string> timeline=new List<string>{
            "vehicle,scenario,variant,event,seconds,altitude_m,range_m,relative_m_s,mass_t,mono_t,spent_m_s,stage"};
        Reference verify;
        bool held,final;
        void Record(string key,string name){
            var st=verify.Station();
            timeline.Add(string.Format("{0},{1},{2:F3},{3:F4},{4:F4},{5:F5},{6:F6},{7:F6},{8:F5},{9}",
                key,name,verify.time,verify.x.Len-site.Radius,(verify.x-st.R).Len,
                (verify.v-st.V).Len,verify.Weight,config.Mono-verify.gas,verify.dv,stage+1));
        }
        string AuditContact(){
            State station=verify.Station();
            var normal=station.R.Cross(station.V).Unit;
            var arm=verify.axis*config.Port+verify.lateral*config.Offset;
            V3 r=verify.x+arm-station.R-site.Port;
            V3 v=verify.v+verify.rate.Cross(arm)-station.V;
            double energy=500*Math.Pow(v.Dot(normal),2)/(1/verify.Weight+1/site.Mass+
                Math.Pow(arm.Cross(normal).Len,2)/config.Inertia+Math.Pow(site.Port.Cross(normal).Len,2)/site.Inertia);
            double semimajor=1/(2/verify.x.Len-verify.v.Dot(verify.v)/site.Mu);
            double aError=Math.Abs(semimajor-site.Station.R.Len);
            Require(held&&final&&r.Dot(normal)>=0&&r.Dot(normal)<=.015&&r.Cross(normal).Len<=.025&&
                v.Len<=.09&&v.Dot(normal)<0&&verify.axis.Dot(normal)<-Math.Cos(.02)&&
                verify.rate.Len<.01&&energy<=30,"reference soft contact");
            Require(Math.Abs(verify.time-t)<1e-7&&verify.peakPosition<.004&&verify.peakVelocity<.0001&&
                (target.R-station.R).Len<.001&&(target.V-station.V).Len<.00001&&aError<50,"reference orbit");
            Require(Math.Abs(verify.dv-spent)<.002&&Math.Abs(verify.Weight-mass)<1e-7&&
                Math.Abs(config.Mono-verify.gas-mono)<1e-7&&verify.mainDv<=plan.Budget,"reference budget");
            Require(cmd.Throttle==0&&cmd.Jets.Len==0&&cmd.Torque.Len==0&&!cmd.Separate,"release");
            return string.Format(",{0:F6},{1:F6},{2:F6},{3:F6},{4:F6},{5:F6},{6:F6},{7:E6},{8:E6},{9:F6},{10:F6},{11:F7}",
                verify.mainDv,verify.turn,verify.burned,verify.gas,energy,aError,verify.peakPosition,
                verify.peakVelocity,Math.Abs(verify.dv-spent),r.Cross(normal).Len,v.Len,
                (target.R-station.R).Len);
        }
    }
}
