using System;
using System.Collections.Generic;
using UnityEngine;

namespace QingLan.Transfers
{
    internal sealed class BurnControl
    {
        internal static void Require(bool ok,string why){if(!ok)throw new InvalidOperationException(why);}
        internal readonly double Limit;
        readonly List<ModuleEngines> motors=new List<ModuleEngines>();
        Vector3 wheelTorque;
        internal static Power DeparturePower(Vessel vessel){
            var a=new VesselAnalysis(vessel);
            a.RequireDrive(.965);
            var power=a.Drive.Power;
            power.Thrust*=PrecisionGuidance.Cap(Trim(vessel,a.Active,a.Wheels).magnitude*1.05);
            return power;
        }
        static Vector3 Trim(Vessel Ship,IEnumerable<ModuleEngines> motors,Vector3 wheelTorque)
        {
            Vector3 moment=Vector3.zero;
            Transform frame=Ship.ReferenceTransform;
            foreach(ModuleEngines e in motors){
                for(int j=0;j<e.thrustTransforms.Count;j++){
                    var tr=e.thrustTransforms[j];
                    float f=(float)VesselAnalysis.Rated(e)*VesselAnalysis.Share(e,j);
                    moment+=Vector3.Cross(frame.InverseTransformDirection((Vector3)((Vector3d)tr.position-Ship.CoMD)),
                        frame.InverseTransformDirection(-tr.forward))*f;
                }
            }
            return new Vector3(moment.x/wheelTorque.x,moment.y/wheelTorque.y,moment.z/wheelTorque.z);
        }
        internal readonly Vessel Ship;
        internal readonly Orbit Target;
        internal readonly FiniteBurn Program;
        internal readonly Power Engine;
        internal double Angle,Residual,Along,Start,End;
        internal bool Firing,Finished;
        internal float Command;
        readonly Vector3d basis=Planetarium.right;
        readonly V3 initialDirection;
        double lastSpeed,lastCheck,cut,lastPoint;
        readonly bool circular;
        readonly double targetAp;
        V3 previousAxis;
        internal double CrossSpeed;
        internal BurnControl(Vessel v,double ut,V3 dv,bool circularize=false,FiniteBurn fitted=null,double cap=1,double ellipse=0)
        {
            Ship=v;circular=circularize;
            var vehicle=new VesselAnalysis(v);
            vehicle.RequireDrive(.965);
            wheelTorque=vehicle.Wheels;
            motors.AddRange(vehicle.Active);
            Power model=vehicle.Drive.Power;
            Limit=Math.Min(cap,PrecisionGuidance.Cap(Trim(Ship,motors,wheelTorque).magnitude*1.05));
            if(circular)Limit=Math.Min(Limit,PrecisionGuidance.CircularLimit(model,dv.Len));
            model.Thrust*=Limit;Engine=model;
            State a=Search.At(v.orbit,ut);
            Target=new Orbit();
            targetAp=ellipse;
            if(ellipse>0){
                Require(!circularize&&fitted==null&&Limit>0,"捕获配置或可用推力异常");
                fitted=EllipseBurn.Fit(ut,a,v.mainBody.gravParameter,ellipse,Engine);
                ut=fitted.Start;a=Search.At(v.orbit,ut);
            }
            if(fitted==null)Target.UpdateFromStateVectors(Search.Write(a.R),Search.Write(a.V+dv),v.mainBody,ut);
            if(fitted!=null){
                Require(Math.Abs(fitted.Duration-model.Time(fitted.Impulse.Len))<.05,"推力已改变，请重新规划分次离轨");
                Program=fitted;
                State end=FiniteBurn.Integrate(a,v.mainBody.gravParameter,model,fitted.Impulse.Unit,fitted.Duration,96);
                Target.UpdateFromStateVectors(Search.Write(end.R),Search.Write(end.V),v.mainBody,ut+fitted.Duration);
            }else if(dv.Len<=.1&&Engine.Time(dv.Len)<=.02){
                double mu=v.mainBody.gravParameter;
                State end=new State(a.R,a.V+dv);
                Program=FiniteBurn.Solve(ut,dv,Engine,mu,
                    t=>FiniteBurn.Near(a,mu,t-ut),t=>FiniteBurn.Near(end,mu,t-ut));
            }else Program=FiniteBurn.Solve(ut,dv,Engine,v.mainBody.gravParameter,
                t=>Search.At(v.orbit,t),t=>Search.At(Target,t));
            initialDirection=Program.Impulse.Unit;
            Residual=Along=dv.Len;
        }

        Vector3 authority;
        static float Axis(double angle,double speed,double accel,bool shield=false)
        {
            if(shield&&Math.Abs(angle)<.09)
                return (float)Math.Max(-1,Math.Min(1,(10.5*speed-30.25*angle)/accel));
            double goal=Math.Sign(angle)*Math.Min(Math.Abs(angle)*2.3,Math.Min(.5,Math.Sqrt(.9*accel*Math.Abs(angle))));
            return (float)Math.Max(-1,Math.Min(1,(speed-goal)*7/accel));
        }
        internal void Point(FlightCtrlState input,V3 desired,V3 nominal,double t,bool shield=false)
        {
            Transform tr=Ship.ReferenceTransform;
            Vector3 world=Search.Write(desired.Unit).xzy;
            Vector3 axis=tr.InverseTransformDirection(Vector3.Cross(tr.up,world));
            Angle=Math.Atan2(axis.magnitude,Vector3.Dot(tr.up,world));
            if(axis.sqrMagnitude<1e-10 && Angle>3)axis=Vector3.right;
            if(axis.sqrMagnitude>1e-14)axis*=((float)Angle/axis.magnitude);
            if(authority==Vector3.zero){
                Vector3 inertia=Ship.MOI;
                Require(inertia.x>0 && inertia.y>0 && inertia.z>0,"飞船转动惯量无效");
                authority=new Vector3(wheelTorque.x/inertia.x,wheelTorque.y/inertia.y,wheelTorque.z/inertia.z);
            }
            Vector3 w=Ship.angularVelocity;
            // Feed forward motion of the inertial pointing axis in the rotating
            // game frame, but not changes from steering feedback or rails warp.
            double elapsed=t-lastPoint;
            if(elapsed>.001 && elapsed<.06){
                Vector3 drift=Vector3.Cross(Search.Write(previousAxis).xzy,Search.Write(nominal).xzy)/(float)elapsed;
                if(drift.sqrMagnitude<.0001f)w-=tr.InverseTransformDirection(drift);
            }
            previousAxis=nominal;lastPoint=t;
            input.pitch=Axis(axis.x,w.x,authority.x,shield);
            input.yaw=Axis(axis.z,w.z,authority.z,shield);
            input.roll=Axis(0,w.y,authority.y);
        }
        internal void Step(FlightCtrlState input,double t)
        {
            input.mainThrottle=Command=0;
            double dt=TimeWarp.fixedDeltaTime;
            Require(dt>0 && dt<.06 && Ship.mainBody==Target.referenceBody,"物理步长或中心天体变化");
            V3 direction=new Frame(basis).Move(initialDirection);
            State current=Search.At(Ship.orbit,t);
            V3 need=Search.At(Target,t).V-current.V;
            Residual=need.Len;Along=direction.Dot(need);
            CrossSpeed=(need-direction*Along).Len;
            Power now=Engine;now.Mass=Ship.GetTotalMass();
            double a=now.Accel;
            V3 desired=direction;
            if(Firing && cut==0 && Along<12*a){
                double seconds=now.Time(Math.Max(0,Along));
                V3 error=targetAp>0?EllipseBurn.Error(
                    FiniteBurn.Integrate(current,Ship.mainBody.gravParameter,now,direction,seconds,8),
                    Ship.mainBody.gravParameter,targetAp):PrecisionGuidance.Predict(current,now,direction,seconds,
                    Ship.mainBody.gravParameter,Search.At(Target,t+seconds),circular);
                double parallel=error.Dot(direction);
                Along=parallel+Math.Max(0,Along);
                desired=PrecisionGuidance.Aim(direction,error,Along,a);
            }
            Point(input,desired,direction,t);
            if(t+dt<=Program.Start)return;
            if(!Firing){
                if(Angle>.004 || Ship.angularVelocity.magnitude>.012){
                    Require(t<Program.Start+.35,"未及时对准，停止执行");return;
                }
                Firing=true;Start=t;lastSpeed=Along;lastCheck=t;
            }
            Require(Angle<.06,"偏离点火方向");
            if(cut>0){
                if(t-cut>.22){Finished=true;End=cut;}
                return;
            }
            if(Along<=PrecisionGuidance.StopSpeed){cut=t;return;}
            Require(t-Start<Program.Duration*1.5+3,"燃烧时间超限");
            if(t-lastCheck>.45){
                if(lastSpeed-Along<=.0005&&Along<.002&&t-Start>.45){cut=t;return;}
                Require(lastSpeed-Along>.0005,"未检测到有效推力，轴向剩余 "+Along.ToString("F6")+" m/s");
                lastSpeed=Along;lastCheck=t;
            }
            Vector3 moment=Trim(Ship,motors,wheelTorque);
            double fraction=PrecisionGuidance.Fraction(Along,a,dt);
            if(t<Program.Start)fraction=Math.Min(fraction,1-(Program.Start-t)/dt);
            Require(TransferMath.Valid(Along+Residual+moment.magnitude),"推力反馈无效");
            Command=input.mainThrottle=(float)(Math.Min(Limit,PrecisionGuidance.Cap(moment.magnitude))*fraction);
            Vector3 trim=moment*Command;
            input.pitch+=trim.x;input.yaw+=trim.z;input.roll+=trim.y;
        }
    }
}
