using System;
using System.Collections.Generic;

namespace QingLan.Transfers
{
    // Stock RV-105 ignores small nozzle projections. Accumulate the impulse
    // in control-seconds and emit short pulses, retaining the signed remainder.
    internal sealed class RcsPulse
    {
        double x,y,z;
        static double Axis(double command,double dt,ref double sum)
        {
            const double pulse=.16;
            if(command==0){sum=0;return 0;}
            sum+=command*dt;
            if(Math.Abs(sum)<pulse*dt*.5)return 0;
            double value=Math.Sign(sum)*Math.Min(1,Math.Max(pulse,Math.Abs(sum)/dt));
            sum-=value*dt;
            return value;
        }
        internal V3 Step(V3 keys,double dt)
        {
            if(!(dt>0&&dt<.11))throw new ArgumentException("RCS 时间步异常");
            return new V3(Axis(keys.X,dt,ref x),Axis(keys.Y,dt,ref y),Axis(keys.Z,dt,ref z));
        }
    }
    // Estimate the translation produced by KSP's shared three-axis RCS input.
    // A nozzle can push in one direction only. Its axis mask applies to the
    // control projection, not to the resulting physical force.
    internal sealed class RcsAllocator
    {
        struct Jet {internal V3 Direction,Gain,Torque;}
        readonly List<Jet> jets=new List<Jet>();
        double bound;
        internal void Add(V3 unit,V3 mask,double acceleration){
            Add(unit,mask,acceleration,new V3(),1);
        }
        internal void Add(V3 unit,V3 mask,double acceleration,V3 arm,double mass)
        {
            if(!(acceleration>0&&unit.Len>.9&&mask.Len>0))return;
            V3 d=unit.Unit,gain=new V3(d.X*mask.X,d.Y*mask.Y,d.Z*mask.Z);
            if(gain.Len<1e-5)return;
            jets.Add(new Jet{Direction=d*acceleration,Gain=gain,Torque=arm.Cross(d*(acceleration*mass))});
            bound+=gain.Len*acceleration;
        }
        internal V3 Response(V3 control)
        {
            V3 result=new V3();
            for(int i=0;i<jets.Count;i++){
                Jet jet=jets[i];
                result+=jet.Direction*Math.Max(0,Math.Min(1,jet.Gain.Dot(control)));
            }
            return result;
        }
        static double Bound(double x){return Math.Max(-1,Math.Min(1,x));}
        static V3 Limit(V3 x){return new V3(Bound(x.X),Bound(x.Y),Bound(x.Z));}
        internal V3 Mix(V3 wanted)
        {
            if(!(bound>0&&wanted.Len>1e-8))return new V3();
            V3 guess=Limit(wanted*(4/bound));
            for(int iter=0;iter<12;iter++){
                V3 error=wanted-Response(guess);
                if(error.Len<.000001+1e-4*wanted.Len)break;
                V3 gradient=new V3();
                for(int i=0;i<jets.Count;i++){
                    Jet j=jets[i];double u=j.Gain.Dot(guess),v=j.Direction.Dot(error);
                    if(u>=0&&u<=1)gradient+=j.Gain*v;
                }
                if(gradient.Len<1e-15)gradient=error*bound;
                V3 slope=new V3();
                for(int i=0;i<jets.Count;i++){
                    Jet j=jets[i];double u=j.Gain.Dot(guess),v=j.Gain.Dot(gradient);
                    if((u>0||u==0&&v>0)&&(u<1||u==1&&v<0))slope+=j.Direction*v;
                }
                double step=gradient.Dot(gradient)/Math.Max(1e-30,slope.Dot(slope));
                V3 next=guess;
                for(int j=0;j<5;j++){
                    next=Limit(guess+gradient*step);
                    if((wanted-Response(next)).Len<error.Len)break;
                    step*=.25;next=guess;
                }
                if((next-guess).Len<1e-12){
                    next=Limit(guess+error*(2/bound));
                    if((wanted-Response(next)).Len>=error.Len)break;
                }
                guess=next;
            }
            return guess;
        }
        internal V3 Moment(V3 control){
            V3 torque=new V3();
            foreach(var jet in jets)torque+=jet.Torque*Math.Max(0,Math.Min(1,jet.Gain.Dot(control)));
            return torque;
        }
        // Shared translation keys cannot throttle individual nozzles. Reserve
        // half the weakest wheel torque for alignment and modelling errors.
        internal V3 Balanced(V3 command,double torque){
            double moment=Moment(command).Len;
            if(moment<=torque*.5)return command;
            double peak=1;
            foreach(var jet in jets)peak=Math.Max(peak,jet.Gain.Dot(command));
            V3 linear=command/peak;
            return linear*Math.Min(1,torque*.5/Math.Max(1e-12,Moment(linear).Len));
        }
        internal double Capability(double torque=double.PositiveInfinity,double[] axes=null)
        {
            if(axes!=null)Array.Clear(axes,0,axes.Length);
            if(!(bound>0&&torque>0))return 0;
            double best=.6;
            for(int i=0;i<6;i++){
                double sign=i<3?1:-1;
                V3 d=new V3(i%3==0?sign:0,i%3==1?sign:0,i%3==2?sign:0);
                double capacity=Response(d).Dot(d);
                double a=Math.Min(.6,.65*capacity);
                for(;a>=.015;a*=.75){
                    if((Response(Balanced(Mix(d*a),torque))-d*a).Len<.09*a)break;
                }
                if(!(a>=.015))a=0;
                if(axes!=null)axes[i]=a;
                best=Math.Min(a,best);
            }
            return best;
        }
        internal static V3 Inputs(V3 local){return new V3(-local.X,-local.Z,-local.Y);}
    }
}
