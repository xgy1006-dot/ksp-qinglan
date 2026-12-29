using System;

namespace QingLan.Transfers
{
    internal enum DockStep { Outer,Line,Hold,Final,Retreat,Contact,Abort }
    internal struct DockSample
    {
        // World-space SI values. R points from target node to our node.
        internal V3 R,V,Normal,Forward,Spin,Gravity;
        internal double Accel,Radius,Rate,Dt,CaptureSpeed;
        internal bool Blocked;
    }
    internal struct DockWindow
    {
        internal double BrakeDistance,BrakeTime,Delay,Reserve;
        internal bool Open;
        internal static DockWindow Compute(DockSample s,double portArm){
            double v=Math.Max(0,-s.V.Dot(s.Normal));
            double axial=s.R.Dot(s.Normal);
            double w=s.Spin.Len;
            double speed=Math.Min(.32,.65*s.CaptureSpeed);
            double net=.65*s.Accel-s.Gravity.Len-w*w*(portArm+8)-2*w*speed;
            double brake=Math.Max(.000001,net);
            double dist=v*.5+v*v/(2*brake);
            double gap=Math.Max(0,axial-8);
            double free=gap-dist;
            double turn=s.Rate*1.5;
            return new DockWindow{
                BrakeDistance=dist,BrakeTime=v/brake+.5,Reserve=net,
                Delay=net<=0?0:v<.001?double.PositiveInfinity:Math.Max(0,free/v),
                Open=net>0&&turn<.03&&speed*speed/(2*brake)+.5*speed<7.8&&
                    (s.V-s.Spin.Cross(s.Normal)*8).Len<.04&&Math.Abs(axial-8)<.08&&
                    (s.R-s.Normal*axial).Len<.05&&s.Forward.Dot(s.Normal)<-Math.Cos(.02)&&!s.Blocked
            };
        }
    }
    internal sealed class DockGuidance
    {
        internal DockStep Step;
        internal int Retries;
        internal double Axial,Side,Angle,Speed;
        internal string Reason="";
        internal bool Commit;
        internal DockWindow Window;
        internal double PortArm {get;set;}
        DockStep prior;
        double stable,stalled,previous=double.PositiveInfinity;
        V3 bend;
        static V3 Cap(V3 x,double max){return x.Len>max?x.Unit*max:x;}
        static double Limit(double value,double maximum){return Math.Max(-maximum,Math.Min(maximum,value));}
        V3 Fail(string why){Reason=why;Step=DockStep.Abort;return new V3();}
        internal void BackAway(){
            if(Step!=DockStep.Retreat)Retries++;
            Commit=false;stable=0;Step=DockStep.Retreat;
        }
        internal V3 Update(DockSample s)
        {
            if(Step==DockStep.Abort)return new V3();
            double a=s.Accel;
            Window=DockWindow.Compute(s,PortArm);
            if(!(s.Dt>0&&s.Dt<.11&&a>=.015&&s.Radius>0&&s.Radius<350&&s.Normal.Len>.9&&s.Forward.Len>.9&&
                s.Spin.Len<.02&&s.R.Len<2100&&s.V.Len<20&&s.Rate>=0&&s.Rate<1.5&&s.CaptureSpeed>.03&&
                TransferMath.Valid(s.Gravity.Len)))return Fail("相对状态、转速或平移能力超限");
            V3 n=s.Normal.Unit,r=s.R;
            double distance=r.Len;
            Axial=r.Dot(n);
            V3 lateral=r-n*Axial;
            Side=lateral.Len;
            Angle=Math.Acos(Limit(-s.Forward.Unit.Dot(n),1));
            Speed=s.V.Len;
            double gate=Math.Max(24,s.Radius*1.35+8),hold=8;
            // Hold velocities include target rotation. At long range avoid
            // multiplying port spin by the full separation.
            V3 w=s.Spin;
            V3 normalDot=w.Cross(n);
            double closing=-s.V.Dot(n)-r.Dot(normalDot);
            bool inside=distance<s.Radius;
            bool corridor=Axial>0&&Side<Math.Max(.18,.075*Axial);
            if(s.Blocked)return Fail("目标轴线被遮挡");
            if(Step==DockStep.Outer&&inside){
                if(!corridor)return Fail("已在保护范围内且未对准走廊");
                if(Axial<hold-1)BackAway();else Step=DockStep.Line;
            }
            if(Step==DockStep.Final||Step==DockStep.Contact){
                if(Axial<-.05)return Fail("已越过目标接口");
                if(Side>Math.Max(.085,.04*Axial)||Angle>.085||s.Rate>.07||
                    closing>Math.Sqrt(.9*a*Math.Max(.02,Axial))+.17)BackAway();
            }
            if(Retries>2)return Fail("多次退出对接走廊");
            V3 desired=new V3(),feed=new V3();
            double metric=0;
            if(Step==DockStep.Outer){
                if(!(distance>0))return Fail("接口位置无效");
                V3 aim=n*gate;
                double cosine=r.Unit.Dot(n);
                if(cosine<.82){
                    // A chain of short chords keeps the line of flight outside
                    // the target envelope even for an approach from the rear.
                    V3 tangent=n-r.Unit*cosine;
                    if(tangent.Len<.001){
                        tangent=bend-r.Unit*bend.Dot(r.Unit);
                        if(tangent.Len<.001)tangent=r.Unit.Cross(Math.Abs(n.Z)<.9?new V3(0,0,1):new V3(0,1,0));
                    }
                    bend=tangent.Unit;
                    aim=(r.Unit*.866025403784+bend*.5)*gate;
                }
                V3 err=aim-r;
                metric=err.Len+gate*(1-cosine);
                double allowed=Math.Min(7,Math.Sqrt(.85*a*err.Len));
                desired=Cap(err*.3,allowed);
                if(cosine>=.82){desired+=normalDot*gate;feed=w.Cross(normalDot)*gate;}
                double inward=-s.V.Dot(r.Unit);
                if(inward>0&&inward*inward>1.25*a*(distance-s.Radius))desired=r.Unit*Math.Min(.8,a*3);
                if(cosine>=.82&&err.Len<.4&&(s.V-normalDot*gate).Len<.15&&Angle<.08){
                    Step=DockStep.Line;stable=0;
                }
            }else{
                double gap=Axial-hold;
                bool final=Step==DockStep.Final||Step==DockStep.Contact;
                V3 sideSpeed=Cap(lateral*(-.43),Math.Min(.8,Math.Sqrt(.6*a*Side)));
                double axial=Limit(-gap*.25,Math.Min(1.6,Math.Sqrt(.65*a*Math.Abs(gap))));
                if(final){
                    double speed=Math.Min(.32,Math.Min(.65*s.CaptureSpeed,.052+.06*Math.Max(0,Axial)));
                    if(Side>Math.Max(.025,.012*Axial)||Angle>.03||s.Rate>.025)speed=0;
                    axial=-speed;
                    if(Axial<.22)Step=DockStep.Contact;
                }else{
                    if(Axial>hold&&(Side>Math.Max(.10,.05*Axial)||Angle>.08))axial=0;
                    if(Window.Open){
                        stable+=s.Dt;
                        if(stable>=1.5){
                            Step=Commit?DockStep.Final:DockStep.Hold;stable=0;
                        }
                    }else{
                        stable=0;
                        if(Step==DockStep.Hold)Step=DockStep.Line;
                    }
                }
                desired=normalDot*Math.Max(0,Axial)+n*axial+sideSpeed;
                feed=w.Cross(normalDot)*Axial+normalDot*(2*axial);
                metric=final?Math.Abs(Axial)+Side:Math.Abs(gap)+Side;
            }
            if(prior!=Step){prior=Step;previous=double.PositiveInfinity;stalled=0;}
            else if(metric<previous-.05||Step==DockStep.Hold){previous=metric;stalled=0;}
            else stalled+=s.Dt;
            if(stalled>60&&Step!=DockStep.Hold)return Fail("接近无进展，请检查推进器或目标运动");
            if(Step==DockStep.Contact&&stalled>8)BackAway();
            return Cap((desired-s.V)*1.25+feed-s.Gravity,a);
        }
    }
}
