using System;
using System.Globalization;
using QingLan.Transfers;
class DockChecks
{
    static void Check(bool ok,string text){if(!ok)throw new Exception(text);}
    static V3 Rotate(V3 v,V3 w,double dt)
    {
        if(w.Len==0)return v;
        V3 u=w.Unit;double angle=w.Len*dt;
        return v*Math.Cos(angle)+u.Cross(v)*Math.Sin(angle)+u*(u.Dot(v)*(1-Math.Cos(angle)));
    }
    static V3 Unit(Random r)
    {
        return new V3(r.NextDouble()-.5,r.NextDouble()-.5,r.NextDouble()-.5).Unit;
    }
    static DockSample Init()
    {
        return new DockSample{R=new V3(200,0,0),V=new V3(),Normal=new V3(1,0,0),Forward=new V3(-1,0,0),
            Spin=new V3(),Gravity=new V3(),Accel=.2,Radius=18,Rate=0,Dt=.05,CaptureSpeed=.3,Blocked=false};
    }
    static void Main()
    {
        System.Threading.Thread.CurrentThread.CurrentCulture=CultureInfo.InvariantCulture;
        Console.OutputEncoding=System.Text.Encoding.UTF8;
        foreach(double key in new[]{-.23,-.07,-.004,.01,.04,.07,.23,.8}){
            var jets=new RcsPulse();
            double delivered=0;
            for(int i=0;i<500;i++){
                double outX=jets.Step(new V3(key,0,0),.02).X;
                Check(outX==0||Math.Abs(outX)>=.16,"RCS dead zone");
                delivered+=outX*.02;
            }
            Check(Math.Abs(delivered-key*10)<.00161&&jets.Step(new V3(),.02).Len==0,"RCS pulse integral");
        }
        var m=new RcsAllocator();
        Check(m.Capability()==0,"invalid jet set");
        V3 mask=new V3(1,1,1);
        var offset=new RcsAllocator();
        var balanced=new RcsAllocator();
        foreach(var d in new[]{new V3(1,0,0),new V3(0,1,0),new V3(0,0,1)}){
            foreach(double sign in new[]{1.0,-1.0}){
                var arm=new V3(0,3,0);
                offset.Add(d*sign,mask,.4,arm,5);
                balanced.Add(d*sign,mask,.2,arm,5);
                balanced.Add(d*sign,mask,.2,arm*(-1),5);
            }
        }
        var requestX=new V3(1,0,0);
        Check(Math.Abs(offset.Moment(requestX).Len-6)<1e-9&&balanced.Moment(requestX).Len<1e-9,"moment arms");
        Check(offset.Capability(2)<balanced.Capability(2)&&offset.Capability(.1)<.015,"weak control");
        Check(offset.Moment(offset.Balanced(requestX,2)).Len<=1.000001,"wheel reserve");
        var gate=Init();gate.R=requestX*8;
        Check(DockWindow.Compute(gate,15).Open,"stable window");
        gate.Spin=new V3(0,0,.01);gate.V=new V3(0,.08,0);gate.Accel=.015;
        Check(!DockWindow.Compute(gate,100).Open,"spinning station");
        gate=Init();gate.V=requestX*(-3);
        var fast=DockWindow.Compute(gate,10);
        gate.Accel=.05;var weak=DockWindow.Compute(gate,10);
        Check(fast.BrakeDistance<weak.BrakeDistance&&fast.Delay>weak.Delay,"braking deadline");
        Console.WriteLine("PASS centre shift, wheel torque, spin and braking deadline");
        m.Add(new V3(1,0,0),mask,.2);
        Check(m.Capability()==0,"missing reverse thrust");
        var mix=new RcsAllocator();
        foreach(double k in new[]{1.0,-1.0}){
            mix.Add(new V3(.96,.28,0)*k,mask,k>0?.32:.27);
            mix.Add(new V3(-.28,.96,0)*k,mask,k>0?.36:.41);
            mix.Add(new V3(0,.05,.999)*k,mask,k>0?.31:.36);
        }
        double usable=mix.Capability(),worst=0;
        Check(usable>.08,"rotation or sign error");
        var rc=new Random(67);
        for(int j=0;j<3000;j++){
            V3 request=Unit(rc)*usable*rc.NextDouble();
            V3 input=RcsAllocator.Inputs(mix.Mix(request));
            V3 response=mix.Response(new V3(-input.X,-input.Z,-input.Y));
            worst=Math.Max(worst,(request-response).Len);
        }
        Console.WriteLine("3000 skew-RCS mixes, usable {0:F4} max acceleration residual {1:F7}",usable,worst);
        Check(worst<.001,"RCS mix");
        var s=Init();
        s.Blocked=true;var pilot=new DockGuidance();pilot.Update(s);Check(pilot.Step==DockStep.Abort,"obstacle");
        s=Init();s.R=new V3(-10,0,0);pilot=new DockGuidance();pilot.Update(s);Check(pilot.Step==DockStep.Abort,"inside");
        s=Init();s.Spin=new V3(0,.1,0);pilot=new DockGuidance();pilot.Update(s);Check(pilot.Step==DockStep.Abort,"rotation");
        s=Init();s.R=new V3(2,.4,0);pilot=new DockGuidance{Step=DockStep.Final,Commit=true};
        var retreat=pilot.Update(s);Check(!pilot.Commit&&pilot.Step==DockStep.Retreat&&retreat.X>0,"retreat");
        s=Init();s.R=new V3(8,0,0);pilot=new DockGuidance();
        for(int j=0;j<300;j++)pilot.Update(s);
        Check(pilot.Step==DockStep.Hold,"must hold");
        pilot.Commit=true;for(int j=0;j<40;j++)pilot.Update(s);
        Check(pilot.Step==DockStep.Final,"commit");
        Console.WriteLine("PASS obstruction, envelope, rotation, retreat, hold, commit");
        var rng=new Random(193);
        int count=0,failed=0,near=0,back=0;
        double gap=0,speed=0,angle=0,longest=0,maxDv=0;
        for(int i=0;i<200;i++){
            pilot=new DockGuidance();s=Init();
            s.Radius=10+40*rng.NextDouble();
            double dist=100+1100*rng.NextDouble();
            s.R=(i%10==0?new V3(-1,0,0):Unit(rng))*dist;
            if(s.R.X<0)back++;
            s.V=Unit(rng)*(.1+1.5*rng.NextDouble());
            s.Spin=new V3(0,0,(rng.NextDouble()-.5)*.011);
            s.Accel=i>=170?usable:.06+.4*rng.NextDouble();s.Forward=Unit(rng);
            V3 torque=new V3(),applied=new V3();
            double dv=0;
            bool ok=false,crossed=false;
            for(double t=0;t<1450;t+=s.Dt){
                s.Dt=.02+.035*rng.NextDouble();
                double dt=s.Dt;
                V3 radial=new V3(Math.Cos(.0032*t),Math.Sin(.0032*t),0);
                s.Gravity=(radial*(3*radial.Dot(s.R))-s.R)*.00001024;
                s.Rate=(torque-s.Spin).Len;
                V3 cmd=pilot.Update(s);
                if(pilot.Step==DockStep.Abort)break;
                if(pilot.Step==DockStep.Hold){pilot.Commit=true;crossed=true;}
                if(s.R.Len<s.Radius&&pilot.Step==DockStep.Outer)near++;
                if(pilot.Step==DockStep.Contact&&pilot.Axial<.055){
                    gap=Math.Max(gap,pilot.Side);speed=Math.Max(speed,s.V.Len);angle=Math.Max(angle,pilot.Angle);
                    longest=Math.Max(longest,t);maxDv=Math.Max(maxDv,dv);
                    ok=pilot.Side<.05&&s.V.Len<.15&&pilot.Angle<.025&&crossed;break;
                }
                V3 axis=s.Forward.Cross(s.Normal*(-1));
                double phi=Math.Atan2(axis.Len,-s.Forward.Dot(s.Normal));
                V3 desired=axis.Len<1e-9?s.Spin:s.Spin+axis.Unit*Math.Min(.32,phi*1.4);
                torque+=(desired-torque)*(.9*dt);
                s.Forward=Rotate(s.Forward,torque,dt);s.Normal=Rotate(s.Normal,s.Spin,dt);
                if(i>=170){
                    double spin=Math.Sin(t*.4);
                    V3 rotation=new V3(.3,.2,.1).Unit;
                    V3 local=Rotate(cmd,rotation,spin);
                    cmd=Rotate(mix.Response(mix.Mix(local)),rotation,-spin);
                }
                applied+=(cmd*(.85+.3*rng.NextDouble())-applied)*(dt/.12);
                V3 accel=applied+s.Gravity+Unit(rng)*.0005;
                s.R+=s.V*dt+accel*(.5*dt*dt);s.V+=accel*dt;dv+=applied.Len*dt;
            }
            if(ok)count++;else if(failed++<6)Console.WriteLine("fail #{0} {1} {2} range {3} side {4} speed {5}",i,pilot.Step,pilot.Reason,s.R.Len,pilot.Side,pilot.Speed);
        }
        Console.WriteLine("contacts {0}/200 rear {1} violations {2} worst lateral {3:F5} m speed {4:F5} m/s angle {5:F4} deg longest {6:F1}s max cost {7:F2} m/s",
            count,back,near,gap,speed,angle*180/Math.PI,longest,maxDv);
        Check(count==200&&near==0,"rendezvous simulation");
    }
}
