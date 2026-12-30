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
    static DockSample Near(V3 r){
        var s=Init();s.R=r;s.Centers=r;s.Hulls=9;s.ExitRange=23;
        s.V=s.Drift=new V3(.03,-.02,0);
        return s;
    }
    static void Reject(DockSample s,string reason){
        var pilot=new DockGuidance();
        Check(pilot.Update(s).Len==0&&pilot.Step==DockStep.Abort&&pilot.Reason.Contains(reason),"reject "+reason+" "+pilot.Reason);
    }
    static void Rejoin(V3 r,double spin){
        var s=Near(r);
        s.Spin=new V3(0,0,spin);
        s.Forward=new V3(.3,.96,0).Unit;
        V3 applied=new V3(),omega=new V3();
        var g=new DockGuidance();
        bool outside=false,line=false,hold=false;
        double min=r.Len;
        for(int i=0;i<12000;i++){
            double dt=s.Dt;
            s.Centers=s.R;s.Drift=s.V;s.Rate=(omega-s.Spin).Len;
            s.Gravity=new V3(.00012,-.00008,0);
            V3 cmd=g.Update(s);
            if(i==0)Check(g.Step==DockStep.Separate&&cmd.Dot(r)>0,"must separate first");
            if(g.Step==DockStep.Abort)throw new Exception("near "+g.Reason);
            if(g.Step==DockStep.Separate){
                Check(!outside&&!g.Commit&&s.R.Len>s.Hulls+.6,"unsafe exit");
                min=Math.Min(min,s.R.Len);
            }else if(g.Step==DockStep.Outer){
                if(!outside)Check(s.R.Len>s.Radius+2&&s.V.Len<.04,"settle before turn");
                outside=true;
                Check(s.R.Len>=s.Radius,"outer envelope");
            }else if(g.Step==DockStep.Line)line=true;
            else if(g.Step==DockStep.Hold){
                Check(outside&&line&&g.Window.Open,"8 m not verified");
                hold=true;g.Commit=true;
            }
            if(g.Step==DockStep.Contact&&g.Axial<.055){
                Check(hold&&g.Side<.05&&g.Angle<.025&&s.V.Len<.15,"unsafe contact");
                Console.WriteLine("PASS near axial={0:F2} initial={1:F3} minExit={2:F3} time={3:F1} side={4:F5} speed={5:F4}",
                    r.X,r.Len,min,i*dt,g.Side,s.V.Len);
                return;
            }
            var axis=s.Forward.Cross(s.Normal*(-1));
            V3 turn=g.Step==DockStep.Separate?new V3():s.Spin+axis.Unit*Math.Min(.32,g.Angle*1.4);
            omega+=(turn-omega)*(.9*dt);
            s.Forward=Rotate(s.Forward,omega,dt);s.Normal=Rotate(s.Normal,s.Spin,dt);
            applied+=(cmd-applied)*(dt/.12);
            var accel=applied+s.Gravity;
            s.R+=s.V*dt+accel*(.5*dt*dt);s.V+=accel*dt;
        }
        throw new Exception("near timeout");
    }
    static void Starts(){
        var r=new V3(8,12,0);
        Rejoin(r,0);Rejoin(new V3(-14.4,0,0),.001);Rejoin(new V3(0,14.4,0),-.002);
        var s=Near(r);var g=new DockGuidance();g.Update(s);
        g.BackAway();Check(g.Step==DockStep.Separate,"no axial shortcut");
        s.ExitBlocked=true;Check(g.Update(s).Len==0&&g.Step==DockStep.Abort,"new obstacle");
        s=Near(r);s.Blocked=true;Reject(s,"遮挡");
        s=Near(r);s.ExitBlocked=true;Reject(s,"外退方向");
        s=Near(r);s.Hulls=14;Reject(s,"船体净距");
        s=Near(r);s.V=s.Drift=r.Unit*(-.8);Reject(s,"匹配速度");
        s=Near(r);s.Accel=.02;s.V=s.Drift=r.Unit*(-.4);Reject(s,"制动");
        // An offset, rotating port can appear stationary while the centres still drift.
        s=Near(r);s.V=new V3();s.Drift=r.Unit*(-.4);s.Accel=.02;Reject(s,"制动");
        s=Near(r);s.Centers=new V3(17,12,0);s.Drift=new V3();s.V=new V3(0,.08,0);
        g=new DockGuidance();var command=g.Update(s);
        Check(g.Step==DockStep.Separate&&command.Dot(s.Centers)>0&&
            command.Cross(s.Centers.Unit).Len<1e-9,"retreat must use centre line");
        s.R=new V3(19,12,0);s.Centers=s.Centers.Unit*s.ExitRange;
        s.V=new V3();s.Drift=new V3(.05,0,0);
        for(int i=0;i<25;i++)g.Update(s);
        Check(g.Step==DockStep.Separate,"port speed cannot authorise turn");
        s.Drift=new V3();
        for(int i=0;i<19;i++)g.Update(s);
        Check(g.Step==DockStep.Separate,"premature reorientation");
        for(int i=0;i<2;i++)g.Update(s);
        Check(g.Step==DockStep.Outer,"stable centre handoff");
        Console.WriteLine("PASS offset ports: centre braking, radial exit and stable handoff");
        s=Near(r);s.Accel=.014;Reject(s,"平移能力");
        s=Near(r);s.Spin=new V3(.013,0,0);Reject(s,"消除两船旋转");
        s=Near(r);s.Centers=r*(-1);Reject(s,"外退方向冲突");
        s=Near(r);g=new DockGuidance();
        for(int j=0;j<320;j++)g.Update(s);
        Check(g.Step==DockStep.Abort&&g.Reason.Contains("进展"),"stalled");
        s=Near(new V3(14,.1,0));g=new DockGuidance();g.Update(s);
        Check(g.Step==DockStep.Line,"inside corridor");
        s=Near(new V3(6,.1,0));g=new DockGuidance();g.Update(s);
        Check(g.Step==DockStep.Retreat,"inside short");
        s=Near(new V3(-30,0,0));g=new DockGuidance();g.Update(s);
        Check(g.Step==DockStep.Outer,"outside rear");
        g.Update(Near(r));Check(g.Step==DockStep.Abort,"unexpected breach");
        Console.WriteLine("PASS corridor, early retreat, outer, breach, no progress, speed, brakes, spin, weak RCS, blocked path and hull");
    }
    static void Main()
    {
        System.Threading.Thread.CurrentThread.CurrentCulture=CultureInfo.InvariantCulture;
        Console.OutputEncoding=System.Text.Encoding.UTF8;
        Starts();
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
