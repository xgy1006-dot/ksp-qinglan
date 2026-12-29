using System;
using System.Globalization;
using QingLan.Transfers;
class PartnerChecks
{
    static void Check(bool ok,string why){if(!ok)throw new Exception(why);}
    static V3 X=new V3(1,0,0),Y=new V3(0,1,0),Z=new V3(0,0,1);
    static V3 Rotate(V3 v,V3 w,double dt){
        if(w.Len<1e-12)return v;
        V3 u=w.Unit;double a=dt*w.Len;
        return v*Math.Cos(a)+u.Cross(v)*Math.Sin(a)+u*(u.Dot(v)*(1-Math.Cos(a)));
    }
    static void Guards(){
        Check(DockTurn.Margin(40,30,2,.1,0)<0&&DockTurn.Margin(40,30,0,.1,0)>0,"braking margin");
        Check(DockTurn.Margin(100,20,0,.1,.06)<0,"gravity reserve");
        var c=new DockTurn();
        for(int i=0;i<400;i++)c.Update(X,X,new V3(),Z,.3,.02);
        Check(!c.Locked,"must brake");
        for(int i=0;i<99;i++)c.Update(X,X,new V3(),Z,.01,.02);
        Check(!c.Locked,"early lock");
        c.Update(X,Y,new V3(),Z,.01,.02);
        Check(c.Stable==0,"reset");
        for(int i=0;i<101;i++)c.Update(X,X,new V3(),Z,.01,.02);
        c.Update(X,Y,new V3(),Z,.01,.02);
        Check(c.Locked&&c.Error==0&&c.Heading.X==1,"heading follows chaser during approach");
        c.Update(X,Y,Z*.011,Z,.01,.02);
        Check(c.Fault!=null,"drift");
        c=new DockTurn();
        for(int i=0;i<3100;i++)c.Update(X,Y,new V3(),Z,.01,.05);
        Check(c.Fault!=null,"timeout");
        Console.WriteLine("PASS distance, braking reserve, stable timer, frozen heading, spin, timeout");
    }
    static double worstLock,worstAngle,worstGap;
    // Point mass chaser with lag, rigid receiver with a displaced port.
    // Stop at contact. No KSP magnetic joint is simulated.
    static double Run(bool coop,double degrees,double authority,double lateral,out double time){
        var turn=new DockTurn();var guide=new DockGuidance();
        V3 r=X*135,v=new V3(-.25,.04,0),n=Rotate(X,Z,degrees*Math.PI/180);
        V3 arm=n*3+Z*lateral,w=new V3(),f=X*(-1),chaseSpin=new V3(),applied=new V3();
        V3 right=Z;
        double dv=0,dt=.04;
        bool held=false;
        try{for(time=0;time<850;time+=dt){
            V3 radial=Rotate(X,Z,.001*time);
            V3 gravity=(radial*(3*radial.Dot(r))-r)*.000001;
            V3 cmd=new V3(),alpha=new V3();
            if(coop){
                V3 delta=turn.Update(n,r-arm,w,right,v.Len,dt);
                Check(turn.Fault==null,turn.Fault);
                V3 up=n.Cross(right);
                alpha=(right*DockTurn.Axis(delta.Dot(right),w.Dot(right),authority)+
                    up*DockTurn.Axis(delta.Dot(up),w.Dot(up),authority)+
                    n*DockTurn.Axis(0,w.Dot(n),authority))*(-authority);
            }
            if(coop&&!turn.Locked){
                Check(DockTurn.Margin(r.Len,27,v.Len,.18,gravity.Len)>0,"unsafe slew");
                cmd=DockTurn.Brake(v,gravity,.18);
                worstLock=Math.Max(worstLock,time+dt);
            }else{
                var s=new DockSample{R=r-arm,V=v-w.Cross(arm),Normal=n,Forward=f,Spin=w,Rate=(chaseSpin-w).Len,
                    Gravity=gravity,Accel=.18,Radius=20,Dt=dt,CaptureSpeed=.25,Blocked=false};
                guide.PortArm=arm.Len;
                cmd=guide.Update(s);
                Check(guide.Step!=DockStep.Abort,guide.Reason);
                if(guide.Step==DockStep.Hold){held=true;guide.Commit=true;}
                if(guide.Step==DockStep.Contact&&guide.Axial<.055){
                    Check(held&&guide.Side<.05&&s.V.Len<.15&&guide.Angle<.025,"contact");
                    if(coop){worstAngle=Math.Max(worstAngle,guide.Angle);worstGap=Math.Max(worstGap,guide.Side);}
                    return dv;
                }
                V3 axis=f.Cross(n*(-1));
                double phi=Math.Atan2(axis.Len,-f.Dot(n));
                if(axis.Len<1e-8&&phi>3)axis=Z;
                var desired=axis.Len<1e-9?w:w+axis.Unit*Math.Min(.32,phi*1.4);
                chaseSpin+=(desired-chaseSpin)*(.9*dt);
            }
            w+=alpha*dt;
            n=Rotate(n,w,dt).Unit;right=Rotate(right,w,dt).Unit;arm=Rotate(arm,w,dt);
            f=Rotate(f,chaseSpin,dt);
            applied+=(cmd-applied)*(dt/.12);
            r+=v*dt+(applied+gravity)*(.5*dt*dt);v+=(applied+gravity)*dt;dv+=applied.Len*dt;
        }
        throw new Exception("no contact");
        }catch(Exception e){
            Console.WriteLine("FAIL coop={0} angle={1} authority={2} arm={3} step={4} range={5} error={6} reason={7}",coop,degrees,authority,lateral,guide.Step,r.Len,turn.Error,e.Message);
            throw;
        }
    }
    static void Main(){
        System.Threading.Thread.CurrentThread.CurrentCulture=CultureInfo.InvariantCulture;
        Guards();
        int count=0;
        foreach(double angle in new[]{0,30,60,90,120,150,179.99,180}){
            foreach(double authority in new[]{.002,.015,.12,1.0}){
                foreach(double side in new[]{0.0,2.0}){
                    double t;
                    double dv=Run(true,angle,authority,side,out t);count++;
                    if(authority==.12&&side==0){
                        double singleTime;
                        double single=Run(false,angle,authority,side,out singleTime);
                        Console.WriteLine("{0,6} deg single {1:F3} m/s {2:F1}s  coop {3:F3} m/s {4:F1}s",angle,single,singleTime,dv,t);
                    }
                }
            }
        }
        Console.WriteLine("PASS {0} cooperative contacts through 8m hold; max lock time {1:F2}s lateral {2:F5}m angle {3:F4}deg",count,worstLock,worstGap,worstAngle*180/Math.PI);
    }
}
