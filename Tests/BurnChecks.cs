using System;
using QingLan.Transfers;
class BurnChecks
{
    static void Assert(bool ok,string s){
        if(!ok)throw new Exception(s);Console.WriteLine("PASS "+s);
    }
    static void Main(){try{Test();}catch(Exception e){Console.WriteLine(e.Message);Environment.Exit(1);}}
    static void Test(){
        Power engine=new Power{Thrust=60,Mass=1.9,Isp=345};
        double dv=150,dt=engine.Time(dv);
        Assert(Math.Abs(engine.Ve*Math.Log(engine.Mass/(engine.Mass-dt*engine.Thrust/engine.Ve))-dv)<1e-9,"mass flow and delta-v");
        double total=0,moment=0;
        for(int i=0;i<20000;i++){
            double t=dt*(i+.5)/20000,a=engine.Thrust/(engine.Mass-t*engine.Thrust/engine.Ve);
            total+=a;moment+=t*a;
        }
        Assert(Math.Abs(moment/total-engine.Lead(dv))<1e-8 && engine.Lead(dv)>.5*dt,"accelerating burn centroid");
        Assert(Math.Abs(engine.Lead(.00001)/engine.Time(.00001)-.5)<1e-7,"small impulse");
        double mu=3.5316e12;
        var at=new State(new V3(685000,0,0),new V3(23,2270,120));
        var coast=new Power{Thrust=0,Mass=1,Isp=1};
        Func<State,double,State> propagate=(s,t)=>{
            State initial=t<0?new State(s.R,s.V*(-1)):s;
            State f=FiniteBurn.Integrate(initial,mu,coast,new V3(),Math.Abs(t),240);
            return t<0?new State(f.R,f.V*(-1)):f;
        };
        foreach(V3 cmd in new[]{new V3(0,61,0),new V3(-18,-29,5),new V3(.005,.01,.02)}){
            Power weak=new Power{Thrust=1.8,Mass=1.9,Isp=345};
            State dest=new State(at.R,at.V+cmd);
            FiniteBurn b=FiniteBurn.Solve(0,cmd,weak,mu,t=>propagate(at,t),t=>propagate(dest,t));
            var final=FiniteBurn.Integrate(propagate(at,b.Start),mu,weak,b.Impulse.Unit,b.Duration,800);
            State target=propagate(dest,b.Start+b.Duration);
            Console.WriteLine("end state m, m/s "+(final.R-target.R).Len+" "+(final.V-target.V).Len);
            Assert((final.V-target.V).Len<2e-5 && Math.Abs((final.R-target.R).Dot(b.Impulse.Unit))<.01 &&
                Math.Abs((final.R-target.R).Len-b.PositionMiss)<.0001 && b.PositionMiss<.25,"finite burn "+cmd.Len.ToString("F3")+" m/s");
        }
        // Same order of magnitude as the Mun correction at late save UT.
        // A 10 micrometre along-track offset divided by 0.00538 m/s would
        // ask for a timing shift longer than the entire burn.
        double epoch=272356370.5;
        var tinyDv=new V3(0,.005382883,0);
        var tinyPower=new Power{Mass=2.724263,Thrust=60,Isp=345};
        Func<double,State> initialAt=t=>propagate(at,t-epoch);
        Func<double,State> finalAt=t=>propagate(new State(at.R+new V3(0,.00001,0),at.V+tinyDv),t-epoch);
        var tinyArc=FiniteBurn.Solve(epoch,tinyDv,tinyPower,mu,initialAt,finalAt);
        Assert(tinyArc.Duration<.00025 && tinyArc.PositionMiss<.001 && tinyArc.SpeedMiss<1e-5 &&
            tinyArc.Start<epoch && tinyArc.Start+tinyArc.Duration>epoch,"Mun sub-frame correction at high UT");
        var remote=new State(new V3(2455900000,0,0),new V3(-2560,25,1));
        var approach=new V3(.00005,.0061,.0002);
        var incoming=new Power{Mass=28.81168,Thrust=250,Isp=350};
        double jt=317009853.936,jmu=282528004209995.25;
        var corrected=new State(remote.R,remote.V+approach);
        var shot=FiniteBurn.Solve(jt,approach,incoming,jmu,t=>FiniteBurn.Near(remote,jmu,t-jt),
            t=>FiniteBurn.Near(corrected,jmu,t-jt));
        Assert(shot.Duration<.001&&shot.PositionMiss<.001&&shot.SpeedMiss<1e-5&&
            shot.Start<jt&&shot.Start+shot.Duration>jt,"Jool SOI micro correction at UT 317009854");
        bool badPosition=false;
        try{FiniteBurn.Solve(epoch,tinyDv,tinyPower,mu,initialAt,
                t=>propagate(new State(at.R+new V3(0,.002,0),at.V+tinyDv),t-epoch));}
        catch(ArgumentException){badPosition=true;}
        Assert(badPosition,"reject incompatible position for micro correction");
        Assert(PrecisionGuidance.Cap(0)==1 && PrecisionGuidance.Cap(.5)==1 &&
            PrecisionGuidance.Cap(double.NaN)==0,"centered thrust, user limit and invalid input");
        Assert(Math.Abs(PrecisionGuidance.Cap(15.5*1.05)-.04178)<.0001 &&
            PrecisionGuidance.Cap(40)<PrecisionGuidance.Cap(15.5),"offset motor torque reserve");
        var fast=new Power{Thrust=60,Mass=2.9,Isp=345};
        var slow=new Power{Thrust=1.2,Mass=2.9,Isp=345};
        Assert(Math.Abs(PrecisionGuidance.CircularLimit(fast,43)*fast.Accel-2)<1e-10 &&
            PrecisionGuidance.CircularLimit(slow,43)==1,"short circularization and low thrust");
        Assert(Math.Abs(fast.Time(250)/PrecisionGuidance.CircularLimit(fast,250)-30)<1e-9 &&
            PrecisionGuidance.CircularLimit(fast,1000)==1,"bounded circularization time and long captures");
        int runs=0;
        foreach(double dtFrame in new[]{.01,.02,.04,.05})
        foreach(double accel in new[]{.1,1.3,30,100})
        foreach(double error in new[]{.9,1,1.1})
        foreach(double command in new[]{.00012,.005,.07,3.5,60.0}){
            double remaining=command;
            for(int i=0;remaining>PrecisionGuidance.StopSpeed && i<100000;i++){
                double fraction=PrecisionGuidance.Fraction(remaining,accel,dtFrame);
                if(!(fraction>0 && fraction<=1))throw new Exception("invalid throttle");
                remaining-=fraction*dtFrame*accel*error;
            }
            if(!(remaining>=0 && remaining<=PrecisionGuidance.StopSpeed))throw new Exception("overshoot or stall");
            runs++;
        }
        Assert(runs==240,"240 throttle tails, variable dt and thrust mismatch");
        V3 axis=new V3(0,1,0);
        V3 skew=PrecisionGuidance.Aim(axis,new V3(90,1,-2),.01,1);
        Assert(skew.X>0 && skew.Z<0 && skew.Cross(axis).Len<=.012 && Math.Abs(skew.Len-1)<1e-9,"bounded lateral steering");
        var aligned=new State(new V3(700000,0,0),new V3(0,TransferMath.Circular(mu,700000),0));
        V3 err=PrecisionGuidance.Predict(new State(aligned.R,aligned.V-new V3(0,.001,0)),engine,axis,0,mu,aligned,true);
        Assert(Math.Abs(err.Y-.001)<1e-8 && Math.Abs(err.X)<1e-9,"live circular velocity at cutoff");
        bool rejected=false;
        try{FiniteBurn.Solve(0,new V3(1,0,0),coast,mu,t=>at,t=>at);}
        catch(ArgumentException){rejected=true;}
        Assert(rejected,"reject no thrust");
        rejected=false;
        try{FiniteBurn.Solve(0,new V3(0,500,0),new Power{Thrust=.5,Mass=10,Isp=300},mu,t=>at,t=>at);}
        catch(ArgumentException){rejected=true;}
        Assert(rejected,"reject excessively long arc");
    }
}
