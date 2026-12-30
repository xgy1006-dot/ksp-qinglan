using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using QingLan.Transfers;

// Real step, director, conics, finite-burn integration and stock drag model.
// Only KSP hardware, thermal sensors and attitude tracking are supplied by the fixture.
class BrakeChecks {
    const double Radius=6000000,Mu=282528004209995.25,Epoch=327478161.29971379,Initial=31.0452213287354,Ve=3432.3275;
    static double[][] air;
    static double theta;
    static void Check(bool test,string why){if(!test)throw new Exception(why);}
    static V3 Rotate(V3 x){return new V3(x.X*Math.Cos(theta)-x.Y*Math.Sin(theta),x.Y*Math.Cos(theta)+x.X*Math.Sin(theta),x.Z);}
    static State Incoming(){
        // Recovered from jool.sfs, UT 327478161.29971379. Align LAN with moons.csv.
        return new State(Rotate(new V3(-2301901734.114575,-851488617.4315268,-89687091.29846328)),
            Rotate(new V3(2008.478938245169,716.5526072891317,77.41318371946201)));
    }
    static void Moons(CelestialBody b){
        var moons=new List<CelestialBody>();
        foreach(string line in File.ReadLines("Records/Capture/moons.csv").Skip(1)){
            var f=line.Split(',');
            var d=f.Skip(1).Select(double.Parse).ToArray();
            var s=new State(new V3(d[4],d[5],d[6]),new V3(d[7],d[8],d[9]));
            if(f[0]=="Laythe")theta=Math.Atan2(s.R.Y,s.R.X)-179.908753682*Math.PI/180;
            moons.Add(new CelestialBody{bodyName=f[0],sphereOfInfluence=d[3],orbit=new Orbit(s,b,d[0])});
        }
        FlightGlobals.Bodies=moons.ToArray();
    }
    static void Clearance(){
        var x=new CoastArc(Incoming(),Mu).At(75);
        var model=new EntryMath(Radius,Mu,200000,2455985185,new V3(),new double[3],1,x);
        var arc=new CoastArc(new State(x.R,x.V+model.Aim(250000)),Mu);
        foreach(var m in FlightGlobals.Bodies){
            double gap=double.MaxValue;
            double start=-arc.AtRadius(Radius+m.orbit.ApA+m.sphereOfInfluence+100000)-arc.Time;
            double end=-arc.AtRadius(Radius+m.orbit.PeA-m.sphereOfInfluence-100000)-arc.Time;
            for(double s=start;s<=end+1;s+=1)
                gap=Math.Min(gap,(arc.At(s).R-Search.At(m.orbit,Epoch+75+s).R).Len-m.sphereOfInfluence);
            Console.WriteLine("moon {0} min shell clearance to SOI {1:F1} km",m.bodyName,gap/1000);
            Check(gap>120000,"moon "+m.bodyName);
        }
    }
    static void Run(CelestialBody b,string fault,string expected,double scale=1){
        bool bound=fault=="bound";
        var start=Incoming();
        if(bound)start=new State(new V3(6250000,0,0),new V3(0,EntryMath.Tangent(Mu,6250000,8500000),0));
        var v=new Vessel{mainBody=b,mass=bound?Initial*Math.Exp(-2520.88/Ve):Initial,orbit=new Orbit(start,b,Epoch),
            parts=Enumerable.Range(0,16).Select(j=>new Part()).ToArray(),altitude=start.R.Len-Radius};
        Planetarium.t=Epoch;TimeWarp.CurrentRateIndex=BurnControl.count=BurnControl.point=0;
        J5Vehicle.deployed=false;Search.conflict=false;
        string loss=null,gap=null;
        bool starved=fault=="fuel";
        var trial=new BrakeTrial{Health=()=>loss,Recorder=()=>gap,
            Engine=()=>new Power{Mass=v.mass,Thrust=250,Isp=350},Budget=()=>starved?0:Ve*Math.Log(v.mass/10.71),
            Temperature=(h,bias)=>{var a=air[(int)Math.Round(h/100)];return a[2]+a[3]*bias;}};
        var host=ReplayHost.Trial(v,trial);
        var input=new FlightCtrlState();
        string last="";
        var heights=new List<double>();var pressures=new List<double>();
        double at=0,exit=0;int passes=0;
        EntryPass active=null;
        bool injected=false,trace=fault=="normal";
        var initial=new CoastArc(Incoming(),Mu).At(75);
        var spin=new V3(0,0,b.spin);
        var law=J5Drag.Profile(J5Vehicle.temp,200000);
        var rho=air.Select((a,i)=>a[1]*1000/(J5Drag.Gas*J5Vehicle.temp[i])).ToArray();
        int calls=0;
        for(int k=0;k<150000&&host.View.Active;k++){
            double t=Planetarium.t;
            v.packed=TimeWarp.CurrentRateIndex>0;
            var s=Search.At(v.orbit,t);
            v.altitude=s.R.Len-Radius;v.verticalSpeed=s.R.Dot(s.V)/s.R.Len;
            var mode=host.View.Phase;
            if(trace&&mode!=last)Console.WriteLine("UT {0:F3} {1} Pe={2:F3} Ap={3:F3} m={4:F6} dv={5:F4}",t,mode,v.orbit.PeA,v.orbit.ApA,v.mass,Ve*Math.Log(Initial/v.mass));
            last=mode;
            if(fault=="stop-"+mode){
                host.Stop(input);host.Stop(input);break;
            }
            if(mode=="Bound"){
                if(fault=="power")loss="供电不足";
                if(fault=="trajectory")Search.conflict=true;
                if(fault=="fuel2")starved=true;
                if(fault=="target")host.Lease.LostTarget=true;
                if(fault=="control")v.IsControllable=false;
                if(fault=="shield"&&!v.packed)J5Vehicle.deployed=false;
                if(fault=="gap")gap="采样断档";
                if(fault=="hotBefore")v.parts[3].temperature=301;
            }
            if(mode=="Coast"&&fault=="miss")v.orbit.PeA+=25;
            if(active==null&&v.altitude<=200000){
                Check(!v.packed&&++passes==1&&mode=="Coast","unplanned entry "+mode);
                var model=new EntryMath(Radius,Mu,200000,2455985185,spin,rho,v.mass*1000,initial,250000,
                    (h,speed,d)=>{
                        if(calls++%4==0){heights.Add(h);pressures.Add(.0005*d*speed*speed);}
                        return law(h,speed,d);
                    });
                var ap=v.orbit.arc.At(.5*v.orbit.arc.Period-v.orbit.arc.Time);
                active=model.FromApoapsis(ap,v.orbit.PeA,scale);
                Check(active.Outcome==EntryOutcome.Captured,"air outcome");
                at=t;exit=t+active.Duration;
                if(trace)Console.WriteLine("air scale={0} min={1:F2} q={2:F5} ap={3:F2} duration={4:F1}",scale,active.Minimum,active.Q,active.Ap,active.Duration);
            }
            if(active!=null){
                if(t>=exit){
                    var state=active.Exit;
                    if(fault=="escape")state.V*=2;
                    v.orbit=new Orbit(state,b,t);v.altitude=state.R.Len-Radius;v.verticalSpeed=1;active=null;
                }else{
                    int j=Math.Min(heights.Count-1,(int)((t-at)/.2));
                    v.altitude=Math.Min(199999.999,heights[j]);v.dynamicPressurekPa=pressures[j];
                    v.parts[1].skinTemperature=5.95;
                    if(!injected&&t>at+5){
                        if(fault=="between"){
                            v.parts[2].skinTemperature=12;
                            host.Fly(input);
                            v.parts[2].skinTemperature=1;
                        }
                        injected=true;
                        if(fault=="rtg")v.parts[2].skinTemperature=12;
                        if(fault=="core")v.parts[3].temperature=9;
                        if(fault=="edge")v.parts[4].skinTemperature=7.8;
                        if(fault=="q")v.dynamicPressurekPa=71;
                        if(fault=="angle")BurnControl.sensor=a=>a.Angle=.036;
                        if(fault=="airgap")gap="气内采样断档";
                        if(fault=="lost")loss="部件丢失";
                    }else{
                        v.parts[2].skinTemperature=v.parts[3].temperature=v.parts[4].skinTemperature=1;
                        if(fault=="angle")BurnControl.sensor=a=>a.Angle=0;
                    }
                }
            }
            try{
                host.Tick();
                if(!v.packed&&TimeWarp.CurrentRateIndex==0&&host.View.Active)host.Fly(input);
            }catch(InvalidOperationException){if(host.View.State!=RunState.Failed)throw;}
            if(active!=null)Check(input.mainThrottle==0&&TimeWarp.CurrentRateIndex==0,"powered air");
            if(exit>0&&t>=exit&&t<exit+120)Check(TimeWarp.CurrentRateIndex==0,"post observation warp");
            Planetarium.t+=TimeWarp.fetch.warpRates[TimeWarp.CurrentRateIndex]*.1;
        }
        BurnControl.sensor=null;
        Check(!host.View.Active&&host.Lease.Releases==1&&input.mainThrottle==0&&TimeWarp.CurrentRateIndex==0,"release "+fault);
        if(expected==null){
            Check(host.Done&&passes==1&&BurnControl.count==(bound?3:5)&&Math.Abs(v.orbit.ApA-250000)<1000&&Math.Abs(v.orbit.PeA-250000)<1000,"finish "+host.Status);
        }else if(expected=="stop")Check(host.View.State==RunState.Stopped,"stop "+fault+" "+host.Status);
        else Check(host.View.State==RunState.Failed&&host.Status.Contains(expected),"wrong failure "+fault+" "+host.Status);
        if(fault=="core"||fault=="rtg"||fault=="q"||fault=="angle")Check(host.View.AeroAlert,"missing alert");
        if(fault=="edge")Check(!host.View.AeroAlert&&host.View.AeroPeak>=.78,"78% latch");
        Console.WriteLine("PASS {0} x{1} passes={2} burns={3} dv={4:F3} {5}",fault,scale,passes,BurnControl.count,Ve*Math.Log(Initial/v.mass),host.Status);
    }
    static int Main(){
        System.Threading.Thread.CurrentThread.CurrentCulture=CultureInfo.InvariantCulture;
        try{
            air=File.ReadLines("Records/J5A/air.csv").Select(s=>s.Split(',').Select(double.Parse).ToArray()).ToArray();
            J5Vehicle.temp=air.Select(a=>a[2]+29.85*a[3]).ToArray();
            var b=new CelestialBody{Radius=Radius,gravParameter=Mu,atmosphereDepth=200000,sphereOfInfluence=2455985185,
                spin=2*Math.PI/36000,gas=true,rho=air.Select(a=>a[1]).ToArray()};
            Moons(b);Clearance();
            Run(b,"normal",null);
            Run(b,"bound",null);
            Run(b,"weak",null,.7);Run(b,"strong",null,1.3);
            foreach(var f in new[]{"fuel:推进剂","fuel2:推进剂","power:供电","target:目标改变","trajectory:卫星遭遇","control:失控","shield:前盾状态","gap:断档","hotBefore:冷却","miss:10 m","escape:远点异常","between:78%","rtg:78%","edge:78%","core:78%","q:动压","angle:姿态","lost:丢失","airgap:断档"}){
                var z=f.Split(':');Run(b,z[0],z[1]);
            }
            foreach(string phase in new[]{"Inflate","Aim","Approach","Capture","Bound","Lower","Coast","Entry","Raise","Close","Verify"})Run(b,"stop-"+phase,"stop");
            return 0;
        }catch(Exception e){Console.WriteLine(e);return 1;}
    }
}
