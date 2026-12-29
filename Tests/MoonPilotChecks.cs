// Run the flight state machine, not a prerecorded sequence of nominal impulses.
// Conic changes occur at numerically detected SOI crossings. Attitude is ideal.
using System;
using System.Linq;
using System.IO;
using System.Globalization;
using QingLan.Transfers;
namespace UnityEngine { static class Debug { internal static void Log(string s){ if(MoonPilotChecks.Trace)Console.WriteLine(s); } } }
namespace QingLan { static class FlightPanel {
    internal static World[] MoonBodies(CelestialBody body,double now){return MoonPilotChecks.worlds;}
}}
enum ScreenMessageStyle { UPPER_CENTER }
static class ScreenMessages{
    internal static string Last;
    internal static void PostScreenMessage(string s,int seconds,ScreenMessageStyle place){Last=s;}
}
struct Vector3d {
    internal double x,y,z;
    internal Vector3d(double a,double b,double c){x=a;y=b;z=c;}
    internal Vector3d xzy {get{return new Vector3d(x,z,y);}}
    public static Vector3d operator +(Vector3d a,Vector3d b){return new Vector3d(a.x+b.x,a.y+b.y,a.z+b.z);}
}
static class J5Vehicle {
    internal static double[] temp;
    internal static bool deployed;
    internal static void Deploy(Vessel v){deployed=true;}
    internal static bool Ready(Vessel v){return deployed;}
    internal static double Temperature(CelestialBody b,double h,V3 direction){return temp[(int)Math.Round(h*2000/b.atmosphereDepth)];}
}
class Part { internal double skinTemperature=1,temperature=1,skinMaxTemp=10,maxTemp=10; }
static class Planetarium {
    internal static double t;
    internal static double GetUniversalTime(){return t;}
}
class TimeWarp {
    internal static TimeWarp fetch=new TimeWarp();
    internal static int CurrentRateIndex;
    internal float[] warpRates={1,5,10,50,100,1000,10000,100000};
    internal static void SetRate(int rate,bool instant){CurrentRateIndex=rate;}
}
class CelestialBody {
    internal string bodyName;
    internal double spin=2*Math.PI/36000;
    internal bool atmosphere=true;
    internal double[] rho;
    internal Vector3d position=new Vector3d();
    internal double GetPressure(double h){return rho[(int)Math.Round(h*(rho.Length-1)/atmosphereDepth)];}
    internal double GetTemperature(double h){return 1;}
    internal double GetDensity(double p,double t){return p;}
    internal Vector3d getRFrmVel(Vector3d x){return new Vector3d(-x.z*spin,0,x.x*spin);}

    internal double gravParameter,Radius,atmosphereDepth,sphereOfInfluence;
    internal Orbit orbit;
}
static class FlightGlobals {internal static CelestialBody[] Bodies;}
class FlightCtrlState {internal double mainThrottle;}
class Orbit {
    internal CelestialBody referenceBody;
    internal CoastArc arc;
    internal double epoch,PeA,ApA,eccentricity;
    internal double ApR {get{return ApA+referenceBody.Radius;}}
    internal double period {get{return arc.Period;}}
    internal Orbit(State s,CelestialBody b,double t){
        referenceBody=b;arc=new CoastArc(s,b.gravParameter);epoch=t;
        PeA=arc.Peri-b.Radius;ApA=-2*b.gravParameter/arc.Energy-arc.Peri-b.Radius;
        eccentricity=1+arc.Energy*arc.Peri/b.gravParameter;
    }
    internal double timeToPe {get{
        double t=epoch-arc.Time-Planetarium.t;
        if(t<0&&arc.Energy<0)t+=Math.Ceiling(-t/period)*period;
        return t;
    }}
    internal double timeToAp {get{return (timeToPe+.5*period)%period;}}
}
class Vessel {
    internal CelestialBody mainBody;
    internal Orbit orbit;
    internal double mass,altitude,verticalSpeed,dynamicPressurekPa=1;
    internal Part[] parts={new Part()};
    internal double GetTotalMass(){return mass;}
    internal Vector3d srf_velocity=new Vector3d(1,0,0);
    internal bool packed,IsControllable=true;
}
static class Search {
    internal static V3 Read(Vector3d a){return new V3(a.x,a.y,a.z);}
    internal static State At(Orbit o,double t){return o.arc.At(t-o.epoch);}
    internal static bool Covers(Orbit o,double t){return true;}
    internal static double SafeRadius(CelestialBody b){return b.Radius+Math.Max(10000,b.atmosphereDepth+1000);}
}
static class FlightLimits {internal static double InnerEdge(CelestialBody p){return 23460354;}}
class BurnControl {
    internal static void Require(bool ok,string why){if(!ok)throw new InvalidOperationException(why);}
    internal static int count;
    internal double Angle=0;
    internal void Point(FlightCtrlState input,V3 a,V3 b,double t,bool front=false){Require(front,"shield");}
    internal static double bias,spent,captureBias;
    internal Power Engine;
    internal FiniteBurn Program;
    internal bool Firing,Finished;
    Vessel ship;
    internal BurnControl(Vessel v,double t,V3 dv,bool circle,FiniteBurn fitted=null,double limit=1,double ellipse=0){
        ship=v;
        Engine=new Power{Mass=v.mass,Thrust=250,Isp=350};
        if(circle)Engine.Thrust*=PrecisionGuidance.CircularLimit(Engine,dv.Len);
        var x=Search.At(v.orbit,t);double gm=v.mainBody.gravParameter;
        var next=new Orbit(new State(x.R,x.V+dv),v.mainBody,t);
        Program=ellipse>0?EllipseBurn.Fit(t,x,gm,ellipse,Engine):
            FiniteBurn.Solve(t,dv,Engine,gm,u=>Search.At(v.orbit,u),u=>Search.At(next,u));
    }
    internal void Step(FlightCtrlState s,double t){
        if(t<Program.Start)return;
        Require(ship.altitude>ship.mainBody.atmosphereDepth&&TimeWarp.CurrentRateIndex==0,"bad ignition");
        Firing=true;
        if(t<Program.Start+Program.Duration){s.mainThrottle=1;return;}
        double dt=Program.Duration*(ship.mainBody.bodyName=="Jool"&&Program.Impulse.Len>50?1+bias:ship.mainBody.bodyName!="Jool"&&Program.Impulse.Len>100?1+captureBias:1);
        var end=FiniteBurn.Integrate(Search.At(ship.orbit,Program.Start),ship.mainBody.gravParameter,
            Engine,Program.Impulse.Unit,dt,240);
        ship.mass-=dt*Engine.Thrust/Engine.Ve;
        spent+=Engine.Ve*Math.Log(Engine.Mass/ship.mass);
        ship.orbit=new Orbit(end,ship.mainBody,Program.Start+dt);count++;Finished=true;
    }
}
class MoonPilotChecks {
    internal static World[] worlds;
    internal static bool Trace;
    static CelestialBody jool;
    static void Check(bool ok,string why){BurnControl.Require(ok,why);}
    static void Update(Vessel v){
        var s=Search.At(v.orbit,Planetarium.t);
        v.altitude=s.R.Len-v.mainBody.Radius;v.verticalSpeed=s.V.Dot(s.R.Unit);
        v.packed=TimeWarp.CurrentRateIndex!=0;
    }
    static void Advance(Vessel v,double dt){
        double t=Planetarium.t;
        if(v.mainBody==jool){
            foreach(var body in FlightGlobals.Bodies){
                if(body==jool)continue;
                double lo=t,hi=t+dt;
                if((Search.At(v.orbit,hi).R-Search.At(body.orbit,hi).R).Len>=body.sphereOfInfluence)continue;
                for(int i=0;i<38;i++){
                    double mid=(lo+hi)*.5;
                    if((Search.At(v.orbit,mid).R-Search.At(body.orbit,mid).R).Len>body.sphereOfInfluence)lo=mid;
                    else hi=mid;
                }
                var b=Search.At(body.orbit,hi);var x=Search.At(v.orbit,hi);
                v.orbit=new Orbit(new State(x.R-b.R,x.V-b.V),body,hi);v.mainBody=body;break;
            }
        }
        Planetarium.t+=dt;Update(v);
    }
    static void Atmospheric(Vessel v,double scale){
        var air=File.ReadLines("Records/J5A/air.csv").Select(z=>z.Split(',').Select(double.Parse).ToArray()).ToArray();
        J5Vehicle.temp=air.Select(a=>a[2]+30*a[3]).ToArray();
        J5Vehicle.deployed=false;
        jool.rho=air.Select((a,i)=>a[1]*1000/(J5Drag.Gas*J5Vehicle.temp[i])).ToArray();
        var pilot=ReplayHost.Air(v,6250000,new AeroConfig(true,0,1),true,true);
        Check(pilot!=null&&J5Vehicle.deployed,"shield preflight "+ScreenMessages.Last);
        
        var input=new FlightCtrlState();
        var model=new EntryMath(jool.Radius,jool.gravParameter,200000,jool.sphereOfInfluence,new V3(0,0,jool.spin),
            jool.rho,v.mass*1000,Search.At(v.orbit,Planetarium.t),250000,J5Drag.Profile(J5Vehicle.temp,200000));
        bool passed=false;
        for(int i=0;!pilot.Done&&i<100000;i++){
            Update(v);pilot.Tick();
            if(TimeWarp.CurrentRateIndex==0&&!v.packed)pilot.Fly(input);
            if(!passed&&v.altitude<=200000){
                Check(v.verticalSpeed<0&&input.mainThrottle==0&&TimeWarp.CurrentRateIndex==0,"entry");
                EntryPass p=model.Predict(v.orbit.PeA,scale);
                Check(p.Outcome==EntryOutcome.Captured,"no capture");
                Planetarium.t+=p.Duration;passed=true;
                v.orbit=new Orbit(p.Exit,jool,Planetarium.t);
            }else Planetarium.t+=TimeWarp.fetch.warpRates[TimeWarp.CurrentRateIndex]*.08;
        }
        Check(passed&&pilot.Done&&v.orbit.PeA>201000&&v.orbit.ApA>300000,"did not retain ellipse");
        Console.WriteLine("handover after drag x{0} {1:F2} x {2:F2} km",scale,v.orbit.PeA/1000,v.orbit.ApA/1000);
        Update(v);
    }
    static void Run(string name,string type,double bias,bool warp,double h=100000){
        double t;State x=MoonSearchChecks.ExitState(out t,type=="vallLive");
        double mass=type=="vallLive"?31.0355:31.04371;
        if(type=="assist"){
            var f=File.ReadLines("Records/Capture/incoming.csv").First().Split(',');
            t=double.Parse(f[3])-2000;mass=double.Parse(f[1]);
            var a=f.Skip(4).Select(double.Parse).ToArray();
            x=new CoastArc(new State(new V3(a[0],a[1],a[2]),new V3(a[3],a[4],a[5])),jool.gravParameter).At(-2000);
        }
        if(type=="vacuum"){
            var route=NavRecord.Unpack(File.ReadAllText("Records/J5Live/tour.txt").Trim()).Route;
            var pe=MoonStart.FromTour(route);t=pe.UT-2500;
            x=new CoastArc(pe.At,jool.gravParameter).At(-2500);
        }
        if(type=="air"||type=="weak"){
            var p0=NavRecord.Unpack(File.ReadAllText("Records/J5Live/tour.txt").Trim()).Route.Stops.Last();
            t=p0.Entry;x=p0.In;mass=31.04522;
        }
        Planetarium.t=t;TimeWarp.CurrentRateIndex=0;BurnControl.count=0;BurnControl.bias=bias;BurnControl.captureBias=type=="trim"?.001:0;BurnControl.spent=0;
        var v=new Vessel{mainBody=jool,mass=mass,orbit=new Orbit(x,jool,t)};
        Update(v);
        if(type=="air"||type=="weak")Atmospheric(v,type=="air"?1:.9);
        double epoch=Planetarium.t;
        var p=new MoonPlan{Kind=type=="fast"?"保留远点":"椭圆调相",Start=MoonStart.Peri(x,t,0,"测试"),Arrival=epoch+3*21600};
        var order=new MoonOrder(p,name,h,epoch+48*21600,double.PositiveInfinity);
        Func<double> fuel=()=>350*9.80665*Math.Log(v.mass/10.71);
        if(type=="lowfuel"){
            try{ReplayHost.Moon(v,order,()=>0,true);}catch(InvalidOperationException){return;}
            throw new Exception("empty tank accepted");
        }
        var pilot=ReplayHost.Moon(v,order,fuel,warp);var input=new FlightCtrlState();
        if(type=="abort"){
            input.mainThrottle=1;pilot.Stop(input);pilot.Fly(input);pilot.Tick();
            Check(input.mainThrottle==0&&TimeWarp.CurrentRateIndex==0&&BurnControl.count==0,"abort");return;
        }
        if(type=="wrong"){
            v.mainBody=FlightGlobals.Bodies[0];
            try{pilot.Tick();}catch(InvalidOperationException){pilot.Stop(input);return;}
            throw new Exception("wrong SOI accepted");
        }
        try{
            for(int step=0;!pilot.Done&&step<1200000;step++){
                pilot.Tick();
                if(pilot.Status.Contains("重算")){System.Threading.Thread.Sleep(5);Advance(v,.005);continue;}
                if(TimeWarp.CurrentRateIndex==0&&!v.packed)pilot.Fly(input);
                if(!warp)Check(TimeWarp.CurrentRateIndex==0,"warp disabled");
                double dt=warp?Math.Min(60,TimeWarp.fetch.warpRates[TimeWarp.CurrentRateIndex]*.08):
                    Math.Min(10,Math.Max(.1,(pilot.Wake-Planetarium.t)*.3));
                Advance(v,dt);
            }
        }catch(Exception){Console.WriteLine("FAIL "+name+" "+type+" "+pilot.Status+" UT="+Planetarium.t+" pe="+v.orbit.PeA+" ap="+v.orbit.ApA);throw;}
        Check(pilot.Done&&v.mainBody.bodyName==name&&v.orbit.eccentricity<1&&v.mass>10.71&&
            Math.Max(Math.Abs(v.orbit.PeA-h),Math.Abs(v.orbit.ApA-h))<1000,"target orbit");
        if(type=="vallLive")Check(Math.Abs(BurnControl.spent-2003.08843)<3&&
            Math.Max(Math.Abs(v.orbit.PeA-h),Math.Abs(v.orbit.ApA-h))<10,"live exit replay");
        Console.WriteLine("{0} {1} bias {2} burns {3} dv {4:F3} peErr {5:F2} apErr {6:F2} seconds {7:F1}",name,type,bias,
            BurnControl.count,BurnControl.spent,v.orbit.PeA-h,v.orbit.ApA-h,Planetarium.t-t);
        pilot.Stop(input);
    }
    static int Main(string[] args){
        try{
            System.Threading.Thread.CurrentThread.CurrentCulture=CultureInfo.InvariantCulture;
            Trace=args.Length>0;
            worlds=File.ReadLines("Records/Capture/moons.csv").Skip(1).Select(s=>MoonSearchChecks.Body(s.Split(','))).ToArray();
            jool=new CelestialBody{bodyName="Jool",gravParameter=282528004209995.25,Radius=6000000,atmosphereDepth=200000,sphereOfInfluence=2455985185};
            FlightGlobals.Bodies=worlds.Select(w=>new CelestialBody{bodyName=w.Name,gravParameter=w.Mu,Radius=w.Radius,
                sphereOfInfluence=w.Soi,atmosphereDepth=w.Name=="Laythe"?50000:0,orbit=new Orbit(w.At(0),jool,0)}).ToArray();
            foreach(var guard in new[]{"lowfuel","abort","wrong"})Run("Vall",guard,0,true);
            Check(OrbitBounds.DeltaText(.00011)=="0.110 mm/s"&&OrbitBounds.DeltaText(.024)=="0.024 m/s","small trim display");
            Run("Vall","vallLive",0,true);
            Run("Vall","air",0,true);Run("Vall","weak",0,true);Run("Vall","exit",0,true);Run("Vall","fast",.0002,false);
            Run("Vall","trim",.0002,true,75000);Run("Vall","exit",-.0003,true,200000);
            Run("Vall","assist",.0003,true);Run("Vall","vacuum",-.0002,true);
            foreach(string name in new[]{"Laythe","Tylo","Bop","Pol"})Run(name,"exit",.0002,true);
            return 0;
        }catch(Exception ex){Console.WriteLine(ex.Message+" "+ex.StackTrace);return 1;}
    }
}
