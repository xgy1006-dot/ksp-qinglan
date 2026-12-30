// Exercise the actual controller against a small clock, conic and engine adapter.
// No game assemblies. Attitude tracking is ideal. Atmospheric states replay the
// separate entry model, while the coast and burn timing are driven by Tick/Fly.
using System;
using System.Linq;
using System.IO;
using System.Globalization;
using QingLan.Transfers;
namespace UnityEngine { static class Debug{ internal static void Log(string s){} } }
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
static class J5Vehicle {
    internal static double[] temp;
    internal static bool deployed;
    internal static void Deploy(Vessel v){deployed=true;}
    internal static bool Ready(Vessel v){return deployed;}
    internal static double Temperature(CelestialBody b,double h,V3 direction){return temp[(int)Math.Round(h*2000/b.atmosphereDepth)];}
}
class CelestialBody {
    internal Vector3d position=new Vector3d();
    internal double Radius,gravParameter,atmosphereDepth,sphereOfInfluence,spin;
    internal bool atmosphere=true;
    internal string bodyName="Jool";
    internal Orbit orbit=null;
    internal double[] rho;
    internal double GetPressure(double h){return rho[(int)Math.Round(h*(rho.Length-1)/atmosphereDepth)];}
    internal double GetTemperature(double h){return 1;}
    internal bool gas=false;
    internal double GetDensity(double p,double t){return gas?p*1000/(J5Drag.Gas*t):p;}
    internal Vector3d getRFrmVel(Vector3d x){return new Vector3d(-x.z*spin,0,x.x*spin);}
}
static class FlightGlobals { internal static CelestialBody[] Bodies=new CelestialBody[0]; }
class FlightCtrlState {internal double mainThrottle;}
class Part { internal double skinTemperature=1,temperature=1,skinMaxTemp=10,maxTemp=10; }
class Orbit {
    internal CelestialBody referenceBody;
    internal CoastArc arc;
    internal double epoch,PeA,ApA,eccentricity;
    internal Orbit(State s,CelestialBody b,double t){
        referenceBody=b;arc=new CoastArc(s,b.gravParameter);epoch=t;
        PeA=arc.Peri-b.Radius;ApA=-2*b.gravParameter/arc.Energy-arc.Peri-b.Radius;
        eccentricity=1+arc.Energy*arc.Peri/b.gravParameter;
    }
    internal double timeToPe {get{
        double t=epoch-arc.Time-Planetarium.t;
        return t>=0?t:t+arc.Period;
    }}
    internal double timeToAp {get{return (timeToPe+.5*arc.Period)%arc.Period;}}
}
class Vessel {
    internal CelestialBody mainBody;
    internal Orbit orbit;
    internal double mass,altitude,verticalSpeed,dynamicPressurekPa=1;
    internal bool packed,IsControllable=true;
    internal Part[] parts={new Part()};
    internal Vector3d srf_velocity=new Vector3d(1,0,0);
    internal double GetTotalMass(){return mass;}
}
static class Search {
    internal static V3 Read(Vector3d x){return new V3(x.x,x.y,x.z);}
    internal static State At(Orbit o,double t){return o.arc.At(t-o.epoch);}
    internal static bool conflict=false;
    internal static bool Covers(Orbit o,double t){return !conflict;}
}
class BurnControl {
    internal static void Require(bool ok,string why){if(!ok)throw new InvalidOperationException(why);}
    internal static int count,point;
    internal static bool bias;
    internal Power Engine;
    internal FiniteBurn Program;
    internal static Action<BurnControl> sensor=null;
    internal double Angle=0;
    internal bool Firing,Finished;
    Vessel ship;
    internal BurnControl(Vessel v,double t,V3 dv,bool circle){
        ship=v;
        Engine=new Power{Mass=v.mass,Thrust=250,Isp=350};
        if(circle)Engine.Thrust*=PrecisionGuidance.CircularLimit(Engine,dv.Len);
        var x=Search.At(v.orbit,t);
        var next=new Orbit(new State(x.R,x.V+dv),v.mainBody,t);
        Program=FiniteBurn.Solve(t,dv,Engine,v.mainBody.gravParameter,
            u=>Search.At(v.orbit,u),u=>Search.At(next,u));
    }
    internal void Point(FlightCtrlState s,V3 a,V3 b,double t,bool front=false){if(sensor!=null)sensor(this);Require(front?a.X>.99:a.X<-.99,"aft shield orientation");point++;}
    internal void Step(FlightCtrlState s,double t){
        if(t<Program.Start)return;
        Require(ship.altitude>ship.mainBody.atmosphereDepth&&TimeWarp.CurrentRateIndex==0,"ignition in atmosphere or warp");
        Firing=true;
        if(t<Program.Start+Program.Duration){s.mainThrottle=1;return;}
        double dt=Program.Duration*(bias&&count==0?1.002:1);
        var end=FiniteBurn.Integrate(Search.At(ship.orbit,Program.Start),ship.mainBody.gravParameter,
            Engine,Program.Impulse.Unit,dt,160);
        ship.mass-=dt*Engine.Thrust/Engine.Ve;
        ship.orbit=new Orbit(end,ship.mainBody,Program.Start+dt);count++;Finished=true;
    }
}
class AeroPilotChecks {
    static void Need(bool ok,string why){BurnControl.Require(ok,why);}
    static void Fly(CelestialBody b,State initial,double scale,bool drift,bool escape,double lowAp=0){
        double gm=b.gravParameter;
        var v=new Vessel{mainBody=b,mass=31,orbit=new Orbit(initial,b,0)};
        Planetarium.t=0;TimeWarp.CurrentRateIndex=0;
        BurnControl.count=BurnControl.point=0;BurnControl.bias=drift;
        var pilot=ReplayHost.Air(v,b.Radius+250000,new AeroConfig(false,350),true);
        Need(pilot!=null,ScreenMessages.Last);
        var input=new FlightCtrlState();
        bool entered=false,exited=false,warped=false;
        double exitAt=0;
        EntryPass pass=null;
        for(int i=0;i<50000&&!pilot.Done;i++){
            double t=Planetarium.t;
            v.packed=TimeWarp.CurrentRateIndex>0;
            warped|=v.packed;
            var x=Search.At(v.orbit,t);
            v.altitude=x.R.Len-b.Radius;
            v.verticalSpeed=x.R.Dot(x.V)/x.R.Len;
            if(!entered&&v.altitude<=b.atmosphereDepth){
                Need(!v.packed&&BurnControl.point>100,"late entry");
                entered=true;exitAt=t+50;
                var model=new EntryMath(b.Radius,gm,b.atmosphereDepth,b.sphereOfInfluence,new V3(0,0,b.spin),
                    b.rho,350,Search.At(v.orbit,t-15),250000);
                pass=model.Predict(v.orbit.PeA,scale);
                Need(pass.Outcome==EntryOutcome.Captured,"unbound");
            }
            if(entered&&!exited){
                if(t>=exitAt){
                    exited=true;
                    var s=pass.Exit;
                    if(escape)s.V*=2;
                    if(lowAp>0){
                        double ra=b.Radius+lowAp,rp=b.Radius+150000,r=s.R.Len;
                        double vt=EntryMath.Tangent(gm,ra,rp)*ra/r;
                        double vr=Math.Sqrt(2*gm*(1/r-1/(ra+rp))-vt*vt);
                        s.V=s.R.Unit*vr+s.R.Cross(s.V).Unit.Cross(s.R.Unit)*vt;
                    }
                    v.orbit=new Orbit(s,b,t);v.altitude=s.R.Len-b.Radius;v.verticalSpeed=1;
                }else v.altitude=b.atmosphereDepth-100;
            }
            try{pilot.Tick();}
            catch(InvalidOperationException ex){
                if(escape&&exited&&ex.Message.Contains("远点异常")&&BurnControl.count==1)return;
                throw;
            }
            if(TimeWarp.CurrentRateIndex==0&&!v.packed)pilot.Fly(input);
            if(entered&&!exited)Need(input.mainThrottle==0&&TimeWarp.CurrentRateIndex==0,"powered air pass");
            Planetarium.t+=TimeWarp.fetch.warpRates[TimeWarp.CurrentRateIndex]*.1;
        }
        Need(!escape&&warped&&exited&&pilot.Done&&BurnControl.count==(drift?4:lowAp==250000?2:3),"sequence "+pilot.Status+" burns "+BurnControl.count);
        Console.WriteLine("pilot scale {0} drift {1} burns {2} error m {3:F3} / {4:F3}",scale,drift,BurnControl.count,v.orbit.PeA-250000,v.orbit.ApA-250000);
    }
    static void J5(CelestialBody b,State initial,string route,int limit,double scale,bool hot)
    {
        var air=File.ReadLines("Records/J5A/air.csv").Select(z=>z.Split(',').Select(double.Parse).ToArray()).ToArray();
        J5Vehicle.temp=air.Select(a=>a[2]+30*a[3]).ToArray();
        J5Vehicle.deployed=false;
        b.rho=air.Select((a,i)=>a[1]*1000/(J5Drag.Gas*J5Vehicle.temp[i])).ToArray();
        double mass=route=="passive"?31.017950621:27.134828722;
        var v=new Vessel{mainBody=b,mass=mass,orbit=new Orbit(initial,b,0)};
        Planetarium.t=0;TimeWarp.CurrentRateIndex=0;BurnControl.count=BurnControl.point=0;BurnControl.bias=false;
        var pilot=ReplayHost.Air(v,b.Radius+250000,new AeroConfig(true,0,limit),true);
        Need(pilot!=null&&J5Vehicle.deployed,"front preflight "+ScreenMessages.Last);
        var input=new FlightCtrlState();
        var law=J5Drag.Profile(J5Vehicle.temp,b.atmosphereDepth);
        var model=new EntryMath(b.Radius,b.gravParameter,b.atmosphereDepth,b.sphereOfInfluence,new V3(0,0,b.spin),
            b.rho,mass*1000,initial,250000,law);
        int entries=0;
        EntryPass active=null;
        double exitTime=0;
        for(int i=0;i<90000&&!pilot.Done;i++){
            double t=Planetarium.t;
            v.packed=TimeWarp.CurrentRateIndex>0;
            var x=Search.At(v.orbit,t);
            v.altitude=x.R.Len-b.Radius;
            v.verticalSpeed=x.R.Dot(x.V)/x.R.Len;
            if(active==null&&v.altitude<=b.atmosphereDepth){
                Need(!v.packed&&v.verticalSpeed<0&&BurnControl.point>100,"entry guard");
                entries++;exitTime=t+50;
                var o=v.orbit;
                if(entries==1)active=model.Predict(o.PeA,scale*mass/v.mass);
                else active=model.FromApoapsis(o.arc.At(.5*o.arc.Period-o.arc.Time),o.PeA,scale,v.mass/mass);
                Need(active.Outcome==EntryOutcome.Captured,"pass outcome "+entries+" "+active.Outcome);
            }
            if(active!=null){
                if(t>=exitTime){
                    v.orbit=new Orbit(active.Exit,b,t);v.altitude=active.Exit.R.Len-b.Radius;v.verticalSpeed=1;
                    active=null;
                }else{
                    v.altitude=b.atmosphereDepth-100;
                    if(hot)v.parts[0].skinTemperature=9;
                }
            }
            pilot.Tick();
            if(TimeWarp.CurrentRateIndex==0&&!v.packed)pilot.Fly(input);
            if(active!=null)Need(input.mainThrottle==0&&TimeWarp.CurrentRateIndex==0,"powered entry");
            Planetarium.t+=TimeWarp.fetch.warpRates[TimeWarp.CurrentRateIndex]*.1;
        }
        Need(pilot.Done&&entries>0&&entries<=limit&&(!hot||entries==1)&&
            (scale!=1||hot||entries==limit),"pass count "+entries+" "+pilot.Status);
        double dv=350*9.80665*Math.Log(48.13/v.mass);
        Console.WriteLine("J5A {0} scale {1} cap {2} hot {3} passes {4} total {5:F2} m/s err {6:F2}/{7:F2}",route,scale,limit,hot,entries,dv,v.orbit.PeA-250000,v.orbit.ApA-250000);
    }
    static int Main(){
        System.Threading.Thread.CurrentThread.CurrentCulture=CultureInfo.InvariantCulture;
        try{
            var d=File.ReadLines("Records/Entry/density.csv").First(s=>s.StartsWith("Jool,")).Split(',').Skip(1).Select(double.Parse).ToArray();
            var b=new CelestialBody{gravParameter=d[0],Radius=d[1],atmosphereDepth=d[2],sphereOfInfluence=2455985185,spin=d[3],rho=d.Skip(4).ToArray()};
            foreach(var route in new[]{"direct","passive"}){
                var x=File.ReadLines("Records/Passive/routes.csv").First(s=>s.StartsWith(route+",Jool,")).Split(',').Skip(8).Take(6).Select(double.Parse).ToArray();
                b.rho=d.Skip(4).ToArray();
                var initial=new State(new V3(x[0],x[1],x[2]),new V3(x[3],x[4],x[5]));
                foreach(double k in new[]{.9,1,1.1})foreach(bool drift in new[]{false,true})Fly(b,initial,k,drift,false);
                Fly(b,initial,1,false,true);
                Fly(b,initial,1,false,false,230000);Fly(b,initial,1,false,false,250000);
                var ship=new Vessel{mainBody=b,mass=31,orbit=new Orbit(initial,b,0)};
                Planetarium.t=0;
                Need(ReplayHost.Air(ship,b.Radius+250000,new AeroConfig(true,5),true)==null,"high beta accepted");
                foreach(int passes in new[]{1,3,5})J5(b,initial,route,passes,1,false);
                J5(b,initial,route,5,1,true);
                foreach(double k in new[]{.75,1.25})J5(b,initial,route,5,k,false);
            }
            Console.WriteLine("PASS 12 automated sequences, 4 low/near-target apoapses, 2 escape stops and 2 preflight fallbacks");return 0;
        }catch(Exception ex){Console.WriteLine(ex);return 1;}
    }
}
