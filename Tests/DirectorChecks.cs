using System;
using System.Collections.Generic;
using QingLan.Transfers;
using UnityEngine;

// Only game devices are faked. Compile with the shipping director and authority.
namespace UnityEngine {
    static class Time {internal static float realtimeSinceStartup=1;}
    enum KeyCode {W,S,A,D,Q,E,Z,Space,LeftShift,LeftControl,G,H,N,I,J,K,L,X,F8}
    static class Input {
        internal static KeyCode? Press;
        internal static bool GetKeyDown(KeyCode key){return Press==key;}
    }
    static class Debug {internal static void Log(string msg){} internal static void LogException(Exception ex){throw ex;}}
}
class FlightCtrlState {internal double mainThrottle,X,Y,Z,pitch,yaw,roll;}
static class FlightInputHandler {internal static FlightCtrlState state=new FlightCtrlState();}
static class Planetarium {internal static double GetUniversalTime(){return 1;}}
static class FlightDriver {internal static bool Pause=false;}
class TimeWarp {
    internal static TimeWarp fetch=new TimeWarp();
    internal static int CurrentRateIndex;
    internal static void SetRate(int rate,bool now){CurrentRateIndex=rate;}
    internal enum Modes {LOW,HIGH}
    internal static Modes WarpMode=Modes.HIGH;
    internal float[] warpRates={1,5,10,50,100,1000,10000,100000};
    internal static float CurrentRate{get{return fetch.warpRates[CurrentRateIndex];}}
}
interface ITargetable {}
class CelestialBody:ITargetable {internal double atmosphereDepth=70000;}
class FlightGlobals {
    internal static Vessel ActiveVessel;
    internal static FlightGlobals fetch=new FlightGlobals();
    internal ITargetable VesselTarget;
    internal void SetVesselTarget(ITargetable t,bool sync){VesselTarget=t;}
    internal static void SetActiveVessel(Vessel v){ActiveVessel=v;}
}
enum KSPActionGroup {SAS,RCS}
class Groups {
    internal int writes;
    bool[] flags={true,false};
    internal bool this[KSPActionGroup k]{get{return flags[(int)k];}}
    internal void SetGroup(KSPActionGroup k,bool mode){flags[(int)k]=mode;writes++;}
}
class Auto {internal int Mode;internal void SetMode(int m){Mode=m;}}
class ModuleGimbal {internal bool gimbalLock;}
class ModuleEngines {internal double finalThrust=0;}
class Part {internal Vessel vessel;}
class Orbit {internal double PeA=0,ApA=0;}
class Vessel:ITargetable {
    internal bool Landed=false,packed=false;
    internal double altitude=90190,srfSpeed=0;
    internal Orbit orbit=new Orbit();
    internal int references;
    internal uint referenceTransformId;
    internal FlightCtrlState ctrlState=new FlightCtrlState();
    internal Groups ActionGroups=new Groups();
    internal Auto Autopilot=new Auto();
    internal Action<FlightCtrlState> OnFlyByWire;
    internal double GetTotalMass(){return 1;}
    internal ModuleGimbal motor=new ModuleGimbal();
    internal List<T> FindPartModulesImplementing<T>() where T:class{
        var items=new List<T>();if(motor is T)items.Add(motor as T);return items;
    }
    internal CelestialBody mainBody=new CelestialBody();
    Part reference;
    internal Vessel(){reference=new Part{vessel=this};}
    internal Part GetReferenceTransformPart(){return reference;}
    internal void SetReferenceTransform(Part p,bool save){reference=p;references++;referenceTransformId++;}
}
static class Catalog {
    internal static FlightStepCatalog Build(){
        var c=new FlightStepCatalog();
        c.Add<Probe>("probe");
        c.Add<Extra>("extra");
        return c;
    }
}
class Extra:FlightStep{
    internal override void Enter(object d){Probe.trace+=(string)d;}
    internal override void Tick(){Finish("ok");}
}
class Probe:FlightStep {
    internal static string trace;
    internal static int released;
    internal static Vessel second;
    string kind;
    internal override void Enter(object data){
        kind=(string)data;trace+="a";
        Lease.Engines();Lease.Lock(Lease.Ship.motor);
        Lease.Group(Lease.Ship,KSPActionGroup.RCS,true);
        Lease.Reference(Lease.Ship,new Part{vessel=Lease.Ship});
        Lease.Partner(second);Lease.Coast(19544204.5);
        if(kind=="enter")throw new Exception("enter");
    }
    internal override void Describe(FlightSnapshot v){v.Confirm="confirm";}
    internal override void Exit(){released++;if(kind=="exit")throw new Exception("exit");}
    internal override void Fly(FlightCtrlState s){s.mainThrottle=1;if(kind=="fly")throw new Exception("fly");}
    internal override void Partner(FlightCtrlState s){s.roll=1;}
    internal override void Tick(){
        Lease.Coast(19544204.5);
        if(kind=="tick")throw new Exception("tick");
        if(kind=="fail")Fail("failure");
    }
    internal override void Command(string action,double value){
        if(action=="confirm")Finish("ok",new StepSpec("extra","b"));
    }
}
class DirectorChecks {
    static void Require(bool test,string why){if(!test)throw new Exception(why);}
    static void Test(string kind){
        var ship=new Vessel();var old=ship.GetReferenceTransformPart();
        FlightGlobals.ActiveVessel=ship;FlightGlobals.fetch.VesselTarget=null;
        Probe.second=new Vessel();Probe.trace="";Probe.released=0;
        var d=new FlightDirector(ship);
        int ends=0;
        var p=new FlightPlan("test",new StepSpec("probe",kind),new StepSpec("extra","c"));
        p.OnEnd=ok=>ends++;
        d.Start(p);
        if(d.Running){
            Require(d.View.State==RunState.Waiting&&d.Subscriptions==2,"waiting");
            Require(d.View.WarpRate==100000,"high rate");
            d.Update(true,false);Require(d.View.State==RunState.Paused&&TimeWarp.CurrentRate==1,"pause");
            d.Update(false,false);
        }
        if(d.Running){
            Probe.second.OnFlyByWire(Probe.second.ctrlState);
            Require(Probe.second.ctrlState.roll==1,"partner");
            ship.OnFlyByWire(ship.ctrlState);
        }
        RunState result=RunState.Failed;
        switch(kind){
            case "ok":
                var before=d.View;d.Command("confirm");d.Frame();d.Frame();
                Require(Probe.trace=="abc"&&before.Total==2&&d.View.Total==3&&d.View.Index==3,"order/insert");
                result=RunState.Completed;break;
            case "physics":TimeWarp.WarpMode=TimeWarp.Modes.LOW;d.Frame();TimeWarp.WarpMode=TimeWarp.Modes.HIGH;break;
            case "switch":FlightGlobals.ActiveVessel=new Vessel();d.Frame();break;
            case "control":ship.referenceTransformId++;d.Frame();break;
            case "target":FlightGlobals.fetch.VesselTarget=new Vessel();d.Frame();break;
            case "X":case "F8":case "W":
                Input.Press=(KeyCode)Enum.Parse(typeof(KeyCode),kind);d.Frame();Input.Press=null;result=RunState.Stopped;break;
            case "leave":d.Leave();result=RunState.Stopped;break;
            case "cancel":d.Stop(kind);result=RunState.Stopped;break;
            case "exit":d.Command("confirm");break;
        }
        Require(!d.Running&&d.View.State==result,kind+" state "+d.View.State);
        d.Stop("again");d.Leave();d.Frame();
        Require(d.Subscriptions==0&&ship.OnFlyByWire==null&&Probe.second.OnFlyByWire==null,"callbacks");
        Require(Probe.released==1&&ends==1&&ship.references==2&&ship.GetReferenceTransformPart()==old,"once");
        Require(ship.ActionGroups.writes==4&&ship.ActionGroups[KSPActionGroup.SAS]&&!ship.ActionGroups[KSPActionGroup.RCS],"groups");
        Require(!ship.motor.gimbalLock&&TimeWarp.CurrentRateIndex==0&&ship.ctrlState.mainThrottle==0&&Probe.second.ctrlState.roll==0,"controls");
        Console.WriteLine("PASS director "+kind);
    }
    static void CoastChecks(){
        var rates=TimeWarp.fetch.warpRates;
        Require(CoastWarp.Select(19544204.5,rates,0,1)==7,"long coast");
        Require(CoastWarp.Select(1e8,new float[]{1,10,250,250000,0,float.NaN},0,1)==3,"custom rates");
        Require(CoastWarp.Select(20,new float[]{1,5,10},2,500)==1,"current exceeds preset");
        Require(CoastWarp.Select(0,rates,7,100000)==0&&CoastWarp.Select(-1,rates,0,1)==0,"expired");
        int mask=0;
        foreach(double frame in new[]{.02,.08,.21,.40}){
            double left=19544204.5;int i=0;int count=0;
            while(left>0){
                int n=CoastWarp.Select(left,rates,i,rates[i]);
                if(count>0)Require(n<=i,"reaccelerated during braking");
                mask|=1<<n;i=n;
                if(i==0)break;
                left-=frame*rates[i];count++;
                Require(left>0&&count<20000,"missed wake");
            }
            Require(left>0&&left<10,"normal rate before wake");
        }
        Require(mask==255,"missing downshift");
        var ship=new Vessel();FlightGlobals.ActiveVessel=ship;
        var d=new FlightDirector(ship);
        using(var lease=new Authority(ship,d)){
            lease.Coast(19544204.5);
            Require(TimeWarp.CurrentRateIndex==7&&TimeWarp.CurrentRate==100000,"Kerbin low orbit");
            ship.altitude=69999;lease.Coast(1000000);
            Require(TimeWarp.CurrentRateIndex==0,"atmosphere");
            ship.Landed=true;lease.Coast(1000000,true,true);
            Require(TimeWarp.CurrentRateIndex==7,"pad");
            lease.Coast(1000000,false,true);
            Require(TimeWarp.CurrentRateIndex==0,"manual waiting");
        }
        Console.WriteLine("PASS coast low orbit, custom table, actual rate, all downshifts, air, pad and opt-out");
    }
    static void Main(){CoastChecks();foreach(var k in "ok cancel physics switch control target leave X F8 W enter tick fly exit fail".Split(' '))Test(k);}
}