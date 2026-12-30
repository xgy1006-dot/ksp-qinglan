using System;
namespace QingLan.Transfers
{
    // Replace only KSP hardware. Replay the registered production steps through the same cursor.
    internal sealed class Authority {
        internal Vessel Ship;
        internal FlightCtrlState Input;
        internal bool Coast(double left,bool enabled){
            int i=TimeWarp.CurrentRateIndex;
            Rate(enabled&&Ship.altitude>Ship.mainBody.atmosphereDepth?
                CoastWarp.Select(left,TimeWarp.fetch.warpRates,i,TimeWarp.fetch.warpRates[i]):0);
            return left>0||TimeWarp.CurrentRateIndex!=0||Ship.packed;
        }
        internal void Rate(int index){if(index!=TimeWarp.CurrentRateIndex)TimeWarp.SetRate(index,true);}
        internal void Dispose(){Releases++;Rate(0);if(Input!=null)Input.mainThrottle=0;}
        internal void Seal(){}
        internal bool LostTarget=false;
        internal int Releases;
        internal void Guard(){if(LostTarget)throw new InvalidOperationException("目标改变");}
        internal void Describe(FlightSnapshot f){}
    }
    internal abstract class PoweredStep:FlightStep {
        protected void BeginPower(){}
        protected bool SamplePower(){return TimeWarp.CurrentRateIndex==0;}
    }
    internal static class Telemetry {internal static void Motor(FlightSnapshot f,BurnControl b){}}
    internal sealed class ReplayHost
    {
        readonly FlightDirector director;
        readonly Authority lease;
        ReplayHost(Vessel v,string key,object data){
            var catalog=new FlightStepCatalog();
            catalog.Add<AeroStep>("air");
#if SATELLITE
            catalog.Add<SatelliteStep>("moon");
#endif
            lease=new Authority{Ship=v};
            director=new FlightDirector(catalog,()=>lease,s=>{});
            director.Start(new FlightPlan(key,new StepSpec(key,data)));
        }
        internal static ReplayHost Air(Vessel v,double radius,AeroConfig config,bool auto,bool keep=false){
            var host=new ReplayHost(v,"air",new AeroRequest{Config=config,Radius=radius,Warp=auto,Keep=keep});
            if(host.director.View.State==RunState.Failed)return null;
            return host;
        }
#if SATELLITE
        internal static ReplayHost Moon(Vessel v,MoonOrder request,Func<double> budget,bool auto){
            var host=new ReplayHost(v,"moon",new MoonRequest{Order=request,Budget=budget,Warp=auto});
            host.Check();return host;
        }
#endif
        internal static ReplayHost Trial(Vessel v,BrakeTrial trial){
            return new ReplayHost(v,"air",new AeroRequest{Radius=v.mainBody.Radius+250000,
                Config=new AeroConfig(true,0,1),Warp=true,Trial=trial});
        }
        internal FlightSnapshot View{get{return director.View;}}
        internal Authority Lease{get{return lease;}}
        internal bool Done{get{return director.View.State==RunState.Completed;}}
        internal string Status{get{return director.View.Status??"";}}
        internal double Wake{get{return Planetarium.t+director.View.Countdown;}}
        void Check(){if(director.View.State==RunState.Failed)throw new InvalidOperationException(Status);}
        internal void Tick(){director.Update(false,false);Check();}
        internal void Fly(FlightCtrlState input){lease.Input=input;director.Control(input,false);Check();}
        internal void Stop(FlightCtrlState input){lease.Input=input;director.Stop("abort");}
    }
}