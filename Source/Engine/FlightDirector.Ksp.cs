using System;
using UnityEngine;
namespace QingLan.Transfers
{
    internal sealed partial class FlightDirector
    {

        internal FlightDirector(Vessel v){
            catalog=Catalog.Build();acquire=()=>new Authority(v,this);
            log=s=>Debug.Log("[QLDirector] "+Planetarium.GetUniversalTime().ToString("F3")+" "+s);
            View=new FlightSnapshot();
        }
        internal int Subscriptions {get;private set;}
        internal void Attach(Vessel v,bool partner){
            if(partner)v.OnFlyByWire+=Secondary;else v.OnFlyByWire+=Primary;
            Subscriptions++;
        }
        internal void Detach(Vessel v,bool partner){
            if(partner)v.OnFlyByWire-=Secondary;else v.OnFlyByWire-=Primary;
            Subscriptions--;
        }
        void Primary(FlightCtrlState input){if(!FlightDriver.Pause)Control(input,false);}
        void Secondary(FlightCtrlState input){if(!FlightDriver.Pause)Control(input,true);}
        static readonly KeyCode[] manualKeys={KeyCode.W,KeyCode.S,KeyCode.A,KeyCode.D,KeyCode.Q,KeyCode.E,
            KeyCode.Z,KeyCode.Space,KeyCode.LeftShift,KeyCode.LeftControl,KeyCode.G,KeyCode.H,KeyCode.N,
            KeyCode.I,KeyCode.J,KeyCode.K,KeyCode.L};
        internal void Frame(){
            if(!Running)return;
            bool manual=Input.GetKeyDown(KeyCode.X)||Input.GetKeyDown(KeyCode.F8);
            if(current!=null&&!current.ManualAxes)foreach(var key in manualKeys)manual|=Input.GetKeyDown(key);
            Update(FlightDriver.Pause,manual);
        }
        internal void Leave(){
            try{if(Running&&current!=null&&current.ExternalResult!=null)End(RunState.Completed,current.ExternalResult);
                else Stop("切换载具或场景");}
            catch(Exception e){Fault(e);}
        }
        internal static void Select(Vessel v){FlightGlobals.SetActiveVessel(v);}
        internal static void SelectControl(Vessel v,Part point){v.SetReferenceTransform(point,true);}
    }
}
