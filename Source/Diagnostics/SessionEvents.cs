using System;
using UnityEngine;

namespace QingLan.Diagnostics
{
    internal sealed partial class SessionMonitor {
        void Subscribe(){
            Application.logMessageReceivedThreaded+=Log;
            AppDomain.CurrentDomain.UnhandledException+=Unhandled;
            GameEvents.onGameSceneLoadRequested.Add(Scene);
            GameEvents.onGameStateSave.Add(Save);
            GameEvents.onGameStateLoad.Add(Load);
            GameEvents.onGameNewStart.Add(NewGame);
            GameEvents.onGamePause.Add(Pause);
            GameEvents.onGameUnpause.Add(Resume);
            GameEvents.onLaunch.Add(Report);
            GameEvents.onUndock.Add(Report);
            GameEvents.onCrash.Add(Report);
            GameEvents.onStageSeparation.Add(Report);
            GameEvents.onStageActivate.Add(Stage);
            GameEvents.onVesselChange.Add(Switch);
            GameEvents.onVesselDestroy.Add(DestroyVessel);
            GameEvents.onVesselRename.Add(Rename);
            GameEvents.onVesselSituationChange.Add(Situation);
            GameEvents.onPartCouple.Add(Couple);
            GameEvents.onPartDeCouple.Add(Split);
            GameEvents.onPartUndock.Add(Undock);
            GameEvents.onPartJointBreak.Add(Break);
            GameEvents.onPartDie.Add(Death);
        }
        void Unsubscribe(){
            Application.logMessageReceivedThreaded-=Log;
            AppDomain.CurrentDomain.UnhandledException-=Unhandled;
            try{GameEvents.onGameSceneLoadRequested.Remove(Scene);}catch{}
            try{GameEvents.onGameStateSave.Remove(Save);}catch{}
            try{GameEvents.onGameStateLoad.Remove(Load);}catch{}
            try{GameEvents.onGameNewStart.Remove(NewGame);}catch{}
            try{GameEvents.onGamePause.Remove(Pause);}catch{}
            try{GameEvents.onGameUnpause.Remove(Resume);}catch{}
            try{GameEvents.onLaunch.Remove(Report);}catch{}
            try{GameEvents.onUndock.Remove(Report);}catch{}
            try{GameEvents.onCrash.Remove(Report);}catch{}
            try{GameEvents.onStageSeparation.Remove(Report);}catch{}
            try{GameEvents.onStageActivate.Remove(Stage);}catch{}
            try{GameEvents.onVesselChange.Remove(Switch);}catch{}
            try{GameEvents.onVesselDestroy.Remove(DestroyVessel);}catch{}
            try{GameEvents.onVesselRename.Remove(Rename);}catch{}
            try{GameEvents.onVesselSituationChange.Remove(Situation);}catch{}
            try{GameEvents.onPartCouple.Remove(Couple);}catch{}
            try{GameEvents.onPartDeCouple.Remove(Split);}catch{}
            try{GameEvents.onPartUndock.Remove(Undock);}catch{}
            try{GameEvents.onPartJointBreak.Remove(Break);}catch{}
            try{GameEvents.onPartDie.Remove(Death);}catch{}
        }
        void Log(string text,string stack,LogType level){
            try{
                bool error=level==LogType.Error||level==LogType.Exception||level==LogType.Assert;
                if(FlightRecord.Keep(text,error))writer.Log(text,stack,error?level.ToString():null,error,level==LogType.Exception||level==LogType.Assert);
            }catch{}
        }
        void Unhandled(object sender,UnhandledExceptionEventArgs e){
            try{writer.Log(Convert.ToString(e.ExceptionObject),"","UnhandledException",true,true);}catch{}
        }
        static string Name(Vessel v){return v==null?"?":v.persistentId+"/"+v.id+"/"+FlightRecord.Line(v.vesselName);}
        static string PartId(Part p){return p==null?"?":Name(p.vessel)+" "+p.name+"#"+p.persistentId;}
        void Note(string s){
            try{Stamp();writer.Event(s);}catch{}
        }
        void Scene(GameScenes s){Note("SCENE -> "+s);}
        void Save(ConfigNode node){Note("SAVE "+HighLogic.SaveFolder);}
        void Load(ConfigNode node){Note("LOAD "+HighLogic.SaveFolder);}
        void NewGame(){Note("NEW GAME");}
        void Pause(){Note("PAUSE");}
        void Resume(){Note("UNPAUSE");}
        void Stage(int i){Note("STAGE "+i);}
        void Report(EventReport e){try{Note(e.eventType+" "+PartId(e.origin)+" "+e.msg);}catch{}}
        void Switch(Vessel v){try{Note("VESSEL -> "+Name(v));}catch{}}
        void DestroyVessel(Vessel v){try{Note("DESTROY "+Name(v));}catch{}}
        void Rename(GameEvents.HostedFromToAction<Vessel,string> e){try{Note("RENAME "+Name(e.host)+" "+e.from+" -> "+e.to);}catch{}}
        void Situation(GameEvents.HostedFromToAction<Vessel,Vessel.Situations> e){try{Note("SITUATION "+Name(e.host)+" "+e.from+" -> "+e.to);}catch{}}
        void Couple(GameEvents.FromToAction<Part,Part> e){try{Note("COUPLE "+PartId(e.from)+" -> "+PartId(e.to));}catch{}}
        void Split(Part p){try{Note("DECOUPLE "+PartId(p));}catch{}}
        void Undock(Part p){try{Note("UNDOCK "+PartId(p));}catch{}}
        void Break(PartJoint joint,float force){try{Note("JOINT BREAK "+PartId(joint.Child)+" "+PartId(joint.Parent)+" "+force);}catch{}}
        void Death(Part p){try{Note("PART DEATH "+PartId(p));}catch{}}
    }
}
