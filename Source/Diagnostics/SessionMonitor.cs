using System;
using System.IO;
using System.Reflection;
using System.Text;
using UnityEngine;
using QingLan.Transfers;

namespace QingLan.Diagnostics
{
    internal sealed partial class SessionMonitor {
        readonly FlightTelemetry telemetry=new FlightTelemetry();
        readonly SessionWriter writer;
        readonly System.Diagnostics.Stopwatch timer=System.Diagnostics.Stopwatch.StartNew();
        string context="FLIGHT",pilot,confirmed,save,vesselName;
        int physics,ui=-1,rate=-1,stage=-1;
        double due,boost,block;
        bool warned,closed,rcs,sas,packed;
        Vessel vessel;
        ITargetable target;
        VesselType vesselType;
        FlightSnapshot previous;
        FlightStamp stamp;

        static void Info(StringBuilder b,string key,Func<object> read){
            b.Append(key).Append('=');
            try{b.AppendLine(FlightRecord.Line(Convert.ToString(read())));}catch{b.AppendLine("unknown");}
        }
        static string Meta(Assembly assembly){
            var b=new StringBuilder("format=QingLan session v1\nclock=UTC\nstartUTC="+DateTime.UtcNow.ToString("O")+"\n");
            Info(b,"version",()=>assembly.GetName().Version);
            Info(b,"KSP",()=>Versioning.GetVersionStringFull());
            Info(b,"Unity",()=>Application.unityVersion);
            Info(b,"platform",()=>Application.platform);
            Info(b,"OS",()=>SystemInfo.operatingSystem);
            Info(b,"language",()=>GameSettings.LANGUAGE);
            Info(b,"save",()=>HighLogic.SaveFolder);
            Info(b,"fixedDeltaTime",()=>Time.fixedDeltaTime);
            Info(b,"physicsLimit",()=>GameSettings.PHYSICS_FRAME_DT_LIMIT);
            Info(b,"warpSOI",()=>GameSettings.ORBIT_WARP_DOWN_AT_SOI);
            Info(b,"warpMax",()=>GameSettings.ORBIT_WARP_MAXRATE_MODE);
            Info(b,"infinitePropellant",()=>CheatOptions.InfinitePropellant);
            Info(b,"infiniteEC",()=>CheatOptions.InfiniteElectricity);
            Info(b,"ignoreMaxTemp",()=>CheatOptions.IgnoreMaxTemperature);
            Info(b,"noCrashDamage",()=>CheatOptions.NoCrashDamage);
            try{
                foreach(var a in AssemblyLoader.loadedAssemblies)
                    try{var n=a.assembly.GetName();b.AppendLine("mod="+n.Name+" "+n.Version);}catch{}
            }catch{b.AppendLine("mods=unknown");}
            return b.ToString();
        }
        internal static SessionMonitor Open(){
            try{
                var root=Path.Combine(KSPUtil.ApplicationRootPath,"QingLanSessions");
                if(File.Exists(Path.Combine(root,"disabled.flag")))return null;
                return new SessionMonitor(root);
            }catch(Exception ex){Warn(ex.Message);return null;}
        }
        static void Warn(string why){
            try{Debug.LogWarning("[QLSession] "+why);
                ScreenMessages.PostScreenMessage("青岚黑匣子记录受限 · "+FlightRecord.Clip(why,100),6,ScreenMessageStyle.UPPER_CENTER);
            }catch{}
        }
        SessionMonitor(string root){
            var assembly=typeof(SessionMonitor).Assembly;
            string path="unknown";
            try{path=assembly.Location;}catch{}
            writer=new SessionWriter(root,Meta(assembly),path);
            try{Subscribe();Note("SESSION_START Flight "+HighLogic.SaveFolder);}
            catch{Close();throw;}
        }
        internal void Physics(){physics++;}
        void Stamp(){
            stamp=new FlightStamp(Planetarium.GetUniversalTime(),Time.frameCount,physics,context);
            writer.Stamp(stamp);
        }
        void Observe(Vessel v,FlightSnapshot s,int panels){
            bool change=!ReferenceEquals(v,vessel);
            bool state=previous==null||s.State!=previous.State||s.Plan!=previous.Plan||s.Step!=previous.Step||
                s.Index!=previous.Index||s.Phase!=previous.Phase||s.Firing!=previous.Firing||
                s.Confirm!=previous.Confirm||s.AeroAlert!=previous.AeroAlert||s.AeroFault!=previous.AeroFault;
            bool identity=change||HighLogic.SaveFolder!=save||v!=null&&(v.vesselName!=vesselName||v.vesselType!=vesselType);
            if(state||identity){
                save=HighLogic.SaveFolder;vessel=v;
                if(v!=null){vesselName=v.vesselName;vesselType=v.vesselType;}
                pilot=s.Plan+" "+s.Index+"/"+s.Total+" "+s.Step+" "+s.Phase+" "+s.State;
                context="Flight "+save+" "+Name(v)+" "+pilot;
                if(identity)due=0;
            }
            Stamp();
            if(identity)writer.Event("ACTIVE "+(v==null?"none":v.vesselType+" "+v.situation));
            if(state)writer.Event("STATE "+pilot+" firing="+s.Firing+" confirm="+s.Confirm+" status="+s.Status+" alert="+s.AeroAlert+" "+s.AeroFault);
            previous=s;
            if(ui!=panels){ui=panels;writer.Event("UI wing="+((ui&1)!=0)+" transfer="+((ui&2)!=0)+" hidden="+((ui&4)!=0));}
            if(rate!=TimeWarp.CurrentRateIndex||change){
                rate=TimeWarp.CurrentRateIndex;writer.Event("WARP index="+rate+" rate="+TimeWarp.CurrentRate+" mode="+TimeWarp.WarpMode);
            }
            if(v==null)return;
            var goal=FlightGlobals.fetch==null?null:FlightGlobals.fetch.VesselTarget;
            if(change||!ReferenceEquals(target,goal)){
                target=goal;
                try{writer.Event("TARGET "+(goal==null?"none":goal.GetType().Name+" "+goal.GetName()));}catch{}
            }
            bool a=v.ActionGroups[KSPActionGroup.RCS],b=v.ActionGroups[KSPActionGroup.SAS];
            if(change||a!=rcs||b!=sas||stage!=v.currentStage||packed!=v.packed){
                rcs=a;sas=b;stage=v.currentStage;packed=v.packed;
                writer.Event("SHIP RCS="+rcs+" SAS="+sas+" stage="+stage+" packed="+packed);
            }
        }
        internal void Frame(FlightSnapshot view,int panels){
            if(closed)return;
            try{
                if(writer.Failure!=null){Warn(writer.Failure);Close();return;}
                if(writer.Disabled){Close();return;}
                if(writer.Confirmed!=confirmed){
                    confirmed=writer.Confirmed;
                    ScreenMessages.PostScreenMessage("青岚黑匣子 · 已标记问题 "+writer.DirectoryName+"/"+confirmed,5,ScreenMessageStyle.UPPER_CENTER);
                }
                var s=view??Idle;
                var v=FlightGlobals.ActiveVessel;
                var incident=FlightRecord.Incident(s)&&(!FlightRecord.Incident(previous)||previous.State!=s.State);
                Observe(v,s,panels);
                bool mark=FlightRecord.IsMark(Input.GetKey(KeyCode.RightControl),Input.GetKeyDown(KeyCode.Semicolon));
                if(!writer.Ready){
                    if(mark)Warn("目录尚在初始化，请稍后重试");
                    return;
                }
                double now=timer.Elapsed.TotalSeconds;
                string trigger=writer.TakeTrigger();
                if(incident)trigger=s.State+" "+s.Status+" "+s.AeroFault;
                if(trigger!=null)boost=now+45;
                if(mark||trigger!=null&&now>=block){
                    if(!mark)block=now+15;
                    Capture(mark,trigger??"手动标记",v,s);
                    boost=now+45;due=now+.2;
                }else if(now>=due){
                    due=now+(s.Active||now<boost ? .2 : .5);
                    writer.Sample(telemetry.Read(stamp,v,s,false));
                }
            }catch(Exception e){Degrade(e);}
        }
        static readonly FlightSnapshot Idle=new FlightSnapshot();
        void Degrade(Exception e){
            if(warned)return;
            warned=true;
            try{writer.Event("DEGRADED "+e);Warn(e.Message);}catch{}
        }
        void Capture(bool mark,string why,Vessel v,FlightSnapshot s){
            string row=null;
            try{row=telemetry.Read(stamp,v,s,true);}catch(Exception e){Degrade(e);}
            string id=writer.Capture(mark,why,telemetry.Summary,telemetry.Parts,row);
            if(!mark)return;
            if(id==null){Warn("标记过密、队列已满或已达本次 12 个标记上限");return;}
            try{ScreenCapture.CaptureScreenshot(Path.Combine(writer.Folder,id+".png"));}
            catch(Exception e){writer.Event("SCREENSHOT failed "+e);}
        }
        internal void Close(){
            if(closed)return;
            closed=true;
            try{Unsubscribe();}catch{}
            try{
                string cause=writer.TakeTrigger();
                if(cause!=null&&writer.Ready){
                    try{Capture(false,cause,FlightGlobals.ActiveVessel,previous??Idle);}catch{}
                }
                writer.Close(300);
            }catch{}
        }
    }
}
