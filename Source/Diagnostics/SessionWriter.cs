using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Threading;

namespace QingLan.Diagnostics
{
    internal sealed class SessionWriter {
        struct Entry {
            internal string Message,Id,Row,Parts;
            internal double At;
            internal bool Urgent;
        }
        static double Now {get{return (double)Stopwatch.GetTimestamp()/Stopwatch.Frequency;}}
        readonly Queue<Entry> pending=new Queue<Entry>();
        readonly Thread thread;
        readonly string meta,dll;
        internal readonly string DirectoryName,Folder;
        internal volatile string Failure,Confirmed;
        internal volatile bool Ready,Disabled;
        FlightStamp current;
        bool closing;
        int dropped,chars,marks,incidents,slot;
        double lastIncident=-100,lastMark=-100;
        string trigger,recentError;
        sealed class ErrorGroup {
            internal string Message,Stack,Level;
            internal int Repeats;
            internal double Last,Written;
        }
        readonly ErrorGroup[] errors=new ErrorGroup[16];
        void Repeats(ErrorGroup group){
            if(group==null||group.Repeats==0)return;
            Note("suppressed repeats="+group.Repeats+" "+FlightRecord.Clip(group.Message,256),false);
            group.Repeats=0;
        }
        // KSP can raise identical exception messages from different call sites.
        // Keep each stack, but do not repeatedly snapshot a continuous fault.
        bool Suppress(string message,string stack,string level,double now,ref bool incident){
            foreach(var group in errors){
                if(group==null||group.Message!=message||group.Level!=level||group.Stack!=stack)continue;
                if(now-group.Last<15)incident=false;
                group.Last=now;
                if(now-group.Written<5){group.Repeats++;return true;}
                Repeats(group);group.Written=now;return false;
            }
            Repeats(errors[slot]);
            errors[slot]=new ErrorGroup{Message=message,Stack=stack,Level=level,Written=now,Last=now};
            slot=(slot+1)%errors.Length;
            return false;
        }
        internal SessionWriter(string root,string metadata,string assembly){
            meta=metadata;dll=assembly;
            DirectoryName=DateTime.UtcNow.ToString("yyyyMMdd-HHmmss-fff")+"Z-"+Guid.NewGuid().ToString("N").Substring(0,6);
            Folder=Path.Combine(root,DirectoryName);
            thread=new Thread(Write){IsBackground=true,Name="QingLan session"};
            thread.Start();
        }
        internal void Stamp(FlightStamp value){lock(pending)current=value;}
        internal void Sample(string csv){lock(pending)Push(new Entry{Row=csv,At=Now});}
        internal void Event(string message){lock(pending)Note(FlightRecord.Clip(message,8192),false);}
        void Note(string message,bool urgent){
            Push(new Entry{Message=current.Format(DateTime.UtcNow)+" "+message,At=Now,Urgent=urgent});
        }
        static int Length(Entry item){
            return (item.Message??"").Length+(item.Row??"").Length+(item.Parts??"").Length;
        }
        void Push(Entry item){
            if(closing||Disabled||Failure!=null)return;
            int n=Length(item);
            if(pending.Count>=(item.Id!=null?528:item.Urgent?512:480)||chars+n>(item.Id!=null?4000000:item.Urgent?2800000:2400000)){
                dropped++;return;
            }
            chars+=n;pending.Enqueue(item);Monitor.Pulse(pending);
        }
        // Called from any Unity logging thread. No disk access, Unity APIs or Debug.Log.
        internal void Log(string text,string stack,string level,bool error,bool exception){
            if(!FlightRecord.Keep(text,error))return;
            lock(pending){
                if(closing||Disabled||Failure!=null)return;
                double now=Now;
                string key=FlightRecord.Clip(text,8192);
                if(error){
                    stack=FlightRecord.Clip(stack,32768);
                    if(Suppress(key,stack,level,now,ref exception))return;
                    recentError=level+" "+key+"\n"+stack;
                }
                Note(error?recentError:key,error);
                if(exception||key.StartsWith("[QLDirector]",StringComparison.Ordinal)&&
                    (key.Contains(" Failed ")||key.Contains(" Stopped ")||key.Contains(" fault ")))
                    trigger=FlightRecord.Clip(key,1024);
            }
        }
        internal string TakeTrigger(){
            lock(pending){var value=trigger;trigger=null;return value;}
        }
        internal string Capture(bool mark,string why,string summary,string parts,string row){
            lock(pending){
                if(!Ready||closing||Failure!=null)return null;
                double now=Now;
                if(!mark&&(now-lastIncident<15||incidents>=12))return null;
                if(mark&&(now-lastMark<1||marks>=12))return null;
                string id=(mark?"marks/mark-":"incidents/incident-")+DateTime.UtcNow.ToString("yyyyMMdd-HHmmss-fff")+"Z";
                var item=new Entry{Id=id,At=now,Row=row,Parts=FlightRecord.Clip(parts,1000000),
                    Message=current.Format(DateTime.UtcNow)+" "+(mark?"BUGMARK ":"INCIDENT ")+id+" "+why+
                    "\n"+summary+"\n最近错误："+(recentError??"无")};
                int before=pending.Count;Push(item);
                if(pending.Count==before)return null;
                if(mark){marks++;lastMark=now;}else{incidents++;lastIncident=now;}
                return id;
            }
        }
        internal void Close(int timeout){
            lock(pending){
                if(!closing){
                    foreach(var group in errors)Repeats(group);
                    Note("SESSION_END",true);closing=true;Monitor.Pulse(pending);
                }
            }
            if(timeout>0)thread.Join(timeout);
        }
        internal bool Finished {get{return !thread.IsAlive;}}
        void Write(){
            try{
                using(var files=new SessionFiles(Folder)){
                    if(!files.Open(meta,dll)){Disabled=true;return;}
                    Ready=true;
                    double last=0;
                    while(true){
                        Entry item=new Entry();int lost;
                        lock(pending){
                            if(pending.Count==0&&!closing)Monitor.Wait(pending,250);
                            if(pending.Count==0&&closing)break;
                            if(pending.Count>0){item=pending.Dequeue();chars-=Length(item);}
                            lost=dropped;dropped=0;
                        }
                        if(lost>0)files.Event(Now,DateTime.UtcNow.ToString("O")+" QUEUE_OVERFLOW lost="+lost);
                        if(item.Message!=null)files.Event(item.At,item.Message);
                        if(item.Row!=null)files.Sample(item.At,item.Row);
                        if(item.Id!=null){
                            files.Flush(Now,false);
                            files.Snapshot(item.At,item.Id,item.Message,item.Parts);
                            if(item.Id.StartsWith("marks/",StringComparison.Ordinal))Confirmed=item.Id;
                        }
                        if(item.Urgent||Now-last>=1){last=Now;files.Flush(last,false);}
                    }
                    files.Flush(Now,true);files.End();
                }
            }catch(Exception ex){Failure=ex.GetType().Name+": "+ex.Message;}
            finally{Ready=false;}
        }
    }
}
