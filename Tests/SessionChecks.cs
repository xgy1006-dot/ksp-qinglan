using System;
using System.IO;
using System.Threading;
using QingLan.Transfers;
using QingLan.Diagnostics;

class SessionChecks {
    static void Check(bool test,string reason){if(!test)throw new Exception(reason);}
    static void Wait(Func<bool> done){
        for(int i=0;i<500&&!done();i++)Thread.Sleep(10);
        Check(done(),"timeout");
    }
    static void Snapshot(){
        var ship=new Vessel();
        FlightGlobals.ActiveVessel=ship;FlightGlobals.fetch.VesselTarget=null;
        Probe.second=new Vessel();Probe.trace="";Probe.released=0;
        var d=new FlightDirector(ship);
        d.Start(new FlightPlan("test",new StepSpec("probe","ok")));
        var snap=d.View;var input=ship.ctrlState;
        double throttle=input.mainThrottle;
        string fields=FlightRecord.Plan(snap);
        Check(fields.Contains("probe")&&fields.Contains("Waiting")&&fields.Contains("confirm"),"plan columns");
        Check(fields.Split(',').Length==FlightRecord.PlanFields.Split(',').Length,"CSV width");
        Check(d.View==snap&&d.Subscriptions==2&&Probe.trace=="a"&&input.mainThrottle==throttle,"read modified director");
        d.Stop("test stop");
        Check(FlightRecord.Incident(d.View)&&d.Subscriptions==0,"stop");
        Check(FlightRecord.Incident(new FlightSnapshot{AeroAlert=true})&&FlightRecord.Incident(new FlightSnapshot{State=RunState.Failed})
            &&!FlightRecord.Incident(new FlightSnapshot{State=RunState.Completed}),"classify");
    }
    static int Main(){
        try{Run();return 0;}catch(Exception ex){Console.WriteLine(ex.GetType().Name+" "+ex.Message+" "+ex.StackTrace);return 1;}
    }
    static void Run(){
        Snapshot();
        Check(FlightRecord.Csv("中文,\"行\n",1.5)=="\"中文,\"\"行\\n\",1.5","csv");
        Check(FlightRecord.IsMark(true,true)&&!FlightRecord.IsMark(false,true)&&!FlightRecord.IsMark(true,false),"key");
        Check(!FlightRecord.Keep("noise",false)&&!FlightRecord.Keep("[QLSession] error",true)&&
            FlightRecord.Keep("[QLBurn] arm",false)&&FlightRecord.Keep("unrelated exception",true),"filter");
        var recent=new Recent(3,12);
        recent.Add(0,"stale");recent.Add(90,"a");recent.Add(91,"b");
        Check(!recent.Read(91).Contains("stale")&&recent.Read(91).Contains("a"),"90s expiration");
        for(int i=0;i<10000;i++)recent.Add(92,"abcde");
        Check(recent.Read(92).Trim().Split('\n').Length==2,"byte bound");
        var root=Path.Combine(Path.GetTempPath(),"青岚 记录 "+Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(root);
        var session=new SessionWriter(root,"metadata",typeof(SessionChecks).Assembly.Location);
        Wait(()=>session.Ready||session.Failure!=null);
        Check(session.Ready,"open "+session.Failure);
        session.Stamp(new FlightStamp(123.25,7,6,"船 A"));
        session.Sample("before");
        var threads=new Thread[3];
        for(int i=0;i<threads.Length;i++){
            int n=i;
            threads[i]=new Thread(()=>{for(int j=0;j<60;j++)session.Log("[QLJ] "+n+" "+j,"","",false,false);});
            threads[i].Start();
        }
        foreach(var thread in threads)thread.Join();
        for(int j=0;j<100;j++)session.Log("exception","stack line","Exception",true,true);
        Check(session.TakeTrigger()=="exception"&&session.TakeTrigger()==null,"trigger dedup");
        session.Log("exception","different stack","Exception",true,true);
        Check(session.TakeTrigger()=="exception","same text but different stack");
        string id=session.Capture(false,"stop","summary","part 1","during");
        Check(id!=null&&session.Capture(false,"stop","s","p","r")==null,"incident cooldown");
        string mark=session.Capture(true,"bug","summary","part 2","mark row");
        Check(mark!=null&&session.Capture(true,"dup","s","p","r")==null,"mark cooldown");
        Wait(()=>session.Confirmed==mark);
        var p=session.Folder;
        Wait(()=>{using(var r=new StreamReader(File.Open(Path.Combine(p,"events.log"),FileMode.Open,FileAccess.Read,FileShare.ReadWrite)))return r.ReadToEnd().Contains("BUGMARK");});
        session.Close(2000);session.Close(0);
        Check(session.Finished&&session.Failure==null,"worker close");
        string events=File.ReadAllText(Path.Combine(p,"events.log"));
        Check(events.Split(new[]{"[QLJ]"},StringSplitOptions.None).Length==181&&events.Contains("suppressed repeats=99")&&events.Contains("different stack"),"concurrent and dedup");
        Check(File.ReadAllText(Path.Combine(p,id,"events.log")).Contains("stack line")&&
            File.ReadAllText(Path.Combine(p,mark,"telemetry.csv")).Contains("before")&&
            File.ReadAllText(Path.Combine(p,mark,"summary.txt")).Contains("PNG 未生成")&&
            File.ReadAllText(Path.Combine(p,mark,"parts.csv"))=="part 2","snapshot");
        Check(File.ReadAllText(Path.Combine(p,"meta.txt")).Contains("SHA256="),"hash");
        for(int i=0;i<3;i++){
            var plain=new SessionWriter(root,"plain","");
            plain.Close(2000);Check(plain.Failure==null,"rotate");
        }
        SessionFiles.Prune(root,2,long.MaxValue);
        Check(Directory.GetDirectories(root).Length==2&&Directory.Exists(p),"protect mark");
        bool quota=false;
        try{SessionFiles.Prune(root,12,1);}catch(IOException){quota=true;}
        Check(quota&&Directory.Exists(p),"quota");
        var disabled=Path.Combine(root,"disabled.flag");File.WriteAllText(disabled,"");
        var off=new SessionWriter(root,"disabled","");off.Close(2000);
        Check(off.Disabled&&!Directory.Exists(off.Folder),"opt out");
        var bad=new SessionWriter(disabled,"failure","");bad.Close(2000);bad.Event("later");
        Check(bad.Failure!=null&&!bad.Ready,"unwritable");
        Console.WriteLine("PASS sessions: real director snapshot, key, Unicode, CSV, ring, 3 log threads, dedup, flush, incident/mark, retention, quota, opt-out, I/O failure");
    }
}