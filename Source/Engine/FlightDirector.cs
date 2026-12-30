using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;

namespace QingLan.Transfers
{
    public enum RunState { Idle, Running, Paused, Waiting, Completed, Failed, Stopped }

    // Rebuilt at the update boundary. Never retain a controller or a KSP object here.
    public sealed class FlightSnapshot
    {
        public RunState State {get;internal set;}
        public string Plan {get;internal set;}
        public string Step {get;internal set;}
        public string Phase {get;internal set;}
        public string Status {get;internal set;}
        public string Confirm {get;internal set;}
        public string Alternative {get;internal set;}
        public int Index {get;internal set;}
        public int Total {get;internal set;}
        public double Cost {get;internal set;}
        public double Budget {get;internal set;}
        public double WarpRate {get;internal set;}
        public double CoastSeconds {get;internal set;}
        public double Countdown {get;internal set;}
        public double Throttle {get;internal set;}
        public int Stage {get;internal set;}
        public bool Firing {get;internal set;}
        public double Angle {get;internal set;}
        public double Along {get;internal set;}
        public double Correction {get;internal set;}
        public double Before {get;internal set;}
        public double After {get;internal set;}
        public double Residual {get;internal set;}
        public double Thrust {get;internal set;}
        public bool AeroAlert {get;internal set;}
        public string AeroFault {get;internal set;}
        public double AeroPeak {get;internal set;}
        public bool Active {get{return State==RunState.Running||State==RunState.Paused||State==RunState.Waiting;}}
        public ReadOnlyCollection<string> Rows {get;internal set;}
        public bool Holding {get;internal set;}
        public bool Stabilized {get;internal set;}
        public bool Rudder {get;internal set;}
        public double Beta {get;internal set;}
        public double Left {get;internal set;}
        public double Right {get;internal set;}
        public bool Wing {get;internal set;}
        public bool Turn {get;internal set;}
        public double TargetAlt {get;internal set;}
        public double TargetHeading {get;internal set;}
        readonly List<string> rows=new List<string>();
        internal FlightSnapshot Copy(){return (FlightSnapshot)MemberwiseClone();}
        internal FlightSnapshot(){Rows=rows.AsReadOnly();}
        internal void Add(string format,params object[] values){rows.Add(values.Length==0?format:string.Format(format,values));}
    }
    internal sealed class StepSpec
    {
        internal readonly string Key;
        internal readonly object Data;
        internal StepSpec(string key,object data=null){Key=key;Data=data;}
    }
    internal sealed class FlightPlan
    {
        internal readonly string Name;
        internal readonly List<StepSpec> Steps;
        internal double Spent,Ascent,Budget=0;
        internal Action<bool> OnEnd=null;
        internal FlightPlan(string name,params StepSpec[] steps){Name=name;Steps=new List<StepSpec>(steps);}
    }
    internal sealed class FlightStepCatalog
    {
        readonly Dictionary<string,Func<FlightStep>> make=new Dictionary<string,Func<FlightStep>>();
        internal void Add<T>(string name) where T:FlightStep,new(){make.Add(name,()=>new T());}
        internal FlightStep Create(string key){return make[key]();}
    }
    internal abstract class FlightStep
    {
        internal FlightPlan JobPlan;
        internal Authority Lease;
        internal bool Active=true,Success;
        internal string Status="";
        internal StepSpec[] Following;
        internal virtual bool ManualAxes {get{return false;}}
        internal virtual string ExternalResult {get{return null;}}
        internal virtual double Expense {get{return 0;}}
        internal virtual bool Ascent {get{return false;}}
        internal abstract void Enter(object data);
        internal abstract void Tick();
        internal virtual void Fly(FlightCtrlState input){}
        internal virtual void Partner(FlightCtrlState input){}
        internal virtual void Exit(){}
        internal virtual void Describe(FlightSnapshot view){}
        internal virtual void Command(string action,double value){}
        protected void Finish(string message,params StepSpec[] next){
            Status=message;Following=next;Success=true;Active=false;
        }
        protected void Fail(string reason){Status=reason;Active=false;Success=false;}
    }

    // The cursor and ownership lifetime are changed only here, never in UI or steps.
    internal sealed partial class FlightDirector
    {
        readonly FlightStepCatalog catalog;
        readonly Func<Authority> acquire;
        readonly Action<string> log;
        FlightStep current;
        FlightPlan plan;
        int cursor;
        bool releasing;
        internal FlightSnapshot View {get;private set;}
        internal bool Running {get{return plan!=null;}}
        internal FlightDirector(FlightStepCatalog steps,Func<Authority> factory,Action<string> trace){
            catalog=steps;acquire=factory;log=trace;View=new FlightSnapshot();
        }
        internal void Start(FlightPlan request){
            if(Running||releasing)throw new InvalidOperationException("请先解除其他控制");
            if(request==null||request.Steps.Count==0)throw new ArgumentException("空计划");
            plan=request;cursor=0;View=new FlightSnapshot();
            log("start "+plan.Name);
            Run(Enter);
        }
        void Enter(){
            var spec=plan.Steps[cursor];
            current=catalog.Create(spec.Key);
            current.JobPlan=plan;
            current.Lease=acquire();
            log("enter "+(cursor+1)+" "+spec.Key);
            current.Enter(spec.Data);
            current.Lease.Guard();
        }
        void Publish(bool pause){
            var s=new FlightSnapshot{Plan=plan.Name,Step=plan.Steps[cursor].Key,Index=cursor+1,Total=plan.Steps.Count,
                Status=current.Status,Cost=plan.Spent+current.Expense,Budget=plan.Budget,State=RunState.Running};
            current.Lease.Describe(s);current.Describe(s);
            if(pause)s.State=RunState.Paused;
            else if(!string.IsNullOrEmpty(s.Confirm))s.State=RunState.Waiting;
            View=s;
        }
        void Run(Action work){
            try{
                work();
                if(!Running)return;
                Publish(false);
                if(!current.Active)Advance();
            }catch(Exception e){Fault(e);}
        }
        void Fault(Exception e){log("fault "+e);End(RunState.Failed,e.Message);}
        void Advance(){
            if(!current.Success){End(RunState.Failed,current.Status);return;}
            var next=current.Following;
            if(next!=null&&next.Length>0){
                plan.Steps.InsertRange(cursor+1,next);
                log("replan "+string.Join(" / ",Array.ConvertAll(next,x=>x.Key)));
            }
            if(cursor+1==plan.Steps.Count){End(RunState.Completed,current.Status);return;}
            Release();
            cursor++;
            Enter();
            Publish(false);
        }
        internal void Update(bool paused,bool manual){
            if(!Running||releasing)return;
            if(manual){Stop("手动接管");return;}
            if(paused){try{current.Lease.Rate(0);Publish(true);}catch(Exception e){Fault(e);}return;}
            Run(delegate{
                var result=current.ExternalResult;
                if(result!=null){current.Active=false;current.Success=true;current.Status=result;return;}
                current.Lease.Guard();
                if(current.Active)current.Tick();
            });
        }
        internal void Control(FlightCtrlState input,bool other){
            if(!Running||releasing||current==null||View.State==RunState.Paused)return;
            try{
                if(!current.Active||current.ExternalResult!=null){input.mainThrottle=0;return;}
                current.Lease.Guard();
                if(other)current.Partner(input);else current.Fly(input);
                if(!current.Active){
                    input.mainThrottle=0;
                    if(!current.Success)End(RunState.Failed,current.Status);
                }
            }catch(Exception e){input.mainThrottle=0;Fault(e);}
        }
        internal void Command(string action,double value=0){
            if(!Running||releasing||View.State==RunState.Paused)return;
            if(action=="confirm"&&string.IsNullOrEmpty(View.Confirm))return;
            Run(delegate{current.Lease.Guard();current.Command(action,value);});
        }
        internal void Stop(string why){End(RunState.Stopped,why);}
        void Release(){
            var old=current;
            if(old==null)return;
            current=null;releasing=true;
            try{
                try{old.Exit();}
                finally{if(old.Lease!=null)old.Lease.Dispose();}
                plan.Spent+=old.Expense;
                if(old.Ascent)plan.Ascent+=old.Expense;
                log("exit "+plan.Steps[cursor].Key+" released dv="+plan.Spent.ToString("F4"));
            }finally{releasing=false;}
        }
        void End(RunState state,string why){
            if(plan==null||releasing)return;
            var done=plan;
            try{Release();}
            catch(Exception e){state=RunState.Failed;why+=" · 释放失败 "+e.Message;log(e.ToString());}
            plan=null;
            var last=View.Copy();
            last.Step=done.Steps[cursor].Key;last.State=state;last.Status=why;last.Plan=done.Name;last.Total=done.Steps.Count;last.Index=cursor+1;
            last.Cost=done.Spent;last.Confirm=last.Alternative=null;last.Throttle=0;last.WarpRate=1;last.CoastSeconds=0;View=last;
            try{if(done.OnEnd!=null)done.OnEnd(state==RunState.Completed);}
            catch(Exception e){last.State=RunState.Failed;last.Status+=" · "+e.Message;log(e.ToString());}
            log(last.State+" "+last.Status);
        }
    }
}
