using System;
using System.Collections.Generic;
using UnityEngine;

namespace QingLan.Transfers
{
    internal sealed class Authority : IDisposable
    {
        internal readonly Vessel Ship;
        readonly FlightDirector owner;
        readonly Stack<Action> undo=new Stack<Action>();
        internal readonly List<ModuleGimbal> Locks=new List<ModuleGimbal>();
        uint reference;
        ITargetable expected;
        bool disposed;
        double retryAfter,remaining;
        internal Authority(Vessel v,FlightDirector director){
            Ship=v;owner=director;Seal();
            owner.Attach(v,false);
            undo.Push(()=>owner.Detach(v,false));
        }
        internal void Describe(FlightSnapshot f){
            if(Ship==null)return;
            f.WarpRate=TimeWarp.CurrentRate;
            f.CoastSeconds=remaining;
            f.Throttle=Ship.ctrlState.mainThrottle;
            foreach(var e in Ship.FindPartModulesImplementing<ModuleEngines>())f.Thrust+=e.finalThrust;
            f.Add("海拔 {0:F2} km    质量 {1:F3} t    速度 {2:F1} m/s",Ship.altitude/1000,Ship.GetTotalMass(),Ship.srfSpeed);
            f.Add("近点 {0:F3} km    远点 {1:F3} km",Ship.orbit.PeA/1000,Ship.orbit.ApA/1000);
        }
        internal void Seal(){reference=Ship.referenceTransformId;expected=FlightGlobals.fetch.VesselTarget;}
        internal void Guard(){
            if(Ship==null||Ship!=FlightGlobals.ActiveVessel||Ship.referenceTransformId!=reference)
                throw new InvalidOperationException("载具或控制点已改变");
            if(TimeWarp.CurrentRateIndex>0&&TimeWarp.WarpMode==TimeWarp.Modes.LOW)
                throw new InvalidOperationException("检测到物理加速");
            var now=FlightGlobals.fetch.VesselTarget;
            if(!ReferenceEquals(now,expected)){
                if(now==null&&expected is CelestialBody&&Ship.mainBody==(CelestialBody)expected)expected=null;
                else throw new InvalidOperationException("目标改变");
            }
        }
        internal void Target(ITargetable value){
            FlightGlobals.fetch.SetVesselTarget(value,true);expected=FlightGlobals.fetch.VesselTarget;
        }
        internal void Group(Vessel v,KSPActionGroup group,bool enabled){
            bool before=v.ActionGroups[group];
            if(before==enabled)return;
            var mode=v.Autopilot.Mode;
            undo.Push(delegate{
                if(v==null||v.ActionGroups[group]==before)return;
                v.ActionGroups.SetGroup(group,before);
                if(group==KSPActionGroup.SAS&&before)v.Autopilot.SetMode(mode);
            });
            v.ActionGroups.SetGroup(group,enabled);
        }
        internal void Engines(){
            Group(Ship,KSPActionGroup.SAS,false);
            foreach(var g in Ship.FindPartModulesImplementing<ModuleGimbal>())Lock(g);
        }
        internal void Lock(ModuleGimbal g,bool reclaimed=false){
            if(Locks.Contains(g)||g.gimbalLock&&!reclaimed)return;
            Locks.Add(g);
            undo.Push(()=>{if(g!=null)g.gimbalLock=false;});
            g.gimbalLock=true;
        }
        internal void Reference(Vessel v,Part port){
            var was=v.GetReferenceTransformPart();
            if(was==port)return;
            undo.Push(delegate{
                if(v!=null&&was!=null&&was.vessel==v&&port!=null&&port.vessel==v&&v.GetReferenceTransformPart()==port)
                    v.SetReferenceTransform(was,false);
            });
            v.SetReferenceTransform(port,false);
            if(v==Ship)reference=v.referenceTransformId;
        }
        internal void Partner(Vessel v){
            owner.Attach(v,true);
            undo.Push(delegate{
                owner.Detach(v,true);
                if(v!=null)v.ctrlState.pitch=v.ctrlState.yaw=v.ctrlState.roll=0;
            });
        }
        // Ground waits end before launch. Never request rails warp while flying in air.
        internal bool Coast(double left,bool enabled=true,bool ground=false){
            remaining=left;
            bool clear=ground?Ship.Landed:!Ship.Landed&&Ship.altitude>Ship.mainBody.atmosphereDepth;
            int index=enabled&&clear?CoastWarp.Select(left,TimeWarp.fetch.warpRates,
                TimeWarp.CurrentRateIndex,TimeWarp.CurrentRate):0;
            Rate(index);
            return left>0||TimeWarp.CurrentRateIndex!=0||TimeWarp.CurrentRate>1||Ship.packed;
        }
        internal void Rate(int index){
            int active=TimeWarp.CurrentRateIndex;
            if(index==0){remaining=retryAfter=0;}
            if(active==index&&(index!=0||TimeWarp.CurrentRate<=1))return;
            // KSP can temporarily reject a request during unpack or cap it by orbit.
            // Throttle only upward retries. Never defer a downshift or a stop.
            if(index>active&&Time.realtimeSinceStartup<retryAfter)return;
            TimeWarp.SetRate(index,true);
            if(index>active&&TimeWarp.CurrentRateIndex!=index)retryAfter=Time.realtimeSinceStartup+.5;
        }
        void DisposeActions(){while(undo.Count>0)Try(undo.Pop());}
        Exception issue;
        void Try(Action release){try{release();}catch(Exception e){issue=e;Debug.LogException(e);}}
        public void Dispose(){
            if(disposed)return;
            disposed=true;
            Try(()=>{if(FlightInputHandler.state!=null)FlightInputHandler.state.mainThrottle=0;});
            Try(()=>{if(Ship!=null){
                var s=Ship.ctrlState;s.mainThrottle=s.X=s.Y=s.Z=s.pitch=s.yaw=s.roll=0;
            }});
            Try(()=>Rate(0));
            DisposeActions();
            if(issue!=null)throw new InvalidOperationException("控制恢复异常",issue);
        }
    }
}
