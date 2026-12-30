using QingLan.Transfers;
using System;
using UnityEngine;

namespace QingLan
{
    [KSPAddon(KSPAddon.Startup.Flight,false)]
    public sealed partial class FlightPanel : MonoBehaviour
    {
        Vessel ship;
        Diagnostics.SessionMonitor session;
        void FixedUpdate(){if(session!=null)session.Physics();}
        void LateUpdate(){
            if(session!=null)session.Frame(director==null?null:director.View,(visible?1:0)|(transferOpen?2:0)|(hidden?4:0));
        }
        void OnApplicationQuit(){if(session!=null)session.Close();}
        FlightDirector director;
        bool splitChecked,hasSplit,preset;
        FlightSnapshot terminal;
        public FlightSnapshot Snapshot {get{return director==null||director.View.State==RunState.Idle&&terminal!=null?terminal:director.View;}}
        public int InputSubscriptions {get{return director==null?0:director.Subscriptions;}}
        public void StartSingle(){StartPlan(Plans.Nodes(null,false,0,null));}
        internal void ExecuteNodes(NodeSet set){StartPlan(Plans.Nodes(set,true,0,null));}
        bool Running {get{return director!=null&&director.Running;}}
        bool runtime,announced;
        Vessel afterLaunch;
        void StartPlan(FlightPlan plan){
            director.Start(plan);
            runtime=true;transferOpen=true;assistOpen=false;announced=false;
        }
        // Test driver only. No player menu, the high-rate thermal recorder stays outside the plugin.
        public void StartBrakeTrial(Func<string> recorderHealth){
            if(Running||ship==null||director==null||recorderHealth==null)
                throw new InvalidOperationException("单圈试验需要空闲载具和记录器");
            StartPlan(Plans.BrakeTrial(ship,recorderHealth));
        }
        public void StartStation(){
            if(Running||ship==null)throw new InvalidOperationException("载具不可用或已有任务");
            StartPlan(Plans.Station(ship));
        }
        public void StartReturn(bool autoDock,bool cooperate){
            if(Running||ship==null)throw new InvalidOperationException("载具不可用或已有任务");
            StartPlan(Plans.Return(new ReturnSurvey(ship){Cooperate=cooperate},autoDock));
        }
        public void Confirm(){if(Running)director.Command("confirm");}
        public void Abort(){if(Running)director.Stop("手动接管");}
        public void ShowFlight(){transferOpen=true;}
        static bool InAir(Vessel v){return WingSensors.InAir(v);}
        bool visible, hidden;
        string status="手动飞行";
        Rect window = new Rect(22,150,335,366);
        const double Rad=180/Math.PI;

        void Start()
        {
            session=Diagnostics.SessionMonitor.Open();
            GameEvents.onHideUI.Add(Hide);
            GameEvents.onShowUI.Add(Show);
            GameEvents.onVesselChange.Add(Changed);
            Debug.Log("[QingLan] Flight panel ready");
        }

        void Hide() {hidden=true;}
        void Show() {hidden=false;}
        void Changed(Vessel next) {if(next!=ship)Detach();}
        void OnDestroy()
        {
            Detach();
            if(session!=null)session.Close();
            if(face!=null) Destroy(face);
            GameEvents.onHideUI.Remove(Hide);
            GameEvents.onShowUI.Remove(Show);
            GameEvents.onVesselChange.Remove(Changed);
        }
        void Detach()
        {
            if(director!=null){
                director.Leave();
                terminal=director.View.State==RunState.Completed?director.View:null;
            }
            director=null;runtime=false;announced=false;afterLaunch=null;splitChecked=hasSplit=preset=false;
            ResetTransfers();
            ship=null;
            visible=false;
            status="手动飞行";
        }
        void Update()
        {
            Vessel v=FlightGlobals.ready?FlightGlobals.ActiveVessel:null;
            if (v!=ship || (v==null && !ReferenceEquals(ship,null)))
            {
                Detach();
                if(v!=null&&!v.isEVA){ship=v;director=new FlightDirector(v);}
            }
            if(ship==null)return;
            if(terminal!=null&&director.View.State==RunState.Idle&&!announced){
                runtime=transferOpen=true;announced=true;
            }
            var prev=Snapshot;
            bool had=Running;
            director.Frame();
            if(!splitChecked&&ship.loaded&&!ship.packed&&ship.ReferenceTransform!=null){
                var surfaces=SplitRudder.Detect(ship);hasSplit=surfaces!=null;
                preset=hasSplit&&surfaces.Preset;splitChecked=true;
                if(preset&&!Running&&!runtime){visible=true;Wing(false,false,true);}
            }
            if(!Running&&runtime&&!announced){
                announced=true;
                ScreenMessages.PostScreenMessage("青岚  "+Snapshot.Status,6,ScreenMessageStyle.UPPER_CENTER);
                if(afterLaunch!=null&&Snapshot.State==RunState.Completed){
                    var goal=afterLaunch;afterLaunch=null;
                    runtime=false;transferOpen=useTarget=true;
                    var t=FlightGlobals.fetch.VesselTarget;
                    if(t!=null&&t.GetVessel()==goal)PlanTransfer();else note="请重新选择目标";
                }
            }
            if(had&&!Running&&prev.Wing)status=Snapshot.Status;
            if(!runtime&&!Running)UpdateTransfers();
            if(!had&&Input.GetKeyDown(KeyCode.F8)&&!hidden&&!FlightDriver.Pause){
                if(AltHeld()||runtime||queue!=null||!InAir(ship)||MapView.MapIsEnabled||transferOpen)transferOpen=!transferOpen;
                else visible=!visible;
            }
        }
        void Wing(bool hold,bool turn,bool rudder){
            if(Running&&Snapshot.Wing)director.Command(hold?"hold":"rudder",turn?1:0);
            else if(!Running)director.Start(new FlightPlan("大气飞控",new StepSpec("飞翼控制",
                new WingOptions{AssistOnly=!hold,Turn=turn,Rudder=rudder})));
            if(!Running)status=Snapshot.Status;
        }
        void Capture(bool turn){Wing(true,turn,Running&&Snapshot.Rudder);}
    }
}
