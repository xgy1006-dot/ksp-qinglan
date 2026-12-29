using System.Linq;
namespace QingLan.Transfers
{
    internal sealed class SeparationRequest {
        internal ModuleDockingNode Port;
        internal Vessel Destination;
        internal Part Control;
    }
    internal sealed class SeparationStep:FlightStep
    {
        SeparationRequest request;
        ModuleDockingNode peer;
        double started;
        internal override void Enter(object data){
            request=(SeparationRequest)data;
            peer=request.Port.otherNode;
            started=Planetarium.GetUniversalTime();
            Status="分离中 · 保持零油门，暂勿切船或读档";
            ModuleSeparation.Release(Lease.Ship,request.Port);
        }
        internal override void Fly(FlightCtrlState input){input.mainThrottle=0;}
        internal override void Tick(){
            double delay=Planetarium.GetUniversalTime()-started;
            if(delay<1)return;
            var port=request.Port;
            if(port==null||peer==null||delay>10){Fail("未确认分离，请检查接口");return;}
            var v=port.vessel;
            if(v==null||peer.vessel==v||v.packed)return;
            if(!VesselAnalysis.Lander(v)||!v.IsControllable||TimeWarp.CurrentRateIndex!=0){
                Fail("请手动核对分离后的着陆舱");return;
            }
            var controls=v.parts.Where(p=>p.FindModuleImplementing<ModuleCommand>()!=null).ToArray();
            request.Destination=v;
            if(controls.Length==1)request.Control=controls[0];
            Finish(controls.Length==1?"已分离 · 远离母船后展开支架并启动发动机":"已分离，请选择控制方向");
        }
    }
}
