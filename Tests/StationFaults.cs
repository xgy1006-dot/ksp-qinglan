using System;
using System.IO;
using System.Collections.Generic;
using System.Linq;

namespace QingLan.Transfers
{
    internal partial class StationChecks
    {
        static readonly List<string> faults=new List<string>{"case,phase,result"};
        static void Reject(string id,StationSite s,VacuumStack v,string reason){
            try{new StationRoute(s,v);}
            catch(InvalidOperationException e){
                Require(e.Message.Contains(reason),"unexpected rejection "+e.Message);
                faults.Add(id+",preflight,"+e.Message);return;
            }
            throw new Exception("unsafe acceptance "+id);
        }
        static VacuumStack Limit(VacuumStack model,double fuel=-1,double thrust=-1,double jet=-1,double mono=-1,double arm=-1){
            var m=model.Stages[0];
            var stage=new VacuumStage(m.Dry,fuel<0?m.Fuel:fuel,thrust<0?m.Force:thrust,m.Isp,
                m.Engines,arm<0?m.Arm:arm);
            return new VacuumStack(new[]{stage},mono<0?model.Mono:mono,jet<0?model.Jet:jet,model.Torque,
                model.Inertia,model.Rate,model.Port,model.Offset);
        }
        static void Failures(){
            var vehicle=File.ReadLines("Tests/StationVehicles.csv").Skip(1).First();
            var scenario=File.ReadLines("Tests/StationCases.csv").Single(x=>x.StartsWith("Cross,"));
            V3 side;
            var site=Site(scenario,0,out side);
            var nominal=Stack(vehicle,0);
            Reject("dry",site,Limit(nominal,fuel:.08),"预算不足");
            Reject("lowTwr",site,Limit(nominal,thrust:3),"推重比");
            Reject("weakJet",site,Limit(nominal,jet:.01),"RCS");
            Reject("mono",site,Limit(nominal,mono:.005),"RCS");
            Reject("torque",site,Limit(nominal,arm:.15),"偏心");
            Reject("late",new StationSite(site.Mu,site.Radius,site.Spin,site.Site,site.Station,site.Port,
                site.Mass,site.Inertia,500),nominal,"时限");
            foreach(var f in new[]{"attitude","fuel","manual","missed","lost","drift","rcs","lateral"}){
                new StationChecks().Run(vehicle,scenario,0,f);
            }
            Require(faults.Count==15,"fault coverage");
            File.WriteAllLines(Folder+"faults.csv",faults);
            Console.WriteLine("PASS 6 preflight refusals and 8 aborts");
        }
        string injected="";
        bool Inject(string fault,string phase){
            if(fault==null||injected!="")return false;
            if(t>10&&t<plan.Lift){
                if(fault=="attitude"){spin=forward;injected="姿态失控";}
                if(fault=="fuel"){fuel=0;injected="主推进剂耗尽";}
                if(fault=="manual"){injected="手动接管";return true;}
            }
            if(phase=="等待交线"&&fault=="missed"){t+=8;injected="错过";}
            if(phase=="有限推力转面"&&fault=="lost"){tracked=false;injected="目标丢失";}
            if(phase=="抬升与速度匹配"&&fault=="drift"){target.V+=forward;injected="偏离预报";}
            if(phase=="Line"&&fault=="rcs"){mono=0;injected="燃料";}
            // Only the sensor sample is corrupted. No further integration is allowed.
            if(phase=="Contact"&&fault=="lateral"&&
                (ship.R+forward*config.Port+right*config.Offset-target.R-site.Port).Dot(plan.Pole)<=.015){
                ship.R+=right*.04;injected="接口越界";
            }
            return false;
        }
        void VerifyFailure(string fault,string phase,FlightDirector director,FlightCtrlState input){
            var s=director.View;
            Require(injected!=""&&s.Status.Contains(injected)&&s.State==(fault=="manual"?RunState.Stopped:RunState.Failed),
                fault+" did not stop as expected: "+s.Status);
            director.Update(false,false);director.Control(input,false);
            Require(!director.Running&&cmd.Throttle==0&&cmd.Torque.Len==0&&cmd.Jets.Len==0&&!cmd.Separate,
                "output after failure");
            faults.Add(fault+","+phase+","+s.Status);
        }
    }
}