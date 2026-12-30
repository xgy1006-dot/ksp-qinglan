using System;
using System.IO;
using System.Linq;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using QingLan.Transfers;

class FlightCtrlState {internal float mainThrottle;}
namespace QingLan.Transfers
{
    internal sealed class Authority {
        internal void Dispose(){}
        internal void Rate(int i){}
        internal void Guard(){}
        internal void Describe(FlightSnapshot view){}
    }
    internal partial class StationChecks : StationBus
    {
        const double Rad=Math.PI/180;
        static readonly string Folder="Records/LaunchDock/Phase1/";
        static double D(string s){return double.Parse(s,CultureInfo.InvariantCulture);}
        static VacuumStack Stack(string line,int variation){
            string[] c=line.Split(',');
            var stages=c[8].Split('|').Select(raw=>{
                var f=raw.Split(':').Select(D).ToArray();
                return new VacuumStage(f[0]*(1+.02*variation),f[1],f[2]*(1-.02*variation),f[3],(int)f[4],f[5]);
            }).ToArray();
            return new VacuumStack(stages,D(c[1]),D(c[2]),D(c[3]),D(c[4]),D(c[5]),D(c[6]),D(c[7]));
        }
        static StationSite Site(string line,int variation,out V3 right){
            var c=line.Split(',');
            double lat=D(c[5])*Rad,lon=D(c[6])*Rad,heading=D(c[7])*Rad;
            double r=D(c[3]),mu=D(c[2]),a=r+D(c[8]),inc=D(c[9])*Rad,lan=D(c[10])*Rad;
            double phase=(D(c[11])+variation*13)*Rad;
            var u=new V3(Math.Cos(lat)*Math.Cos(lon),Math.Cos(lat)*Math.Sin(lon),Math.Sin(lat));
            var east=new V3(-Math.Sin(lon),Math.Cos(lon),0);
            right=east*Math.Cos(heading)+u.Cross(east)*Math.Sin(heading);
            var p=new V3(Math.Cos(lan),Math.Sin(lan),0);
            var q=new V3(-Math.Sin(lan)*Math.Cos(inc),Math.Cos(lan)*Math.Cos(inc),Math.Sin(inc));
            State goal=new State((p*Math.Cos(phase)+q*Math.Sin(phase))*a,
                (q*Math.Cos(phase)-p*Math.Sin(phase))*Math.Sqrt(mu/a));
            return new StationSite(mu,r,2*Math.PI/D(c[4]),u*r,goal,p.Cross(q)*6+p*.45,32,540,86400);
        }

        double t,dt=.1,mass,fuel,mono,spent;
        int stage;
        State ship,target;
        V3 forward,right,spin;
        bool tracked=true;
        StationCommand cmd;
        StationRoute plan;
        VacuumStack config;
        StationSite site;
        internal override double Time {get{return t;}}
        internal override double Dt {get{return dt;}}
        internal override State Ship {get{return ship;}}
        internal override State Target {get{return target;}}
        internal override V3 Forward {get{return forward;}}
        internal override V3 Right {get{return right;}}
        internal override V3 Spin {get{return spin;}}
        internal override bool Tracked {get{return tracked;}}
        internal override int Stage {get{return stage;}}
        internal override double Mass {get{return mass;}}
        internal override double Fuel {get{return fuel;}}
        internal override double Mono {get{return mono;}}
        internal override double Spent {get{return spent;}}
        internal override void Write(StationCommand x){cmd=x;}

        static V3 Rotate(V3 v,V3 axis,double theta){
            if(theta==0)return v;
            V3 u=axis.Unit;
            return v*Math.Cos(theta)+u.Cross(v)*Math.Sin(theta)+u*(u.Dot(v)*(1-Math.Cos(theta)));
        }
        // RK4 with the force held over one actuator sample and continuously
        // changing mass. Surface rotation is present in the inertial initial state.
        State Integrate(State s,V3 force,double m,double dm){
            V3 a=site.Gravity(s.R)+force/m;
            V3 vb=s.V+a*(dt/2),b=site.Gravity(s.R+s.V*(dt/2))+force/(m-dm/2);
            V3 vc=s.V+b*(dt/2),c=site.Gravity(s.R+vb*(dt/2))+force/(m-dm/2);
            V3 vd=s.V+c*dt,d=site.Gravity(s.R+vc*dt)+force/(m-dm);
            return new State(s.R+(s.V+(vb+vc)*2+vd)*(dt/6),s.V+(a+(b+c)*2+d)*(dt/6));
        }
        static void Require(bool ok,string why){if(!ok)throw new Exception(why);}
        void Physics(int variation){
            if(cmd.Separate){
                Require(fuel<1e-8&&stage+1<config.Stages.Length,"bad separation");
                mass-=config.Stages[stage++].Dry;fuel=config.Stages[stage].Fuel;
            }
            var motor=config.Stages[stage];
            double main=Math.Min(cmd.Throttle*motor.Force*(1+.003*variation),fuel*motor.Isp*9.80665/dt);
            V3 jet=cmd.Jets*(config.Jet*(1+.02*variation));
            double use=main*dt/(9.80665*motor.Isp);
            double gas=(Math.Abs(jet.X)+Math.Abs(jet.Y)+Math.Abs(jet.Z))*dt/(9.80665*240);
            Require(cmd.Torque.Len+Math.Abs(motor.Arm)*main<=config.Torque+1e-6,"torque saturation");
            V3 next=spin+cmd.Torque*(dt/config.Inertia);
            V3 rotation=(next+spin)*(.5*dt);
            V3 f=forward*(main+jet.X)+right*jet.Y+forward.Cross(right)*jet.Z;
            f=Rotate(f,rotation,rotation.Len*.5);
            forward=Rotate(forward,rotation,rotation.Len).Unit;
            right=Rotate(right,rotation,rotation.Len);
            right=(right-forward*forward.Dot(right)).Unit;
            spin=next;
            Require(mono>=gas&&mass>use+gas,"fuel exhausted");
            ship=Integrate(ship,f,mass,use+gas);
            target=Integrate(target,new V3(),site.Mass,0);
            spent+=(main+jet.Len)*dt/(mass-.5*(use+gas));
            fuel-=use;mono-=gas;mass-=use+gas;t+=dt;
        }
        string Run(string vehicle,string scenario,int variation,string fault=null){
            var timer=Stopwatch.StartNew();
            string id=vehicle.Split(',')[0]+","+scenario.Split(',')[0]+","+variation;
            config=Stack(vehicle,variation);site=Site(scenario,variation,out right);
            ship=site.Initial;target=site.Station;forward=ship.R.Unit;spin=new V3(0,0,site.Spin);
            mass=config.Mass;fuel=config.Stages[0].Fuel;mono=config.Mono;
            plan=new StationRoute(site,config);
            verify=new Reference(site,config,right);
            var catalog=new FlightStepCatalog();Catalog.RegisterStation(catalog);
            var director=new FlightDirector(catalog,()=>new Authority(),msg=>{});
            var input=new FlightCtrlState();
            director.Start(new StationOrder(plan,this).Plan());
            string last="",lastPhase="";
            while(director.Running){
                bool quiet=t>plan.Lift+15&&t<plan.TurnStart-30||t>plan.TurnEnd+15&&t<plan.Raise-30;
                dt=quiet&&spin.Len<1e-5?2:.1;
                director.Update(false,Inject(fault,lastPhase));
                if(!director.Running)break;
                var view=director.View;
                if(last!=view.Step){last=view.Step;continue;}
                director.Control(input,false);
                if(!director.Running)break;
                if(lastPhase!=view.Phase){
                    lastPhase=view.Phase;if(fault==null)Record(id,lastPhase);
                    if(lastPhase=="Hold")held=true;
                    if(lastPhase=="Final")final=true;
                }
                if(cmd.Separate&&fault==null)Record(id,"separate");
                verify.Replay(cmd,dt,variation,plan);
                Physics(variation);verify.Compare(ship);
            }
            if(fault!=null){VerifyFailure(fault,lastPhase,director,input);return "";}
            var s=director.View;
            if(s.State!=RunState.Completed){
                var p=plan.At(t);
                throw new Exception(string.Format("{0} {1} t={2:F2} dr={3:F4} dv={4:F4} mono={5:F4} gap={6:F2} stage={7}",
                    s.Step,s.Status,t,(ship.R-p.R).Len,(ship.V-p.V).Len,mono,(ship.R-target.R).Len,stage));
            }
            Record(id,"complete");
            V3 arm=forward*config.Port+right*config.Offset;
            V3 gap=ship.R+arm-target.R-site.Port;
            return string.Format("{0},{1:F2},{2:F2},{3:F2},{4:F2},{5:F2},{6:F2},{7:F4},{8:F5},{9},{10:F2},{11:F5},{12:F5},{13:F5},{14:F5},{15}",
                id,plan.Angle/Rad,plan.TurnCost,plan.Budget,plan.Required,spent,t,fuel,mono,stage,
                plan.Arrival,gap.Dot(plan.Pole),gap.Cross(plan.Pole).Len,(ship.V+spin.Cross(arm)-target.V).Len,
                Math.Acos(Math.Min(1,-forward.Dot(plan.Pole)))/Rad,timer.ElapsedMilliseconds)+AuditContact();
        }
        static int Main(string[] args){
            System.Threading.Thread.CurrentThread.CurrentCulture=CultureInfo.InvariantCulture;
            Directory.CreateDirectory(Folder);
            if(args.Length==0||args[0]=="faults")Failures();
            if(args.Length>0&&args[0]=="faults")return 0;
            int bad=0;
            var rows=new List<string>{"vehicle,scenario,variant,plane_deg,turn_dv,budget,planned_main,spent,seconds,stage_fuel_t,mono_t,separations,meet,axial,side,speed,angle_deg,ms,main_dv,turn_spent,main_used_t,mono_used_t,energy_J,a_error_m,peak_dr_m,peak_dv,delta_cost,ref_side,ref_speed,station_dr_m"};
            foreach(int variation in new[]{0,1,-1}){
                if(variation!=0&&args.Length>0)break;
                foreach(string scenario in File.ReadAllLines("Tests/StationCases.csv").Skip(1))
                foreach(string vehicle in File.ReadAllLines("Tests/StationVehicles.csv").Skip(1)){
                    if(args.Length>0&&!scenario.StartsWith(args[0]))continue;
                    if(args.Length>1&&!vehicle.StartsWith(args[1]))continue;
                    try{
                        var line=new StationChecks().Run(vehicle,scenario,variation);
                        rows.Add(line);Console.WriteLine(line);
                    }catch(Exception e){
                        Console.WriteLine("FAIL "+vehicle.Split(',')[0]+" "+scenario.Split(',')[0]+" "+variation+" "+e.Message);bad++;
                    }
                }
                if(bad>0)break;
            }
            if(args.Length==0){
                File.WriteAllLines(Folder+"matrix.csv",rows);
                File.WriteAllLines(Folder+"events.csv",timeline);
                Require(bad>0||rows.Count>=145,"incomplete matrix");
            }
            if(rows.Count==1&&bad==0)throw new ArgumentException("no matching scene");
            Console.WriteLine("passed "+(rows.Count-1)+" failed "+bad);
            return bad==0?0:1;
        }
    }
}