using System;

namespace QingLan.Transfers
{
    // A device boundary for one monotonic mission clock. Reference trajectories
    // never leave the controller. The device accepts only bounded actuator commands.
    internal struct StationCommand
    {
        internal V3 Torque,Jets;
        internal double Throttle;
        internal bool Separate;
    }
    internal abstract class StationBus
    {
        internal abstract double Time {get;}
        internal abstract double Dt {get;}
        internal abstract State Ship {get;}
        internal abstract State Target {get;}
        internal abstract bool Tracked {get;}
        internal abstract V3 Forward {get;}
        internal abstract V3 Right {get;}
        internal abstract V3 Spin {get;}
        internal abstract int Stage {get;}
        internal abstract double Mass {get;}
        internal abstract double Fuel {get;}
        internal abstract double Mono {get;}
        internal abstract double Spent {get;}
        internal abstract void Write(StationCommand command);
    }
    internal sealed class StationOrder
    {
        internal readonly StationRoute Route;
        internal readonly StationBus Bus;
        internal StationOrder(StationRoute route,StationBus bus){Route=route;Bus=bus;}
        internal FlightPlan Plan(){
            return new FlightPlan("无大气同天体到站",new StepSpec("空间站发射",this),
                new StepSpec("轨道面与相位",this),new StepSpec("端口软接触",this)){Budget=Route.Budget};
        }
    }
    internal abstract class StationControl : FlightStep
    {
        protected StationRoute route;
        protected StationBus bus;
        protected VacuumStack ship;
        protected V3 aim;
        protected double error;
        double start,previous,offAxis;
        readonly RcsPulse pulse=new RcsPulse();
        StationCommand command;
        internal override double Expense {get{return bus==null?0:bus.Spent-start;}}
        internal override void Enter(object data){
            var request=(StationOrder)data;
            route=request.Route;bus=request.Bus;ship=route.Vehicle;
            start=bus.Spent;previous=bus.Time;aim=bus.Forward;
            Status="等待状态采样";
        }
        internal override void Exit(){if(bus!=null)bus.Write(new StationCommand());}
        internal override void Describe(FlightSnapshot f){
            f.Phase=Status;f.Throttle=command.Throttle;f.Firing=f.Throttle>0;
            f.Stage=bus.Stage+1;f.Residual=error;f.Countdown=Math.Max(0,route.Arrival-bus.Time);
        }
        internal override void Tick(){
            double time=bus.Time;
            if(!bus.Tracked){Fail("空间站目标丢失");return;}
            if(!(time>=previous&&time-previous<=4&&time<=route.Site.Deadline)){Fail("错过制导窗口或任务超时");return;}
            previous=time;
            if(!route.Matches(bus.Target,time)){Fail("目标轨道偏离预报");return;}
            if(!(bus.Dt>0&&bus.Dt<=2)){Fail("控制采样时长异常");return;}
            if(!(bus.Spin.Len<ship.Rate*1.05&&Math.Abs(bus.Forward.Len-1)<.001)){Fail("姿态失控");return;}
            if(!(bus.Ship.R.Len>=route.Site.Radius-.01)){Fail("穿越地表安全边界");return;}
            if(!(bus.Mass>0&&bus.Mono>0)){Fail("RCS 燃料耗尽或质量无效");return;}
            if(time<route.Arrival&&(bus.Ship.R-bus.Target.R).Len<60){Fail("交会前进入空间站保护区");return;}
            if(bus.Fuel<=1e-9&&bus.Stage+1>=ship.Stages.Length){Fail("主推进剂耗尽");return;}
            Check();
        }
        protected abstract void Check();
        protected abstract V3 Demand();
        internal override void Fly(FlightCtrlState input){
            command=new StationCommand();
            V3 demand=Demand();
            if(!Active)return;
            V3 axis=bus.Forward,side=bus.Right,third=axis.Cross(side);
            V3 turn=axis.Cross(aim);
            double angle=Math.Atan2(turn.Len,axis.Dot(aim));
            var stage=ship.Stages[bus.Stage];
            double available=ship.Torque-stage.Force*Math.Abs(stage.Arm);
            double limit=available/ship.Inertia;
            double rate=Math.Min(ship.Rate*.92,Math.Min(angle*1.5,Math.Sqrt(limit*angle)));
            V3 omega=(turn.Len>1e-10?turn.Unit:side)*rate;
            V3 torque=(omega-bus.Spin)*(ship.Inertia*Math.Min(5,1/bus.Dt));
            command.Torque=torque.Len>available?torque.Unit*available:torque;
            command.Separate=bus.Fuel<=1e-9;
            if(Main&&!command.Separate){
                if(angle<.28)command.Throttle=Math.Min(1,Math.Max(0,demand.Dot(axis)*bus.Mass/stage.Force));
                offAxis=angle>.35?offAxis+bus.Dt:0;
                if(offAxis>30){Fail("发动机指向未收敛");return;}
            }
            V3 remaining=demand-axis*(command.Throttle*stage.Force/bus.Mass);
            if(remaining.Len>1e-6&&bus.Dt<.11){
                V3 local=new V3(remaining.Dot(axis),remaining.Dot(side),remaining.Dot(third));
                var jets=ship.Jets(bus.Mass);
                command.Jets=pulse.Step(jets.Balanced(jets.Mix(local),ship.Torque),bus.Dt);
            }
            input.mainThrottle=(float)command.Throttle;
            bus.Write(command);
        }
        protected bool Main;

        protected V3 Track(){
            double t=bus.Time;
            var p=route.At(t);
            V3 dr=p.R-bus.Ship.R,dv=p.V-bus.Ship.V;
            error=dr.Len;
            if(!(error<350&&dv.Len<25)){Fail("偏离参考轨迹，停止推力");return new V3();}
            bool coast=t>=route.Lift&&t<route.TurnStart||t>=route.TurnEnd&&t<route.Raise;
            double next=t<route.TurnStart&&route.TurnEnd>route.TurnStart?route.TurnStart:route.Raise;
            if(coast&&next-t>1){
                var preview=route.At(next+3);
                V3 direction=preview.A-route.Site.Gravity(preview.R);
                if(direction.Len>.0001)aim=direction.Unit;
                Main=false;
                if(bus.Dt>.11)return new V3();
            }
            var mid=route.At(t+.5*bus.Dt);
            V3 wanted=mid.A-route.Site.Gravity(mid.R)+dr*.012+dv*.22;
            Main=wanted.Len>Math.Min(.04,.42*ship.Jet/bus.Mass);
            if(Main)aim=wanted.Unit;
            return wanted;
        }
    }
    internal sealed class StationLiftStep : StationControl
    {
        internal override bool Ascent {get{return true;}}
        protected override void Check(){
            Status="垂直起飞与转弯入轨";
            if(bus.Time<route.Lift)return;
            var p=route.At(bus.Time);
            if((bus.Ship.R-p.R).Len>15||(bus.Ship.V-p.V).Len>.5)Fail("入轨偏差超限");
            else Finish("进入追赶轨道");
        }
        protected override V3 Demand(){return Track();}
    }
    internal sealed class StationInterceptStep : StationControl
    {
        protected override void Check(){
            double t=bus.Time;
            Status=t<route.TurnStart?"等待交线":t<route.TurnEnd?"有限推力转面":t<route.Raise?"相位追赶":"抬升与速度匹配";
            if(t<route.Arrival)return;
            V3 gap=bus.Ship.R-bus.Target.R-route.Site.Port-route.Pole*110;
            if(gap.Len>10||(bus.Ship.V-bus.Target.V).Len>.4)Fail("到站位置或速度超限");
            else Finish("交会完成");
        }
        protected override V3 Demand(){return Track();}
    }
    internal sealed class StationContactStep : StationControl
    {
        readonly DockGuidance guide=new DockGuidance();
        DockSample sample;
        protected override void Check(){
            aim=route.Pole*(-1);
            V3 arm=bus.Forward*ship.Port+bus.Right*ship.Offset;
            guide.PortArm=arm.Len;
            sample=new DockSample{
                R=bus.Ship.R+arm-bus.Target.R-route.Site.Port,
                V=bus.Ship.V+bus.Spin.Cross(arm)-bus.Target.V,Normal=route.Pole,Forward=bus.Forward,
                Gravity=route.Site.Gravity(bus.Ship.R)-route.Site.Gravity(bus.Target.R),
                Accel=ship.Jets(bus.Mass).Capability(ship.Torque),Radius=16,Rate=bus.Spin.Len,
                Dt=bus.Dt,CaptureSpeed=.2,Blocked=false,Spin=new V3()
            };
            Status=guide.Step.ToString();
            double axial=sample.R.Dot(sample.Normal);
            error=(sample.R-sample.Normal*axial).Len;
            if(bus.Time-route.Arrival>600){Fail("近距接近超时");return;}
            if(axial<=.015){
                double closing=-sample.V.Dot(sample.Normal);
                double inverseMass=1/bus.Mass+1/route.Site.Mass+
                    Math.Pow(arm.Cross(sample.Normal).Len,2)/ship.Inertia+
                    Math.Pow(route.Site.Port.Cross(sample.Normal).Len,2)/route.Site.Inertia;
                double energy=500*closing*closing/inverseMass;
                if(guide.Step==DockStep.Contact&&guide.Commit&&axial>=0&&error<=.025&&
                    closing>0&&sample.V.Len<=.09&&sample.Rate<.01&&
                    sample.Forward.Dot(aim)>Math.Cos(.02)&&energy<=30)Finish("满足软接触条件");
                else Fail("接口越界或接触能量超限");
            }
        }
        protected override V3 Demand(){
            if(guide.Step==DockStep.Hold&&guide.Window.Open)guide.Commit=true;
            var a=guide.Update(sample);
            if(guide.Step==DockStep.Abort)Fail(guide.Reason);
            return a;
        }
    }
}
