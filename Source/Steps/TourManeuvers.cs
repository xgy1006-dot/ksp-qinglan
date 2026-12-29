using System;
using System.Linq;
namespace QingLan.Transfers
{
    internal sealed partial class TransferArcStep
    {
        DeparturePlan departure;
        double beforeKick;
        int satellite;
        Power Available(){
            var v=new VesselAnalysis(Ship);
            v.RequireDrive(.965);
            return v.Drive.Power;
        }
        State Measured(double time){
            var a=Search.At(Ship.orbit,time);
            return new State(Rotate(a.R,true),Rotate(a.V,true));
        }
        DeparturePlan Survey(){
            string why;
            var plan=DeparturePlan.Find(Route,BurnControl.DeparturePower(Ship),Measured(Now),Now-Route.Depart,
                Now+45-Route.Depart,false,Log,out why);
            Check(plan!=null,"离轨不可行 · "+why);
            Check(new VesselAnalysis(Ship).Drive.Budget>=plan.Cost,"离轨燃料不足");
            Log("选定 "+plan.Count+" 段 dv="+plan.Cost+" first="+(Route.Depart+plan.Burns[0].Start));
            return plan;
        }
        string KickName {get{return "离轨 "+(departure.Index+1)+"/"+departure.Count;}}
        void StartKick(bool initial){
            // Rebuild on waking from the actual parking orbit, including long coast phase drift.
            if(initial)departure=Survey();
            int i=departure.Index;
            double t=Route.Depart+departure.Burns[i].Start;
            Check(t>Now+40,KickName+" 准备时间不足");
            Check(Ship.orbit.PeA+home.Radius>Route.Stops[0].Body.Safe&&Ship.orbit.eccentricity<1,KickName+" 起始轨道不安全");
            string reason;
            var power=BurnControl.DeparturePower(Ship);
            var fit=departure.Fit(Route,power,Measured(t),Used,out reason);
            Check(fit!=null,KickName+" "+reason+"，保留当前轨道");
            double required=fit.Impulse.Len;
            for(int k=i+1;k<departure.Count;k++)required+=departure.Burns[k].Impulse.Len;
            Check(required<=new VesselAnalysis(Ship).Drive.Budget,KickName+" 余量不足");
            fit.Start=t;fit.Impulse=Move(fit.Impulse);
            Arm(t,fit.Impulse,KickName+(i+1==departure.Count?" · 瞄准出界":" · 抬升远点"),false,fit);
        }
        void AfterKick(){
            if(departure.Index+1==departure.Count){Leave();return;}
            var o=Ship.orbit;var h=Route.Stops[0];
            double ap=o.ApA+home.Radius;
            Check(o.PeA+home.Radius>h.Body.Safe&&ap<DeparturePlan.Ceiling(h)&&o.period<30000&&o.eccentricity<1&&
                Math.Abs(ap-departure.Ap[departure.Index])<50000,KickName+" 中间轨道验收失败");
            departure.Index++;
            double start=Route.Depart+departure.Burns[departure.Index].Start;
            Check(start>Now+240,KickName+" 滑行时间不足");
            Wait(Phase.Kick,start-180,KickName+" · 等待近点复算");
        }
        Passage Final {get{return Route.Stops[Route.Stops.Length-1];}}
        CelestialBody Planet {get{return bodies[bodies.Length-1];}}
        CelestialBody MoonBody {get{return FlightGlobals.Bodies.First(b=>b.bodyName==Route.Moons[satellite].Body.Name);}}
        void MoonLeg()
        {
            var b=Route.Moons[satellite];
            double t=Now+55;
            Check(b.Entry>t+160,"卫星接近时间不足");
            State a=Search.At(Ship.orbit,t);
            V3 aim=Search.At(MoonBody.orbit,b.Entry).R+Move(b.In.R);
            V3 change=Retarget.Solve(Planet.gravParameter,a,aim,b.Entry-t,Search.SafeRadius(Planet));
            double miss=(Search.At(Ship.orbit,b.Entry).R-aim).Len;
            Check(change.Len<45,"卫星航路偏差过大");
            Log("moon "+b.Body.Name+" miss="+miss+" dv="+change.Len);
            if(miss<.5||change.Len<.00005)NextMoonCourse();
            else Arm(t,change,"卫星瞄准 · "+b.Body.Name);
        }
        void NextMoonCourse()
        {
            var b=Route.Moons[satellite];
            double left=b.Entry-Now;
            if(course++<2&&left>2400)Wait(Phase.MoonTransfer,b.Entry-Math.Min(35000,left*.2),"前往 "+b.Body.Name);
            else Wait(Phase.MoonApproach,b.Entry-110,"接近 "+b.Body.Name);
        }
        void OnMoon()
        {
            Passage p=Route.Moons[satellite];var o=Ship.orbit;
            Check(o.eccentricity>1&&o.timeToPe>100,"卫星入界轨道异常");
            double t=Now+40;
            State a=Search.At(o,t);
            V3 change=Retarget.Flyby(a,p.Body.Mu,p.Radius,Move(p.In.R.Cross(p.In.V).Unit));
            Check(change.Len<35,"卫星飞掠修正过大");
            if(change.Len<.0001)MoonCoast();
            else Arm(t,change,"卫星近点 · "+p.Body.Name);
        }
        void MoonCoast()
        {
            var p=Route.Moons[satellite];var o=Ship.orbit;
            Check(Math.Abs(o.PeA+MoonBody.Radius-p.Radius)<300&&o.PeA+MoonBody.Radius>p.Body.Safe-300&&
                  o.timeToPe>0,"卫星近点超差");
            deadline=Now+2*o.timeToPe+200;
            Wait(Phase.MoonExit,deadline-195,"无动力飞掠 · "+p.Body.Name);
        }
        void PlanetApproach()
        {
            // A bound ellipse is normal after a successful gravity capture.
            var o=Ship.orbit;
            Check(o.timeToPe>500&&Math.Abs(o.PeA+Planet.Radius-Final.Radius)<1500000,"卫星出口偏差过大");
            State a=Search.At(o,Now+55);
            V3 change=Retarget.Flyby(a,Planet.gravParameter,Final.Radius,a.R.Cross(a.V).Unit);
            Check(change.Len<80,"最终近点修正超限");
            if(change.Len<.0001)AfterEntry();
            else Arm(Now+55,change,"复核最终近点");
        }
    }
}
