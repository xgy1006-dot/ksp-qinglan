using System;
using System.Collections.Generic;

namespace QingLan.Transfers {
    static class ReturnChecks {
        static void Require(bool value){if(!value)throw new Exception("Invalid Vall return");}
        static void Main(){
            var cutoff=new ReturnWindow{Speed=855.9};
            Require(cutoff.AtCutoff(855.897)&&cutoff.AtCutoff(856)&&!cutoff.AtCutoff(855.88));
            Console.WriteLine("Ascent cutoff tolerance 0.01 m/s passed");
            const double mu=207481499473.751,spin=5.92965406096283E-05;
            var site=new V3(-1964.51186445554,242841.687448567,179869.855416123);
            var orbit=new CoastArc(new State(new V3(84836.6435212597,220577.769435516,322729.039888359),
                new V3(-370.690575577989,550.830733740479,-279.034671483794)),mu);
            var power=new Power{Mass=2.917995,Thrust=60,Isp=345};
            foreach(double epoch in new[]{0.0,1200,13000,66000}){
                var ground=ReturnWindow.Spin(site,epoch*spin);
                var mother=orbit.At(epoch);
                var p=ReturnWindow.Solve(ground,spin,mu,300000,power,mother,1315);
                Require(p.Delay>=60&&p.Cost+p.Reserve<=1315&&p.Duration>p.Elapsed+350&&p.Speed>800&&p.Speed<900);
                if(epoch==0)Require(p.Cost<1200);
                var dest=orbit.At(epoch+p.Delay+p.Duration);
                var goal=p.Aim(dest);
                var u=ReturnWindow.Spin(ground.Unit,spin*p.Delay);
                var x=u.Cross(goal.R.Unit).Unit.Cross(u);
                double t=p.Elapsed;
                var local=p.Local;
                var start=new State(u*local.R.X+x*local.R.Y,u*local.V.X+x*local.V.Y);
                var a=ReturnWindow.Intercept(mu,start,goal,p.Duration-t,p.Floor,new List<Arc>());
                Require(a.MinR>=p.Floor&&Math.Abs((a.Start-start.V).Len-p.Insert)<.001);
                var end=new CoastArc(new State(start.R,a.Start),mu).At(p.Duration-t);
                Require((end.R-goal.R).Len<.1&&Math.Abs((end.V-dest.V).Len-p.Match)<.01);
                Require(Math.Abs((end.R-dest.R).Len-180)<.1&&p.Insert+p.Match<p.Cost);
                Console.WriteLine("epoch {0:F0} wait {1:F2} flight {2:F2} dv {3:F3} aim error {4:F5} m",epoch,p.Delay,p.Duration,p.Cost,(end.R-goal.R).Len);
            }
            Scenario("Mun",200000,6.5138398e10,138984,55000,4,60,345);
            Scenario("Minmus",60000,1.7658e9,40400,30000,2,36,340);
            Scenario("Ike",130000,1.8568369e10,65517,45000,8,120,310);
            Scenario("Tylo",600000,2.82528e12,211927,130000,17,550,350);
            bool rejected=false;
            try{ReturnWindow.Solve(site,spin,mu,300000,power,orbit.At(0),1000);}
            catch(InvalidOperationException){rejected=true;}
            Require(rejected);
            Console.WriteLine("Vall return checks passed including insufficient fuel");
        }
        static void Scenario(string name,double radius,double mu,double rotation,double h,double m,double f,double isp){
            double r=radius+h;
            var target=new State(new V3(0,r,0),new V3(-Math.Sqrt(mu/r),0,0));
            var engine=new Power{Mass=m,Thrust=f,Isp=isp};
            var plan=ReturnWindow.Solve(new V3(radius+1000,0,0),2*Math.PI/rotation,mu,radius,engine,target,4200,420);
            var coast=new CoastArc(target,mu);
            var aim=plan.Aim(coast.At(plan.Duration+plan.Delay));
            var start=new State(ReturnWindow.Spin(plan.Local.R,plan.Delay*2*Math.PI/rotation),ReturnWindow.Spin(plan.Local.V,plan.Delay*2*Math.PI/rotation));
            var a=ReturnWindow.Intercept(mu,start,aim,plan.Duration-plan.Elapsed,plan.Floor,new List<Arc>());
            var end=new CoastArc(new State(start.R,a.Start),mu).At(plan.Duration-plan.Elapsed);
            Require((end.R-aim.R).Len<.1&&a.MinR>=plan.Floor&&plan.Speed>0&&plan.Throttle>0&&plan.Throttle<=1);
            Console.WriteLine("{0} cost {1:F3} speed {2:F2} floor {3:F0} pitch {4:F2} throttle {5:F2}",name,plan.Cost,plan.Speed,plan.Floor-radius,plan.Pitch,plan.Throttle);
        }
    }
}
