using System;
using System.Globalization;
using System.IO;
using System.Linq;
using QingLan.Transfers;
class AscentChecks
{
    static PadPart Part(string[] a){
        return new PadPart{Parent=int.Parse(a[2]),Stage=int.Parse(a[4]),Action=(PadAction)Enum.Parse(typeof(PadAction),a[5]),
            Mass=double.Parse(a[6]),Fuel=double.Parse(a[7]),Ox=double.Parse(a[8]),Thrust=double.Parse(a[9]),
            Isp=double.Parse(a[10]),Sea=double.Parse(a[11]),X=double.Parse(a[12]),Z=double.Parse(a[13])};
    }
    static void Main(){
        System.Threading.Thread.CurrentThread.CurrentCulture=CultureInfo.InvariantCulture;
        Console.OutputEncoding=System.Text.Encoding.UTF8;
        int accepted=0,refused=0,tests=0,extra=0;double worst=0;
        foreach(var craft in File.ReadLines("Records/Ascent/parts.csv").Skip(1).Select(l=>l.Split(',')).GroupBy(a=>a[0])){
            Console.WriteLine(craft.Key);
            var parts=craft.Select(Part).ToArray();
            try{
                var stack=LaunchStack.Read(parts,parts.Max(p=>p.Stage));
                foreach(var s in stack.Stages)
                    Console.WriteLine(" stage {0} wet {1:F3} fuel {2:F2} TWR {3:F3} dV {4:F1} offset {5:F3}",s.Index,s.Start,s.Fuel,s.TWR,s.DV,s.Offset);
                foreach(double h in new[]{90000.0,120000,160000}){
                    var a=AscentMath.Optimize(stack,h);
                    if(!(a.MinMargin>18&&Math.Abs(a.Ap-h)<2000&&a.PeakG<3.6&&a.Remaining>0&&a.Angle>0))throw new Exception("invalid launch profile");
                    double r=600000+h,n=Math.Sqrt(3.5316e12/(r*r*r));
                    foreach(double target in new[]{685000.0,740000.0,810000.0}){
                        if(Math.Abs(target-r)<=5000)continue;
                        double delay=AscentMath.StationDelay(a,-1.65,2.4,target,240);
                        double flight=Math.PI*Math.Sqrt(Math.Pow((r+target)*.5,3)/3.5316e12);
                        double angle=-1.65+2*Math.PI*delay/21549.42518309+a.Angle+n*240+Math.PI;
                        double other=2.4+Math.Sqrt(3.5316e12/Math.Pow(target,3))*(delay+a.AscentTime+240+flight);
                        if(delay<20||Math.Abs(Math.IEEERemainder(angle-other,2*Math.PI))>1e-7)throw new Exception("station timing");
                    }
                    double lift=AscentMath.LaunchTime(a,17949082.13,.2,23781000,-1.75,21549.42518309);
                    double phase=.2+2*Math.PI*(lift-17949082.13)/21549.42518309+a.Angle+n*(23781000-lift-a.AscentTime);
                    if(!(Math.Abs(Math.IEEERemainder(phase+1.75,2*Math.PI))<.000001))throw new Exception("launch timing");
                    int good=0;
                    foreach(double drag in new[]{.6,.8,1,1.3,1.5})
                    foreach(double thrust in new[]{.97,1,1.02})
                    foreach(double lag in new[]{.3,.7,1.1}){
                        var trial=AscentMath.Simulate(stack,a,.20,drag,thrust,lag);
                        tests++;
                        if(trial==null||trial.Final>a.Final||Math.Abs(trial.Ap-h)>2000||trial.PeakG>=3.6)continue;
                        const double gm=3.5316e12;
                        State origin=trial.AtAp;
                        V3 dv=origin.V.Unit*trial.Circular;
                        var approach=new CoastArc(origin,gm);
                        var goal=new CoastArc(new State(origin.R,origin.V+dv),gm);
                        var engine=trial.Engine;
                        engine.Thrust*=PrecisionGuidance.CircularLimit(engine,dv.Len);
                        try{
                            var burn=FiniteBurn.Solve(0,dv,engine,gm,approach.At,goal.At);
                            var exit=FiniteBurn.Integrate(approach.At(burn.Start),gm,engine,burn.Impulse.Unit,burn.Duration,128);
                            var orbit=new CoastArc(exit,gm);
                            double err=Math.Max(Math.Abs(orbit.Peri-600000-h),Math.Abs(-2*gm/orbit.Energy-orbit.Peri-600000-h));
                            worst=Math.Max(worst,err);
                            if(err<2000)good++;
                        }catch(ArgumentException){continue;}
                    }
                    extra+=good;
                    Console.Write(" {0}/45",good);
                    Console.WriteLine(" {0}km start {1} scale {2} slope {3} Q {4:F1} g {5:F1} t {6:F1} Ap {7:F1} circular {8:F1} total {9:F1} left {10:F1} final {11}",h/1000,a.Turn,a.Scale,a.Slope,a.PeakQ,a.PeakG,a.AscentTime,a.Ap,a.Circular,a.DV,a.Remaining,a.Final);
                }
                accepted++;
                if(craft.Key=="QL-J5"){
                    if(stack.Stages.Count!=3||Math.Abs(stack.Stages[0].Start-302.325)>.001||Math.Abs(stack.Stages[1].Start-108.29)>.001||
                       Math.Abs(stack.Stages[2].Start-48.13)>.001)throw new Exception("QL-J5 mass mismatch");
                    foreach(int fail in new[]{1,2,3,4,5}){
                        var copy=craft.Select(Part).ToArray();
                        if(fail==1)copy[17].Thrust*=.5;
                        if(fail==2)copy[17].X+=.5;
                        if(fail==3)copy[0].Action=PadAction.None;
                        if(fail==4)copy[17].Parent=17;
                        if(fail==5)copy[17].Action=PadAction.Other;
                        bool rejected=false;
                        try{LaunchStack.Read(copy,4);}catch(ArgumentException){rejected=true;}
                        if(!rejected)throw new Exception("guard "+fail);
                    }
                }
            }catch(ArgumentException e){refused++;Console.WriteLine(" rejected "+e.Message);}
        }
        Console.WriteLine("accepted {0} rejected {1} stress {2}/{3}",accepted,refused,extra,tests);
        if(accepted<4||refused<5||tests!=540||extra<490)throw new Exception("validation failure");
        Console.WriteLine("max untrimmed altitude error "+worst.ToString("F2")+" m");
    }
}
