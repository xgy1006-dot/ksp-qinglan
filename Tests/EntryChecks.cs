using System;
using System.IO;
using System.Linq;
using System.Globalization;
using QingLan.Transfers;
class EntryChecks
{
    static void Check(bool x,string why){if(!x)throw new Exception(why);}
    static void Main()
    {
        System.Threading.Thread.CurrentThread.CurrentCulture=CultureInfo.InvariantCulture;
        int cases=0,bound=0,unsafeCount=0,rescued=0;
        double error=0,change=0;
        using(var f=new StreamWriter("Records/Entry/paths.csv")){
            f.WriteLine("body,beta,vinf,angle,apGoal,pe,perilow,apo,weak,strong,maxQ,maxG,heat,vacuum,raise");
            foreach(string line in File.ReadAllLines("Records/Entry/density.csv")){
                string[] fields=line.Split(',');
                string name=fields[0];
                double[] data=fields.Skip(1).Select(s=>double.Parse(s)).ToArray();
                double mu=data[0],r=data[1],top=data[2],omega=data[3],soi=name=="Laythe"?3723645:name=="Jool"?2455985185.0:name=="Duna"?47921949:name=="Eve"?85109365:84159286;
                double[] rho=data.Skip(4).ToArray();
                double vinf=name=="Duna"?750:name=="Jool"?2200:1400;
                for(int i=0;i<12;i++){
                    double ballistic=new[]{125,350,800}[i%3],angle=i%2==0?.2:2.85;
                    double target=i<6?2*r:5*r;
                    double excess=vinf*(1+.15*(i%3));
                    var vel=new V3(-excess,Math.Cos(angle)*Math.Sqrt(2*mu/(r+top)),Math.Sin(angle)*Math.Sqrt(2*mu/(r+top)));
                    var start=new State(new V3(r+top,0,0),vel);
                    var spin=new V3(0,0,omega);
                    var model=new EntryMath(r,mu,top,soi,spin,rho,ballistic,start);
                    var recovered=model.Boundary(model.CurrentPe);
                    Check((recovered.R-start.R).Len<.001&&(recovered.V-start.V).Len<.00001,"boundary");
                    Check(model.Predict(.5*top,0).Outcome==EntryOutcome.Escape,"vacuum");
                    Check(model.Predict(.01*top,2).Outcome==EntryOutcome.NoExit,"deep");
                    var p=model.Solve(target);
                    var a=p.Nominal;
                    var fine=model.Predict(a.Pe,1,.05);
                    Check(fine.Outcome==EntryOutcome.Captured&&a.G>0&&a.Q>0&&a.Lift>0&&a.Lift<p.Vacuum,"target");
                    error=Math.Max(error,Math.Abs(a.Ap-target));
                    change=Math.Max(change,Math.Abs(fine.Ap-a.Ap));
                    if(p.Bound)bound++;
                    else{
                        unsafeCount++;
                        var alt=model.Fallback(target);
                        if(alt!=null&&alt.Bound&&alt.Nominal.Ap<target){
                            rescued++;
                            Console.WriteLine("fallback {0} beta {1:F0} angle {2:F2} Pe {3:F2} Ap {4:F1} band {5:F1}..{6:F1}",
                                name,ballistic,angle,alt.Nominal.Pe,alt.Nominal.Ap,alt.Strong.Ap,alt.Weak.Ap);
                        }
                    }
                    cases++;
                    f.WriteLine(string.Join(",",new object[]{name,ballistic,excess,angle,target,a.Pe,a.Minimum,a.Ap,
                        p.Weak.Outcome,p.Strong.Outcome,a.Q,a.G,a.HeatIndex,p.Vacuum,a.Lift}));
                    if(i==1)Console.WriteLine("{0} pe {1:F1} min {2:F1} g {3:F2} peakQ {4:F2} kPa vacuum {5:F1} raise {6:F1} weak {7} strong {8}",
                        name,a.Pe,a.Minimum,a.G,a.Q,p.Vacuum,a.Lift,p.Weak.Outcome,p.Strong.Outcome);
                }
            }
        }
        Console.WriteLine("cases {0} bound +/-10% {1} sensitive {2} max target error {3:F3} m step change {4:F3} m",cases,bound,unsafeCount,error,change);
        Console.WriteLine("lower-bound alternatives {0}/{1}",rescued,unsafeCount);
        Check(rescued==unsafeCount&&cases==60&&bound>0&&unsafeCount>0&&error<5&&change<150,"regression");
    }
}
