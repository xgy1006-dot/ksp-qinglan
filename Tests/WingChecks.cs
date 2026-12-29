using System;
using QingLan;
class WingChecks
{
    const double Deg=180/Math.PI;
    static void Check(bool ok,string why){if(!ok)throw new Exception(why);}
    static double D(Random r,double a,double b){return a+(b-a)*r.NextDouble();}
    static void Main()
    {
        System.Threading.Thread.CurrentThread.CurrentCulture=System.Globalization.CultureInfo.InvariantCulture;
        var leaves=new WingLeaf[4];
        for(int i=0;i<4;i++)leaves[i]=new WingLeaf{X=i<2?-7.528:7.528,Y=-2.68,Z=(i%2)*.122,Type="airliner",Invert=i%2==1};
        Check(WingControl.Matched(leaves),"geometry");
        leaves[1].X=6;Check(!WingControl.Matched(leaves),"wrong side");leaves[1].X=-7.528;
        leaves[1].Type="other";Check(!WingControl.Matched(leaves),"different leaf");
        leaves[1].Type="airliner";leaves[1].Z=1;Check(!WingControl.Matched(leaves),"unpaired");
        var test=new WingControl();
        Check(test.Step(1,0,21,.02)&&test.Right==3&&test.Left==0,"sign");
        Check(!test.Step(double.NaN,0,22,.02)&&test.Right==0,"invalid");
        Check(!test.Step(0,0,0,.02)&&!test.Step(0,0,22,1),"guard");
        foreach(int scenario in new[]{0,1,2})Run(scenario);
        Check(errors==0,"wing trials");
    }
    static int errors;
    static void Run(int scenario)
    {
        var rng=new Random(3567+scenario);
        int passed=0;
        double maxSlip=0,maxResidual=0,maxTurn=0,maxBank=0,peak=0;
        for(int i=0;i<240;i++){
            int sign=(i%2==0?1:-1);
            double q=D(rng,10,39),dt=new[]{.01,.02,.04}[i%3],tau=D(rng,.065,.16);
            var x=new Sample{Speed=Math.Sqrt(2000*q/1.05),Heading=sign>0?350:10,Alt=550,Agl=480,Pitch=.83,Alpha=.83,Q=q};
            var ap=new Guidance(x,scenario==2,true);
            ap.TargetHeading=Guidance.Wrap(x.Heading+sign*45);
            var m=new WingControl();
            double beta=-.05,w=0,left=0,right=0,roll=0,largest=0,after=0,turn=0,positive=0;
            double gain=.385*D(rng,.76,1.24),stiff=D(rng,-.53,-.15),damp=D(rng,.01,.3);
            double duration=scenario==0?.65:scenario==1?5:0;
            double length=scenario==2?100:duration+14;
            for(int k=0;k*dt<length;k++){
                double time=k*dt;
                m.Step(beta,time<duration?sign:0,q,dt);
                Check(m.Left*m.Right==0&&m.Left<=8&&m.Right<=8,"split authority");
                left+=(m.Left-left)*dt/(dt+tau);right+=(m.Right-right)*dt/(dt+tau);
                ap.Step(x,dt);
                roll+=(ap.RollOut*110-roll)*dt/(dt+.32);
                x.Bank+=roll*dt;
                maxBank=Math.Max(maxBank,Math.Abs(x.Bank));
                double trackRate=9.81*Deg*Math.Tan(x.Bank/Deg)/x.Speed;
                w+=dt*(q/27*(gain*(right*right-left*left)+stiff*(beta+.05))-damp*w-.045*roll);
                x.Heading=Guidance.Wrap(x.Heading+w*dt);
                beta+=(trackRate-w)*dt;
                largest=Math.Max(largest,Math.Abs(beta));positive=Math.Max(positive,-sign*beta);
                if(time>length-3)after=Math.Max(after,Math.Abs(beta));
                peak=Math.Max(peak,Math.Max(m.Left,m.Right));
            }
            if(scenario==2)turn=Math.Abs(Guidance.Delta(ap.TargetHeading-x.Heading));
            maxTurn=Math.Max(maxTurn,turn);
            maxSlip=Math.Max(maxSlip,largest);maxResidual=Math.Max(maxResidual,after);
            if(largest<6&&after<.25&&turn<1&&(scenario==2||positive>.5))passed++;
            else if(errors++<4)Console.WriteLine("fail q {0:F2} lag {1:F3} peak {2:F3} tail {3:F3} turn {4:F3}",q,tau,largest,after,turn);
        }
        Console.WriteLine("{0} {1}/240 peak slip {2:F3} tail slip {3:F3} heading error {4:F3} bank {5:F2} command {6:F2}",
            new[]{"pulse","hold","45 deg turn"}[scenario],passed,maxSlip,maxResidual,maxTurn,maxBank,peak);
    }
}
