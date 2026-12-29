using System;
using QingLan;

class Checks
{
    static void Check(bool result,string name)
    {
        if(!result) throw new Exception(name);
        Console.WriteLine("PASS  "+name);
    }

    static void Reject(Sample x,double dt)
    {
        try { new Guidance(x,true).Step(x,dt); }
        catch (ArgumentException) {return;}
        throw new Exception("Did not reject bad input");
    }

    static void Main()
    {
        Sample x=new Sample{Alt=250,Agl=180,Speed=155,Pitch=2,Alpha=2,Heading=359,Q=13};
        var ap=new Guidance(x,true);
        ap.Step(x,.02);
        Check(ap.TargetHeading==359 && ap.TargetAlt==250 && ap.PitchOut==0 && ap.RollOut==0,"capture and equilibrium");
        ap.TargetHeading=1;
        ap.Step(x,.02);
        Check(ap.RollOut>0 && Guidance.Delta(1-359)==2,"359 -> 001 via right");
        x.Heading=1;
        ap=new Guidance(x,true);
        ap.TargetHeading=359;
        ap.Step(x,.02);
        Check(ap.RollOut<0 && Guidance.Delta(359-1)==-2,"001 -> 359 via left");
        x.Bank=20;
        ap=new Guidance(x,false);
        ap.TargetHeading=90;
        ap.TargetAlt+=100;
        ap.Step(x,.02);
        Check(ap.RollOut<0 && ap.DesiredBank==0 && ap.PitchOut>0,"level bank and climb");
        ap=new Guidance(x,false);
        ap.TargetAlt-=100;
        ap.Step(x,.02);
        Check(ap.PitchOut<0,"descend");
        x.Alpha=11;
        ap=new Guidance(x,true);
        ap.TargetAlt+=1000;
        ap.Step(x,.02);
        Check(ap.PitchOut<0,"reduce high alpha");
        Check(!Guidance.Manual(.01f,0,0) && Guidance.Manual(-.06f,0,0) &&
            Guidance.Manual(0,.1f,0) && Guidance.Manual(0,0,-.3f),"three manual axes and dead zone");
        Reject(x,.2);
        Reject(x,0);
        x.Speed=0;
        Reject(x,.02);
        x.Speed=130;
        x.Climb=200;
        Reject(x,.02);
        x.Climb=0;
        x.Bank=double.NaN;
        Reject(x,.02);
        x.Bank=0;
        x.Alt=double.PositiveInfinity;
        Reject(x,.02);
        Console.WriteLine("PASS  reject invalid samples and time steps");
        x.Alt=350;
        ap=new Guidance(x,true);
        Random rand=new Random(72);
        for (int i=0;i<50000;i++)
        {
            var lastP=ap.PitchOut;
            var lastR=ap.RollOut;
            x.Bank=100*rand.NextDouble()-50;
            x.Pitch=60*rand.NextDouble()-30;
            x.Climb=90*rand.NextDouble()-45;
            x.Heading=360*rand.NextDouble();
            x.Alpha=24*rand.NextDouble()-12;
            ap.TargetAlt=rand.Next(100,3000);
            double dt=.01+.03*rand.NextDouble();
            ap.Step(x,dt);
            const double eps=1e-8;
            if(!(Math.Abs(ap.PitchOut)<=.70+eps && Math.Abs(ap.RollOut)<=.70+eps &&
                 Math.Abs(ap.PitchOut-lastP)<=2.8*dt+eps && Math.Abs(ap.RollOut-lastR)<=3.5*dt+eps &&
                 Math.Abs(ap.DesiredBank)<=24+eps && Math.Abs(ap.DesiredClimb)<=35+eps))
                throw new Exception("output bound");
        }
        Console.WriteLine("PASS  50000 randomized output and slew bounds");
    }
}
