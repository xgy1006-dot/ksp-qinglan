using System;
using QingLan.Handbook;

class Checks {
    static int n;
    static void Check(bool yes,string label) {
        if(!yes)throw new Exception(label);
        Console.WriteLine("PASS " + label); n++;
    }
    static void Main(){
        double x,y,t,p;
        MathCore.Hohmann(3.5316e12,680000,720000,out x,out y,out t,out p);
        Check(Math.Abs(x-32.326886)<1e-5 && Math.Abs(y-31.868186)<1e-5,"circular transfer");
        Check(Math.Abs(t-979.064218)<1e-4 && Math.Abs(p*180/Math.PI-7.447673)<1e-5,"time and phase");
        MathCore.Hohmann(3.5316e12,720000,680000,out x,out y,out t,out p);
        Check(x<0 && y<0 && p<0,"inward signs");
        Check(Math.Abs(MathCore.QkPa(1.0549,226.56)-27.072)<.005,"QL-01 sample");
        Check(MathCore.RefineMinimum(u=>9*(u-3),0,8,.0001,out t) && Math.Abs(t-3)<.0001,"straight flyby");
        Check(!MathCore.RefineMinimum(u=>3-u,0,8,.001,out t),"reject maximum");
        Check(!MathCore.RefineMinimum(u=>0,0,8,.001,out t),"reject flat");
        Check(!MathCore.RefineMinimum(u=>u==4?double.NaN:u-4,0,8,.001,out t),"reject invalid");
        Check(!MathCore.RefineMinimum(u=>u,0,8,.001,out t),"endpoint to caller");
        Check(Math.Abs(MathCore.StopMetres(1,.25,.4,1)-3.4)<1e-8,"braking distance");
        bool rejected=false;
        try { MathCore.StopMetres(1,0,.4,1); }catch(ArgumentOutOfRangeException){rejected=true;}
        Check(rejected,"no braking");
        Console.WriteLine(n+" numerical checks passed.");
    }
}
