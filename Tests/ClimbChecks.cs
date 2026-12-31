using System;
using System.Collections.Generic;
using System.IO;
using System.Globalization;
using System.Linq;
using QingLan.Transfers;

class ClimbChecks
{
    static IEnumerable<string[]> Rows(string name){
        return File.ReadLines("Tests/Climb"+name+".csv").Skip(1).Select(line=>line.Split(','));
    }
    static ClimbModel Read(IEnumerable<string[]> rows){
        var stack=new LaunchStack();
        var air=new ClimbEnvironment();
        var drag=new List<ClimbDrag>();
        foreach(var r in rows){
            var s=new PadStage{Index=int.Parse(r[2]),Start=double.Parse(r[3]),Fuel=double.Parse(r[4]),
                Thrust=double.Parse(r[5]),Isp=double.Parse(r[6]),Sea=double.Parse(r[7]),Motors=new int[int.Parse(r[8])]};
            stack.Stages.Add(s);
            var parts=Rows("Faces").Where(f=>f[0]==r[1]).Take(int.Parse(r[9])).ToArray();
            double scale=double.Parse(r[10]);
            var faces=parts.Select(f=>f.Skip(3).Select((x,i)=>double.Parse(x)*(i%2==0?scale:1)).ToArray()).ToArray();
            drag.Add(ClimbDrag.Stack(faces,parts.Select(f=>int.Parse(f[2])).ToArray(),parts.Select(f=>true).ToArray()));
        }
        stack.CdA=7.833*Math.Pow(stack.Stages[0].Start/302.325,2.0/3);
        return new ClimbModel(stack,drag.ToArray(),air);
    }
    static string Vec(double[] data){return string.Join("/",data.Select(x=>x.ToString("F2")).ToArray());}
    static string Score(ClimbModel m,ClimbPlan p,bool basic=false){
        if(p==null)return "no-plan";
        // Quantify even a route that exceeds the new AoA guard. Flag it in the output.
        double guard=m.Air.MaxIncidence;
        m.Air.MaxIncidence=180;
        var x=m.Fly(p,.1,1,1,0,1,true,basic);
        m.Air.MaxIncidence=guard;
        return x==null?m.Reason:x.Plan.DV.ToString("F2")+(x.PeakAlpha>guard?"*":"");
    }
    static void Check(bool valid,string error){if(!valid)throw new Exception(error);}
    static void Guards(ClimbModel m,ClimbPlan p){
        for(int bits=0;bits<8;bits++){
            string fault=AscentMath.Interlock((bits&1)!=0,(bits&2)!=0?1:0,(bits&4)==0);
            Check((fault==null)==(bits==0),"ascent interlock "+bits);
            if(bits!=0)Check(fault.Contains("packed=")&&fault.Contains("index=")&&fault.Contains("controllable="),"pre-release context");
        }
        Console.Error.WriteLine("PASS ascent interlock 8 combinations");
        var a=m.Air;
        Check(m.Fly(p,.15,1,.5)==null&&m.Reason.Contains("推重比"),"TWR");
        Check(m.Fly(p,.15,1,1,0,.005)==null,"propellant");
        double q=a.MaxQ;a.MaxQ=.5;
        Check(m.Fly(p,.15)==null&&m.Reason=="动压","max q");a.MaxQ=q;
        double g=a.MaxG;a.MaxG=1;
        Check(m.Fly(p,.15)==null&&m.Reason=="过载","accel");a.MaxG=g;
        double alpha=a.MaxIncidence;a.MaxIncidence=.03;
        Check(m.Fly(p,.15)==null&&m.Reason=="攻角","incidence");a.MaxIncidence=alpha;
        double heat=a.MaxFlux;a.MaxFlux=.05;
        Check(m.Fly(p,.15)==null&&m.Reason=="热流代理","heating");a.MaxFlux=heat;
        double speed=a.MaxSpeed;a.MaxSpeed=20;
        Check(m.Fly(p,.15)==null&&m.Reason=="空速","speed");a.MaxSpeed=speed;
        var second=m.Stack.Stages[1];
        double prop=second.Fuel;
        var nominal=m.Fly(p,.1);
        second.Fuel=nominal.Used[1]-.1;
        Check(m.Fly(p,.1)==null&&m.Reason.Contains("圆化"),"insufficient circularization");
        second.Fuel=prop;
        var first=m.Stack.Stages[0];
        int idx=first.Index;first.Index++;
        Check(m.Fly(p,.1)==null&&m.Reason.Contains("整流罩"),"early fairing");
        first.Index=idx;
        double normal=a.NormalSlope;a.NormalSlope=0;
        var noLift=m.Fly(p,.1);
        Check(noLift!=null&&noLift.Normal==0,"no lift");a.NormalSlope=normal;
        var cube=m.Profiles[0];
        Check(cube.Area(1.1,0,100)>cube.Area(.5,0,100)&&
            cube.Area(1.1,.06,100)>cube.Area(1.1,0,100),"Mach and incidence");
        Check(m.Fly(new ClimbPlan{Target=68000},.1)==null,"altitude");
        Console.Error.WriteLine("PASS load, propellant, fairing, no lift, thermal, Mach, speed, TWR, Q, g, alpha and circularization guards");
    }
    static void Main(string[] args){
        System.Threading.Thread.CurrentThread.CurrentCulture=CultureInfo.InvariantCulture;
        int pass=0,fail=0;
        string dir="Records/AscentGeneral";
        Directory.CreateDirectory(dir);
        var trace=new StreamWriter(dir+"/trajectory.csv");
        trace.WriteLine("craft,km,t,stage,h,mass,air,flightPath,pitch,throttle,q,dragAcceleration,g,dV,Pe,Ap");
        Console.WriteLine("craft,km,TWR,dv,grid,classic,drag,gravity,steer,normal,pressure,closure,Q,g,alpha,speed,heat,burn,coast,total,Pe,Ap,ecc,inc,energy,reserve,stageDV,prop,stageEnd,turn,scale,slope,bend,cap,seed,trials,halvings,fineError,worstDv,worstQ,authorized,incLimit");
        foreach(var rows in Rows("Stacks").GroupBy(a=>a[0])){
            if(args.Length>0&&args[0]!=rows.Key)continue;
            var m=Read(rows);
            foreach(int km in new[]{80,100,160}){
                var solver=new ClimbOptimizer(m);
                try{
                    int target=1000*km;
                    ClimbPlan grid=null;
                    try{grid=AscentMath.Optimize(m.Stack,target);}catch(ArgumentException){}
                    var basic=new ClimbPlan{Turn=80,Scale=850,Slope=.005,Target=target};
                    var z=solver.Solve(target);
                    var p=z.Plan;
                    if(rows.Key=="Halo-2"&&km==100)Guards(m,p);
                    Check(solver.Trials>100&&solver.Halvings>0&&p.DV<=solver.SeedDV+4,"search");
                    Check(Math.Abs(z.StageDV.Sum()-p.DV)<1e-5&&Math.Abs(z.Closure)<.05&&z.Energy>0,"conservation");
                    Check(p.Final>0&&z.Reserve>0&&z.Time<1400&&p.PeakQ<=40&&p.PeakG<=3.5,"bounds");
                    for(int k=0;k<=p.Final;k++)Check(z.Used[k]<=m.Stack.Stages[k].Fuel&&z.StageEnd[k]>0,"staging");
                    var fine=m.Fly(p,.05,sample:x=>trace.WriteLine(string.Join(",",new object[]{rows.Key,km,
                        x.Time,x.Stage,x.Altitude,x.Mass,x.Speed,x.Fpa,x.Pitch,x.Throttle,x.Q,x.Drag,x.G,x.DV,x.Pe,x.Ap})));
                    if(fine==null||Math.Abs(fine.Plan.DV-p.DV)>5)throw new ArgumentException("convergence "+m.Reason);
                    double worst=0,q=0;
                    foreach(double d in new[]{.7,1.3})foreach(double thrust in new[]{.98,1.02}){
                        var b=m.Fly(p,.18,d,thrust,(1-thrust)*.1*m.Stack.Stages[0].Start,.998);
                        if(b==null||b.Plan.Final>p.LastAuthorized)throw new ArgumentException("corner");
                        worst=Math.Max(worst,b.Plan.DV);q=Math.Max(q,b.Plan.PeakQ);
                    }
                    Console.WriteLine(string.Join(",",new object[]{rows.Key,km,m.Stack.Stages[0].TWR,p.DV,Score(m,grid),Score(m,basic,true),
                        z.Drag,z.Gravity,z.Steer,z.Normal,z.Pressure,z.Closure,p.PeakQ,p.PeakG,z.PeakAlpha,z.PeakSpeed,z.PeakFlux,z.Burn,
                        z.Time-z.Burn,z.Time,z.Pe,z.Ap,z.Ecc,0,z.Energy,z.Reserve,Vec(z.StageDV),Vec(z.Used),Vec(z.StageEnd),
                        p.Turn,p.Scale,p.Slope,p.Bend,p.QCap,solver.SeedDV,solver.Trials,solver.Halvings,fine.Plan.DV-p.DV,worst,q,p.LastAuthorized+1,p.Incidence}));
                    pass++;
                }catch(ArgumentException ex){fail++;Console.Error.WriteLine(rows.Key+" "+km+" "+ex.Message+" "+m.Reason+" "+solver.Trials);}
            }
        }
        trace.Dispose();
        if(args.Length==0)Check(pass==18,"incomplete matrix");
        Console.Error.WriteLine("pass="+pass+" fail="+fail);
        if(pass==0||fail>0)Environment.ExitCode=1;
    }
}
