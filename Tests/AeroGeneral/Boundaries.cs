using System;
using System.IO;
using System.Linq;
using QingLan.Transfers;

partial class GeneralChecks {
    static Case Example(string body,string ship,string type="bound",double tilt=12){
        var b=Read("bodies").Single(x=>x[0]==body);
        b[4]=tilt.ToString(System.Globalization.CultureInfo.InvariantCulture);
        var scenario=Read("missions").First(x=>x[0]==(type=="circle"?"bound":type));
        scenario[0]=type;
        return Make(b,Vehicle(Read("vehicles").Single(x=>x[0]==ship)),scenario);
    }
    static void Require(bool ok,string diagnostic){
        if(!ok)throw new Exception(diagnostic);
    }
    static BrakePath Trial(Case c,double f=.14,double later=0){
        return c.Solver().Evaluate(0,f,0,0,1,false,c.L.MaxPasses,true,later);
    }
    static void History(TextWriter w){
        const string src="Records/AeroCapture/Research/";
        if(!File.Exists(src+"measured.csv")){w.WriteLine("SKIP local J5Live history absent");return;}
        var c=Example("Jool","Inflatable","arrival");
        var b=c.Body;
        var z=File.ReadAllLines(src+"state.txt").Select(N).ToArray();
        var x=new State(new V3(z[0],z[1],z[2]),new V3(z[3],z[4],z[5]));
        var model=new EntryMath(b.Radius,b.Mu,b.Top,b.Soi,b.Spin,b.Density,c.Ship.Engine.Mass*1000,x,250000,
            (h,v,d)=>c.Ship.Area);
        var coarse=new EntryMath(b.Radius,b.Mu,b.Top,b.Soi,b.Spin,File.ReadAllLines(Dir+"coarse.txt").Select(N).ToArray(),
            c.Ship.Engine.Mass*1000,x,250000,(h,v,d)=>c.Ship.Area).Predict(166476.313);
        w.WriteLine("J5Live coarse outcome={0} min_m={1:F2} q_kPa={2:F4}",coarse.Outcome,coarse.Minimum,coarse.Q);
        var run=model.Predict(166476.313);
        w.WriteLine("J5Live fixed area outcome={0} min_m={1:F2} q_kPa={2:F4} Ap_m={3:F1}",run.Outcome,run.Minimum,run.Q,run.Ap);
        var profile=new EntryMath(b.Radius,b.Mu,b.Top,b.Soi,b.Spin,b.Density,c.Ship.Engine.Mass*1000,x,250000,c.Ship.CdA);
        run=profile.Predict(166476.313);
        w.WriteLine("J5Live profile outcome={0} min_m={1:F2} q_kPa={2:F4} Ap_m={3:F1}",run.Outcome,run.Minimum,run.Q,run.Ap);
        var data=File.ReadLines(src+"measured.csv").Skip(1).Select(s=>s.Split(',')).Where(s=>s[19]=="1").ToArray();
        foreach(bool stress in new[]{false,true}){
            var track=new HeatTrack(c.Ship,c.L,stress);
            for(int i=1;i<data.Length;i++){
                var a=data[i-1];var d=data[i];
                double dt=N(d[0])-N(a[0]);
                Require(dt>0&&dt<5,"telemetry gap");
                int n=(int)Math.Ceiling(dt/.2);
                for(int j=0;j<n;j++){
                    double u=(j+.5)/n;
                    double v=N(a[7])*(1-u)+N(d[7])*u,q=N(a[11])*(1-u)+N(d[11])*u;
                    track.Air(2000*q/(v*v),v,dt/n);
                }
            }
            w.WriteLine("J5Live replay samples={0} stress={1} shield_K={2:F2} rtg_K={3:F2} maxRatio={4:F4}",
                data.Length,stress,track.Parts[0].PeakSkin,track.Parts.First(p=>p.Part.Id=="rtg-1").PeakSkin,track.Worst().Ratio);
            if(stress)Require(track.Worst().Ratio>c.L.Temperature,"missed historical thermal stop");
        }
    }
    static void Boundaries(){
        using(var w=File.CreateText(folder+"boundaries.log")){
            w.AutoFlush=true;
            History(w);
            var c=Example("Duna","Scout");
            var result=c.Solver().Solve();
            Require(result.Minimum!=null&&result.Minimum.N>1,"need multiple passes");
            w.WriteLine("Duna Scout with 45% savings: "+result.Minimum.N);
            c.L.MaxPasses=result.Minimum.N-1;
            Require(c.Solver().Solve().Minimum==null,"pass cap");
            c.L.SavingFraction=0;
            Require(c.Solver().Solve().Minimum.N==1,"relaxed mission cost");
            w.WriteLine("PASS lower cap rejects; 0% minimum saving permits one pass");
            c=Example("Duna","Stack","circle",155);
            c.L.Ap+=10000;c.L.SavingFraction=.1;
            var er=c.Solver().Solve();
            w.WriteLine("circle: "+string.Join(" ",er.Reject.Keys.ToArray()));
            var ellipse=er.Minimum;
            Require(ellipse!=null,"retrograde circle to ellipse");
            var e=ellipse.Nominal.Legs.Last();
            w.WriteLine("PASS retro 155 circle -> ellipse N={0} Pe={1:F1} Ap={2:F1} inclination={3:F3}",ellipse.N,e.FinalPe,e.FinalAp,e.Inclination);
            c=Example("Jool","Inflatable","arrival");
            c.L.CaptureAps=new double[0];
            var direct=c.Solver().Solve();
            Require(direct.Minimum==null&&direct.Failures.Any(p=>p.Reason=="thermal"&&p.Legs.Count==1),"first-pass thermal");
            w.WriteLine("PASS hyperbolic Jool direct thermal stop, no extra pass on failed entry");
            c=Example("Duna","Scout");
            c.Ship.Engine.Mass=c.Ship.Dry+.0001;
            var fuel=Trial(c);
            w.WriteLine("low fuel: "+fuel.Reason);
            Require(fuel.Reason=="fuel","propellant limit");
            c=Example("Duna","Scout");
            c.Ship.Parts[0].Exposure=.1;
            bool rejected=false;
            try{c.Solver();}catch(ArgumentException){rejected=true;}
            Require(rejected,"no fictitious unshielded shadow");
            w.WriteLine("PASS invalid unshielded geometry");
            foreach(string key in new[]{"speed","pass-time","air-budget","arrival-time","dv-budget","thermal"}){
                c=Example("Duna","Scout");
                if(key=="speed")c.L.Speed=600;
                if(key=="pass-time")c.L.AirSeconds=10;
                if(key=="air-budget")c.L.TotalAir=10;
                if(key=="arrival-time")c.L.Duration=50;
                if(key=="dv-budget")c.L.Budget=0;
                if(key=="thermal")c.Ship.Parts[1].Initial=1600;
                var p=Trial(c);
                w.WriteLine("{0} -> {1}",key,p.Reason);
                Require(!p.Passed&&p.Reason==key,key);
            }
            c=Example("Duna","Scout");
            var cell=c.Ship.Parts[0];
            cell.Conductance=.5;cell.Emissivity=.025;
            c.L.MaxExitAp=c.L.Pe+1000;
            var hot=Trial(c,.45,.45);
            w.WriteLine("insulated probe stress peaks: "+string.Join(" ",hot.Legs.Select(a=>a.Stress.ToString("F4")).ToArray())+" end="+hot.Reason);
            Require(hot.Legs.Count>=2&&hot.Reason=="thermal"&&hot.Legs.First().Stress<c.L.Temperature,"residual heat");
            var cold=new HeatTrack(c.Ship,c.L,true);
            var carried=new HeatTrack(c.Ship,c.L,true);
            for(int i=0;i<2;i++){
                foreach(var p in carried.Parts)p.ResetPeak();
                for(int j=0;j<500;j++){
                    carried.Air(.0004,1000,.2);
                    if(i==0)cold.Air(.0004,1000,.2);
                }
                if(i==0)carried.Cool(1800);
            }
            w.WriteLine("two equal pulses, isolated={0:F4} repeated={1:F4}",cold.Worst().Ratio,carried.Worst().Ratio);
            Require(carried.Worst().Ratio>cold.Worst().Ratio,"no residual heat");
            w.WriteLine("PASS boundaries");
        }
    }
}
