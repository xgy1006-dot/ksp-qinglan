using System;
using System.Collections.Generic;

namespace QingLan.Transfers
{
    internal sealed class AtmosphereTable {
        internal string Name=null;
        internal double Radius=0,Mu=0,Top=0,Soi=0,Outer=0;
        internal double[] Density=null;
        internal V3 Spin=new V3();
    }
    internal sealed class BrakeLimits {
        internal double Pe=0,Ap=0,MinExitPe=0,MinExitAp=0,MinHeight=2000,MaxExitAp=double.PositiveInfinity;
        internal double Q=70,G=8,Temperature=.78,Speed=12000,AirSeconds=1000,TotalAir=3600;
        internal double Duration=3000000,Budget=double.PositiveInfinity,SavingFraction=0,MinSaving=0;
        internal double Drag=.30,PeError=10,SpeedError=1,Step=.2;
        internal double HeatFactor=1.30,CapacityFactor=.85,LimitFactor=.95,Heating=.0011,Background=230;
        internal int MaxPasses=8;
        internal double[] Offsets={0,.035,.08,.14,.22,.32,.45,.60,.72,.84};
        internal double[] LaterOffsets={0,.035,.08,.14,.22,.32};
        internal double[] CaptureAps=new double[0];
        internal bool Direct=true;
    }
    internal sealed class BrakeLeg {
        internal int N;
        internal double Aim,Pe,Ap,Minimum,Q,G,V,Seconds,Energy,EnergyIn,Ecc,Inclination,AirTotal,Heat,Stress;
        internal double Elapsed,Spent,Trim,Total,Finish,Remaining,FinalPe,FinalAp,Coast,CorePeak,SkinPeak;
        internal string Critical,Reason;
        internal PartHeat[] Components;
        internal double Risk,PostHeat;
    }
    internal sealed class BrakePath {
        internal string Test,Reason;
        internal readonly List<BrakeLeg> Legs=new List<BrakeLeg>();
        internal double CaptureAp,Offset,Later;
        internal double Vacuum,PreDV,Heat,Air,Risk,Q,G,V,Seconds,Spent,Saving,Remaining;
        internal bool Passed;
    }
    internal sealed class BrakeOption {
        internal string Mode;
        internal double CaptureAp,Offset,Later;
        internal int N;
        internal readonly List<BrakePath> Paths=new List<BrakePath>();
        internal double Risk,Heat,WorstDV,WorstAir,WorstSeconds,WorstQ,WorstG,Speed;
        internal double LeastSaving=double.PositiveInfinity,Remaining=double.PositiveInfinity;
        internal BrakePath Nominal {get{return Paths[0];}}
    }
    internal sealed class BrakeResult {
        internal readonly Dictionary<int,BrakeOption> ByCount=new Dictionary<int,BrakeOption>();
        internal readonly Dictionary<string,int> Reject=new Dictionary<string,int>();
        internal readonly List<BrakePath> Failures=new List<BrakePath>();
        internal BrakeOption Minimum,Conservative;
        internal string Extra;
        internal double Vacuum=double.NaN;
    }
    internal sealed partial class AeroFeasibility {
        readonly AtmosphereTable b;
        readonly BrakeVehicle v;
        readonly BrakeLimits l;
        readonly State initial;
        readonly bool hyper;
        readonly double r,mu,edge;
        sealed class Invalid:Exception {internal Invalid(string reason):base(reason){}}
        static void Need(bool ok,string reason){if(!ok)throw new Invalid(reason);}
        struct Track {
            internal State X;
            internal double Time,DV;
            internal Power Power;
        }
        internal AeroFeasibility(AtmosphereTable body,BrakeVehicle ship,State start,BrakeLimits limits){
            b=body;v=ship;l=limits;r=b.Radius;mu=b.Mu;edge=Math.Min(b.Outer,b.Soi);
            v.Validate();initial=start;
            if(l.Offsets.Length==0||(!l.Direct&&start.V.Dot(start.V)>2*mu/start.R.Len&&l.CaptureAps.Length==0))throw new ArgumentException("empty search");
            foreach(double d in b.Density)if(!(d>=0&&TransferMath.Valid(d)))throw new ArgumentException("density");
            foreach(double[] row in new[]{l.Offsets,l.LaterOffsets})foreach(double a in row)
                if(!(a>=0&&a<1))throw new ArgumentException("altitude policy");
            var orbit=new CoastArc(start,mu);
            hyper=orbit.Energy>0;
            if(!(mu>0&&r>0&&b.Top>0&&b.Density.Length>=3&&l.Pe>=b.Top+10000&&l.Ap>=l.Pe&&
                l.Ap+r<edge&&start.R.Len>r+b.Top&&start.R.Len<=b.Soi*1.00001&&
                (hyper?start.R.Dot(start.V)<0:orbit.Energy<0&&orbit.Peri>r+b.Top)&&
                l.Drag>=0&&l.Drag<1&&l.PeError>=0&&l.SpeedError>=0&&l.Step>0&&l.Step<=1&&
                l.MinHeight>0&&l.MinHeight<b.Top&&l.SavingFraction>=0&&l.SavingFraction<1&&l.MinSaving>=0&&l.Budget>=0&&
                l.Temperature>0&&l.Temperature<1&&l.G>0&&l.Q>0&&l.Speed>0&&l.MaxPasses>=1&&
                l.AirSeconds>0&&l.TotalAir>0&&l.Duration>0&&l.HeatFactor>=1&&l.Heating>0&&
                l.CapacityFactor>0&&l.CapacityFactor<=1&&l.LimitFactor>0&&l.LimitFactor<=1&&l.Background>0))
                throw new ArgumentException("invalid mission or thermal envelope");
        }
        EntryMath Model(State origin){
            return new EntryMath(r,mu,b.Top,b.Soi,b.Spin,b.Density,v.Engine.Mass*1000,origin,l.Pe,
                v.CdA??((h,u,d)=>v.Area),!hyper);
        }
        Track Begin(double speed){
            var x=new State(initial.R,initial.V+initial.V.Unit*speed);
            var c=new CoastArc(x,mu);
            Need((hyper?c.Energy>0&&c.Time< -180:c.Energy<0&&c.Peri>r+b.Top&&-2*mu/c.Energy-c.Peri<edge),"initial-orbit");
            return new Track{X=x,Power=v.Engine};
        }
        // Each impulse is only a targeting condition. Propagate the actual finite arc,
        // including mass loss, then use its resulting osculating orbit.
        void Burn(ref Track tr,double dt,V3 dv){
            Need(dt>=0&&TransferMath.Valid(dv.Len+dt),"burn-time");
            if(dv.Len<1e-7){tr.X=new CoastArc(tr.X,mu).At(dt);tr.Time+=dt;return;}
            var before=new CoastArc(tr.X,mu);
            State at=before.At(dt);
            var after=new CoastArc(new State(at.R,at.V+dv),mu);
            var p=tr.Power;
            var burn=FiniteBurn.Solve(dt,dv,p,mu,t=>before.At(t),t=>after.At(t-dt));
            Need(burn.Start>10,"burn-lead");
            var start=before.At(burn.Start);
            Need(start.R.Len>r+b.Top,"burn-in-air");
            for(int k=1;k<=6;k++){
                var y=FiniteBurn.Integrate(start,mu,p,burn.Impulse.Unit,burn.Duration*k/6,k==6?128:24);
                Need(y.R.Len>r+b.Top,"burn-in-air");
                if(k==6)tr.X=y;
            }
            tr.DV+=burn.Impulse.Len;tr.Time+=burn.Start+burn.Duration;
            tr.Power.Mass-=p.Thrust*burn.Duration/p.Ve;
        }
        double ToAp(CoastArc c){
            double dt=c.Period*.5-c.Time;
            if(dt<60&&c.Peri>r+b.Top)dt+=c.Period;
            return dt;
        }
        void Apsis(ref Track tr,bool atAp,double opposite){
            var c=new CoastArc(tr.X,mu);
            double dt=atAp?ToAp(c):c.Energy>0?-c.Time:(c.Period-c.Time)%c.Period;
            if(!atAp&&c.Energy<0&&dt<30)dt+=c.Period;
            Burn(ref tr,dt,EntryMath.AtApsis(c.At(dt),mu,r+opposite));
        }
        void Finish(ref Track tr){
            Apsis(ref tr,true,l.Pe);
            var c=new CoastArc(tr.X,mu);
            Need(c.Energy<0&&c.Peri>r+b.Top&&-2*mu/c.Energy-c.Peri<edge,"lift");
            Apsis(ref tr,false,l.Ap);
            CheckGoal(tr);
        }
        void CheckGoal(Track tr){
            var c=new CoastArc(tr.X,mu);
            Need(c.Energy<0&&Math.Abs(c.Peri-r-l.Pe)<900&&Math.Abs(-2*mu/c.Energy-c.Peri-r-l.Ap)<900,"target-error");
        }
        double Vacuum(Track tr){
            if(hyper){
                var model=Model(new CoastArc(tr.X,mu).At(75));
                Burn(ref tr,75,model.Aim(l.Pe));
                Apsis(ref tr,false,l.Ap);CheckGoal(tr);
            }else Finish(ref tr);
            return tr.DV;
        }
        // Deepest corridor in the high-drag design case, then reserve a fraction
        // of the remaining altitude. The selected fraction is fixed before flight.
        double Target(EntryMath m,bool first,State ap,double mass,double fraction){
            double lo=l.MinHeight,hi=b.Top;
            double scale=(1+l.Drag)*v.Engine.Mass/mass;
            for(int j=0;j<14;j++){
                double pe=(lo+hi)*.5;
                var y=first?m.Predict(pe,scale,1):m.FromApoapsis(ap,pe,scale,1,1);
                bool shallow=y.Outcome==EntryOutcome.Escape||y.Outcome==EntryOutcome.BeyondSOI||
                    (y.Outcome==EntryOutcome.Captured&&y.Ap>=Math.Max(l.MinExitAp,l.Pe+3000)&&
                     new CoastArc(y.Exit,mu).Peri-r>=l.MinExitPe&&y.Minimum>=l.MinHeight&&y.Q<=l.Q&&y.G<=l.G);
                if(shallow)hi=pe;else lo=pe;
            }
            double aim=hi+(b.Top-hi)*fraction+l.PeError+Math.Max(30,b.Top*.0004);
            Need(aim+l.PeError<b.Top,"no-corridor");
            return aim;
        }
        internal BrakePath Evaluate(double pre,double offset,double speed,double aimError,double drag,bool alternate,int cap,bool details,double later=-1){
            if(later<0)later=offset;
            var path=new BrakePath{CaptureAp=pre,Offset=offset,Later=later,Test=string.Format("v{0}_pe{1}_d{2}{3}",speed,aimError,drag,alternate?"swap":"")};
            try{
                var tr=Begin(speed);
                try{path.Vacuum=Vacuum(tr);}
                catch(ArgumentException){throw new Invalid("reference-thrust");}
                catch(Invalid){throw new Invalid("reference-orbit");}
                double allowed=Math.Min(l.Budget,path.Vacuum-Math.Max(l.MinSaving,path.Vacuum*l.SavingFraction));
                var m=Model(hyper?new CoastArc(tr.X,mu).At(75):tr.X);
                if(hyper&&pre>0){
                    Need(pre>l.Ap&&r+pre<edge,"capture-bound");
                    Burn(ref tr,75,m.Aim(l.Pe));
                    Apsis(ref tr,false,pre);
                    var captured=new CoastArc(tr.X,mu);
                    Need(captured.Energy<0&&captured.Peri>r+b.Top+1000&&-2*mu/captured.Energy-captured.Peri<edge,"capture-failed");
                    path.PreDV=tr.DV;
                }
                var nominal=new HeatTrack(v,l,false);var stress=new HeatTrack(v,l,true);
                double prev=0;
                for(int n=1;n<=cap;n++){
                    Need(tr.Power.Mass>v.Dry,"fuel");Need(tr.DV<=allowed,"dv-budget");
                    bool first=hyper&&n==1&&pre==0;
                    var arc=new CoastArc(tr.X,mu);
                    var ap=first?new State():arc.At(ToAp(arc));
                    double aim=Target(m,first,ap,tr.Power.Mass,n==1?offset:later);
                    double pe=aim+aimError;
                    if(first)Burn(ref tr,75,m.Aim(pe));
                    else Apsis(ref tr,true,pe);
                    Need(tr.Power.Mass>v.Dry,"fuel");
                    arc=new CoastArc(tr.X,mu);
                    Need(Math.Abs(arc.Peri-r-pe)<25,"targeting");
                    double wait=(first?0:arc.Period)-arc.Time-arc.AtRadius(r+b.Top);
                    if(!first&&wait>=arc.Period)wait-=arc.Period;
                    Need(wait>15&&tr.Time+wait<l.Duration,"arrival-time");
                    double coast=tr.Time+wait-prev;
                    if(n>1){
                        foreach(var p in nominal.Parts)p.ResetPeak();
                        foreach(var p in stress.Parts)p.ResetPeak();
                        nominal.Cool(coast);stress.Cool(coast);
                        foreach(var p in stress.Parts){p.StartSkin=p.Skin;p.StartCore=p.Core;}
                    }
                    var leg=new BrakeLeg{Aim=aim,N=n,Coast=coast,EnergyIn=arc.Energy*.5,Spent=tr.DV};
                    path.Legs.Add(leg);
                    double k=alternate&&n%2==0?2-drag:drag;
                    var air=m.IntegrateAir(arc.At(wait),arc.Peri-r,k*v.Engine.Mass/tr.Power.Mass,l.Step,
                        (d,u,h)=>{nominal.Air(d,u,h);stress.Air(d,u,h);});
                    leg.Minimum=air.Minimum;leg.G=air.G;leg.Q=air.Q;leg.V=air.PeakSpeed;leg.Seconds=air.Duration;
                    tr.Time+=wait+air.Duration;prev=tr.Time;leg.Elapsed=prev;
                    leg.AirTotal=path.Air+=air.Duration;
                    var critical=stress.Worst();leg.Heat=nominal.Worst().Ratio;leg.Stress=critical.Ratio;
                    leg.Critical=critical.Part.Id;leg.SkinPeak=critical.PeakSkin;leg.CorePeak=critical.PeakCore;
                    if(details)leg.Components=Array.ConvertAll(stress.Parts,p=>p.Copy());
                    leg.Risk=Math.Max(Math.Max(leg.Heat,leg.Stress)/l.Temperature,Math.Max(air.Q/l.Q,air.G/l.G));
                    path.Heat=Math.Max(path.Heat,Math.Max(leg.Heat,leg.Stress));path.Risk=Math.Max(path.Risk,leg.Risk);
                    path.Q=Math.Max(path.Q,air.Q);path.G=Math.Max(path.G,air.G);path.V=Math.Max(path.V,leg.V);
                    if(air.Ap>0||air.Outcome==EntryOutcome.Escape){
                        var output=new CoastArc(air.Exit,mu);
                        leg.Energy=output.Energy*.5;leg.Pe=output.Peri-r;leg.Ap=air.Ap;
                        leg.Ecc=1+output.Energy*output.Peri/mu;
                        var pole=air.Exit.R.Cross(air.Exit.V).Unit;
                        leg.Inclination=Math.Acos(Math.Max(-1,Math.Min(1,pole.Z)))*180/Math.PI;
                    }
                    Need(air.Outcome==EntryOutcome.Captured,air.Outcome==EntryOutcome.NoExit?
                        (air.Ap>0?"low-ap":"impact-or-no-exit"):air.Outcome.ToString());
                    Need(leg.Ap+r<edge&&leg.Pe>=l.MinExitPe&&leg.Ap>=l.MinExitAp&&leg.Minimum>=l.MinHeight,"exit-orbit");
                    Need(leg.V<=l.Speed,"speed");Need(leg.Q<=l.Q,"q");Need(leg.G<=l.G,"g");
                    Need(path.Heat<=l.Temperature,"thermal");Need(leg.Seconds<=l.AirSeconds,"pass-time");
                    Need(path.Air<=l.TotalAir,"air-budget");Need(tr.Time<=l.Duration,"mission-time");
                    tr.X=air.Exit;
                    var closed=tr;
                    // Every finalisation attempt is a copy. A rejected trim must not
                    // remove propellant or advance the next actual approach.
                    try{
                        Finish(ref closed);
                        var final=new CoastArc(closed.X,mu);
                        leg.Trim=closed.DV-tr.DV;leg.Total=closed.DV;leg.Finish=closed.Time;
                        leg.FinalPe=final.Peri-r;leg.FinalAp=-2*mu/final.Energy-final.Peri-r;
                        leg.Remaining=closed.Power.Mass-v.Dry;
                        path.Reason=leg.Ap>l.MaxExitAp?"end-ap":closed.Power.Mass<v.Dry?"fuel":
                            closed.DV>allowed?"dv-budget":closed.Time>l.Duration?"mission-time":null;
                        if(path.Reason==null){
                            nominal.Cool(closed.Time-tr.Time);stress.Cool(closed.Time-tr.Time);
                            leg.PostHeat=Math.Max(nominal.Worst().Ratio,stress.Worst().Ratio);
                            path.Heat=Math.Max(path.Heat,leg.PostHeat);
                            path.Risk=Math.Max(path.Risk,path.Heat/l.Temperature);
                            if(leg.PostHeat>l.Temperature){path.Reason="trim-thermal";return path;}
                            path.Passed=true;path.Seconds=closed.Time;path.Spent=closed.DV;path.Saving=path.Vacuum-closed.DV;
                            path.Remaining=leg.Remaining;return path;
                        }
                    }catch(Invalid ex){path.Reason=ex.Message;}
                    catch(ArgumentException){path.Reason="trim-thrust";}
                    leg.Reason=path.Reason;
                    if(leg.Ap<l.Pe+3000)break;
                    if(alternate)aimError=-aimError;
                }
            }catch(Invalid e){path.Reason=e.Message;}
            catch(ArgumentException){path.Reason="finite-burn";}
            catch(InvalidOperationException){path.Reason="solve";}
            return path;
        }
    }
}
