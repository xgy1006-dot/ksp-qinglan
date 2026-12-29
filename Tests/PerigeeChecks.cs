using System;
using System.IO;
using QingLan.Transfers;

class PerigeeChecks
{
    static NavRecord Fixture(){return NavRecord.Unpack(File.ReadAllText("Records/Perigee/Original.coast").Trim());}
    static void Need(bool ok,string message){if(!ok)throw new Exception(message);}
    static void Run(int count,double thrust,bool synthetic){
        var c=Fixture();var route=c.Route;var h=route.Stops[0];
        double gm=h.Body.Mu,soi=h.Body.Soi,period=TransferMath.Period(gm,h.Radius);
        var power=new Power{Mass=c.Mass,Isp=350,Thrust=thrust};
        if(synthetic){
            var circular=DeparturePlan.Circular(route);
            var hyper=new CoastArc(new State(circular.R,circular.V+circular.V.Unit*1020),gm);
            h.Out=hyper.At(hyper.AtRadius(soi)-hyper.Time);route.First=1020;
        }
        string why;
        var nominal=DeparturePlan.Nominal(route,power,out why);
        Need(nominal!=null,"nominal "+count+" "+why);
        if(!synthetic&&count==2){
            double launch=route.Launch(.4,21549.425,h.Body.Epoch,2*Math.PI/period,true);
            Need(launch+600+route.SplitLead()<route.Depart,"launch window");
            Console.WriteLine("launch margin "+(route.Depart-route.SplitLead()-launch));
        }
        var plan=DeparturePlan.Find(route,power,c.Snapshot,c.UT-route.Depart,
            count==2?c.Wake+45-route.Depart:-60000,false,count==2?(Action<string>)Console.WriteLine:null,out why);
        Need(plan!=null&&plan.Count==count,"count "+count+" "+why);
        Console.WriteLine("N={0} thrust={1} nominal={2} lead={3:F2} actual lead={4:F2}",count,thrust,nominal.Count,nominal.Lead,-plan.Burns[0].Start);
        double paid=0,lastAp=h.Radius;
        var state=new CoastArc(c.Snapshot,gm).At(route.Depart-c.UT+plan.Burns[0].Start);
        for(int i=0;i<count;i++){
            plan.Index=i;
            if(i>0){
                c.Phase="Kick";c.Split=true;c.Pending=plan;c.Mass=power.Mass;
                c.Wake=route.Depart+plan.Burns[i].Start-180;
                c.UT=c.Wake-500;c.Snapshot=new CoastArc(state,gm).At(-680);
                var text=c.Pack();
                plan=NavRecord.Unpack(text).Pending;
                Need(plan.Index==i&&plan.Count==count,"resume");
                try{NavRecord.Unpack(text.Substring(0,text.Length-4));throw new Exception("accepted truncation");}
                catch(EndOfStreamException){}
                state.R+=new V3(15,-7,4);state.V+=new V3(.004,-.001,.002);
            }
            var bad=state;bad.R*=1.3;
            Need(plan.Fit(route,power,bad,paid,out why)==null,"unsafe state");
            var burn=plan.Fit(route,power,state,paid,out why);
            Need(burn!=null,"fit "+count+" "+i+" "+why);
            double arc=burn.Duration*Math.Sqrt(gm/Math.Pow(count==1?state.R.Len:h.Body.Safe,3));
            Need(arc<.65,"arc");
            State end=FiniteBurn.Integrate(state,gm,power,burn.Impulse.Unit,burn.Duration,512);
            var drift=new CoastArc(end,gm);
            Need(drift.Peri>h.Body.Safe,"periapsis");
            power.Mass*=Math.Exp(-burn.Impulse.Len/power.Ve);paid+=burn.Impulse.Len;
            Console.WriteLine("  {0}/{1} t={2:F4} duration={3:F4} dv={4:F6} arc={5:F5} Pe={6:F3}",i+1,count,burn.Start,burn.Duration,burn.Impulse.Len,arc,drift.Peri-600000);
            if(i+1<count){
                double ap=-2*gm/drift.Energy-drift.Peri;
                double coast=plan.Burns[i+1].Start-burn.Start-burn.Duration;
                Need(ap>lastAp&&ap<8000000&&drift.Period<30000&&coast>240&&Math.Abs(coast-drift.Period)<220,"ellipse");
                Console.WriteLine("  Ap={0:F2} period={1:F2} coast={2:F2}",ap-600000,drift.Period,coast);
                lastAp=ap;state=drift.At(coast);
            }else{
                Need(drift.Energy>0&&paid<route.First+100,"energy or cost");
                var escape=drift.At(drift.AtRadius(soi)-drift.Time);
                double error=(escape.V-h.Out.V).Len;
                Console.WriteLine("PASS N={0} total={1:F6} SOI velocity={2:E4} m/s position={3:F3} m",count,paid,error,(escape.R-h.Out.R).Len);
                Need(error<.0001,"SOI");
            }
        }
    }
    static void Main(){
        Run(1,500,false);Run(2,250,false);Run(3,110,true);Run(4,68,true);
        var c=Fixture();c.Phase="Second";c.Second=c.Route.Depart-50;c.Impulse=new V3(1100,0,0);
        var old=NavRecord.Unpack(c.Pack());Need(old.Pending.Count==2&&old.Pending.Index==1&&old.Pending.Burns[1].Start==-50,"old second");
        var power=new Power{Mass=48.13,Isp=350,Thrust=250};string reason;
        Need(DeparturePlan.Find(c.Route,power,c.Snapshot,c.UT-c.Route.Depart,-40,false,null,out reason)==null&&reason.Contains("更早"),"late");
        power.Thrust=20;
        Need(DeparturePlan.Find(c.Route,power,c.Snapshot,c.UT-c.Route.Depart,-90000,false,null,out reason)==null,"overlimit");
        Console.WriteLine("PASS legacy, late, thrust limit, unsafe measured states and coast resumes");
    }
}