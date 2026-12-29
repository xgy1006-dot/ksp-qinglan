using System;

namespace QingLan.Transfers
{
    internal sealed partial class Search
    {
        // Solve the eccentricity-vector relation for the transverse departure speed
        // given an outgoing hyperbolic asymptote. Reject unsafe inbound arcs.
        bool Injection(State parking,V3 excess,out V3 vin)
        {
            vin=new V3();
            double mu=Home.gravParameter,r=parking.R.Len,u=excess.Len;
            V3 x=parking.R.Unit,d=excess.Unit;
            double c=x.Dot(d),sn=x.Cross(d).Len;
            if(!(sn>1e-7 && u>1))return false;
            V3 y=(d-x*c)/sn;
            double vt=.5*(u*sn+Math.Sqrt(u*u*sn*sn+4*mu/r*(1-c)));
            double h=r*vt,vr=u*c+mu*sn/h;
            double rp=h*h/(mu+Math.Sqrt(mu*mu+u*u*h*h));
            if((vr<0?rp:r)<SafeRadius(Home))return false;
            vin=x*vr+y*vt;
            return TransferMath.Valid(vin.Len);
        }
        internal Plan Eject(Plan windowPlan,double fixedUT=0)
        {
            windowPlan.Refresh();
            double period=Source.orbit.period,step=period/64;
            V3 excess=windowPlan.Burn,vin=new V3();
            double centre=Math.Max(start,windowPlan.Depart-.5*period);
            double ut=0,bestCost=double.MaxValue;
            if(fixedUT>0)ut=fixedUT;
            for(int pass=0;pass<3 && fixedUT==0;pass++){
                int count=pass==0?64:12;
                for(int i=0;i<=count;i++){
                    double t=centre+i*step;
                    if(t<start||!Covers(Source.orbit,t))continue;
                    State a=At(Source.orbit,t);
                    if(!Injection(a,excess,out vin))continue;
                    double cost=(vin-a.V).Len;
                    if(cost<bestCost){bestCost=cost;ut=t;}
                }
                if(bestCost==double.MaxValue)return null;
                centre=ut-step;step/=6;
            }
            State parking=At(Source.orbit,ut);
            double end=windowPlan.FlightEnd;
            V3 aim=windowPlan.Goal.R;
            Orbit local=new Orbit();
            // Match both position and velocity at the finite SOI, re-aiming at
            // the capture periapsis once the heliocentric leg has converged.
            for(int i=0;i<42;i++){
                if(!Injection(parking,excess,out vin))return null;
                local.UpdateFromStateVectors(Write(parking.R),Write(vin),Home,ut);
                double lo=ut,hi=end;
                if(!(At(local,hi).R.Len>Home.sphereOfInfluence))return null;
                for(int j=0;j<52;j++){
                    double t=(lo+hi)/2;
                    if(At(local,t).R.Len<Home.sphereOfInfluence)lo=t;else hi=t;
                }
                State edge=At(local,hi),planet=At(From,hi);
                State exit=new State(planet.R+edge.R,planet.V+edge.V);
                TransferMath.Solve(Centre.gravParameter,exit.R,aim,exit.R.Cross(exit.V),end-hi,MaxTurns,arcs);
                double diff=double.MaxValue;Arc chosen=new Arc();
                foreach(Arc a in arcs){
                    if(a.Turns!=windowPlan.Leg.Turns || a.MinR<floor || a.MaxR>=ceiling)continue;
                    double cost=(a.Start-exit.V).Len;
                    if(cost<diff){diff=cost;chosen=a;}
                }
                if(diff>Math.Max(1500,windowPlan.Burn.Len*.45))return null;
                if(diff>5e-8){
                    excess+=chosen.Start-exit.V;
                    continue;
                }
                Plan seed=new Plan{Initial=exit,Depart=hi,FlightEnd=end,Goal=windowPlan.Goal,Leg=chosen};
                Plan capture=Capture(seed);
                if(capture==null)return null;
                V3 delta=capture.Leg.Start-exit.V;
                if(delta.Len<1e-7){
                    if(!Check(capture))return null;
                    capture.WindowSeed=windowPlan;capture.Depart=ut;capture.Initial=parking;capture.Injection=vin;
                    capture.First=(vin-parking.V).Len;capture.Patched=true;
                    return capture;
                }
                excess+=delta;aim=capture.Goal.R;
            }
            return null;
        }
    }
}
