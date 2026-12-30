using System;
using System.Linq;
using System.Collections.Generic;
namespace QingLan.Transfers
{
    internal static class Plans
    {
        internal static FlightPlan Separate(ModuleDockingNode port){
            var result=new SeparationRequest{Port=port};
            var plan=new FlightPlan("双舱分离",new StepSpec("双舱分离",result));
            plan.OnEnd=ok=>{
                if(!ok||result.Destination==null)return;
                if(FlightGlobals.ActiveVessel!=result.Destination)FlightDirector.Select(result.Destination);
                if(result.Control!=null&&FlightGlobals.ActiveVessel==result.Destination)
                    FlightDirector.SelectControl(result.Destination,result.Control);
            };
            return plan;
        }
        static void Docking(FlightPlan plan,Vessel target,bool auto,bool partner,bool shutdown){
            var req=new DockRequest{Target=target,Auto=auto,Cooperate=partner,Shutdown=shutdown};
            plan.Steps.Add(new StepSpec("RCS 接近",req));
            plan.Steps.Add(new StepSpec("接口对接",req));
        }
        internal static FlightPlan Station(Vessel v){
            var target=ReturnSurvey.FindMother(v);
            var plan=new FlightPlan("无大气到站",new StepSpec("地面至轨道站",target));
            Docking(plan,target,false,false,true);
            return plan;
        }
        internal static FlightPlan Return(ReturnSurvey p,bool auto){
            var plan=new FlightPlan("地面返航",new StepSpec("起飞与交会",p)){Budget=p.Budget};
            Docking(plan,p.Mother,auto,p.Cooperate,false);
            return plan;
        }
        internal static FlightPlan Dock(Vessel target,bool partner){
            var plan=new FlightPlan("近距对接");
            Docking(plan,target,false,partner,false);
            return plan;
        }
        internal static FlightPlan Nodes(NodeSet set,bool warp,int mode,Vessel partner){
            var plan=new FlightPlan("轨道机动",new StepSpec("节点机动",new NodeRequest{Nodes=set,Warp=warp}));
            if(set!=null&&set.Mission.Kind==Mode.Vessel&&mode>0)
                Docking(plan,set.Mission.Destination,mode==2,partner==set.Mission.Destination,true);
            return plan;
        }
        internal static FlightPlan Land(bool orbit,double north=0,double east=0){
            return new FlightPlan("无大气着陆",new StepSpec("自主着陆",new LandRequest{Orbital=orbit,North=north,East=east}));
        }
        internal static StepSpec Pad(PadSurvey survey,double delay,double lead){
            return new StepSpec("通用发射",new PadRequest{Analysis=survey,Liftoff=Planetarium.GetUniversalTime()+delay,Lead=lead});
        }
        static DeparturePlan PadDeparture(PadSurvey survey,Tour route,out string why){
            var e=survey.Plan.Engine;
            e.Mass*=Math.Exp(-survey.Plan.Circular/e.Ve);
            return DeparturePlan.Nominal(route,e,out why);
        }
        internal static DeparturePlan Preview(Vessel v,Tour route,out string why){
            if(StackProfile.Fits(v))return route.ReferenceDeparture(out why);
            var h=route.Stops[0];
            if(PadSurvey.AtPad(v))return PadDeparture(new PadSurvey(v,h.Radius-v.mainBody.Radius),route,out why);
            double now=Planetarium.GetUniversalTime();
            V3 a=h.Body.At(h.Body.Epoch).R,b=Search.At(v.mainBody.orbit,h.Body.Epoch).R;
            double angle=Math.Atan2(a.Y,a.X)-Math.Atan2(b.Y,b.X);
            Func<V3,V3> rotate=x=>new V3(x.X*Math.Cos(angle)-x.Y*Math.Sin(angle),x.X*Math.Sin(angle)+x.Y*Math.Cos(angle),x.Z);
            var state=Search.At(v.orbit,now);
            return DeparturePlan.Find(route,BurnControl.DeparturePower(v),new State(rotate(state.R),rotate(state.V)),
                now-route.Depart,now+45-route.Depart,false,null,out why);
        }
        internal static StepSpec[] TourSteps(Vessel v,Tour route,double launch,MoonOrder order=null,bool warp=true,AeroConfig aero=null){
            double estimate=order==null?route.Total:order.Choice.Total;
            double now=Planetarium.GetUniversalTime();
            var list=new List<StepSpec>();
            if(StackProfile.Fits(v)){
                StackProfile.Validate(v,route,launch,estimate);
                list.Add(new StepSpec("标定发射",launch));
            }else if(PadSurvey.AtPad(v)){
                var home=v.mainBody;
                var survey=new PadSurvey(v,route.Stops[0].Radius-home.Radius);
                BurnControl.Require(survey.Plan.ActiveDV>estimate+150,"圆化后余量不足，请先单独发射并切换上面级");
                string why;
                var plan=PadDeparture(survey,route,out why);
                BurnControl.Require(plan!=null,"离轨预检失败 · "+why);
                double reserve=plan.Lead;
                BurnControl.Require(survey.Plan.ActiveDV>estimate+Math.Max(0,plan.Cost-route.First)+150,"计入离轨损失后余量不足");
                var w=route.Stops[0].Body;
                V3 a=w.At(w.Epoch).R,b=Search.At(home.orbit,w.Epoch).R,axis=route.DepartureAxis;
                var site=(v.GetWorldPos3D()-home.position).xzy;
                double when=AscentMath.LaunchTime(survey.Plan,now,Math.Atan2(site.y,site.x),
                    route.Depart-reserve,Math.Atan2(axis.Y,axis.X)+Math.Atan2(b.Y,b.X)-Math.Atan2(a.Y,a.X),home.rotationPeriod);
                BurnControl.Require(when>now+5,"发射窗口准备时间不足");
                list.Add(Pad(survey,when-now,4));
            }
            list.Add(new StepSpec("星际转移",new TourRequest{Route=route,Order=order,Warp=warp,
                Aero=order!=null&&order.Air?new AeroConfig(true,0,1):aero}));
            return list.ToArray();
        }
    }
}