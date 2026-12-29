using System;
using System.Linq;
using System.Collections.Generic;
using UnityEngine;

namespace QingLan.Transfers
{
    internal sealed class LegPlanningStep : FlightStep
    {
        MissionDraft draft;
        Search search;
        IEnumerator<int> work;
        double deadline;
        bool started;
        static double Now{get{return Planetarium.GetUniversalTime();}}
        static void Check(bool ok,string reason){BurnControl.Require(ok,reason);}
        internal override void Enter(object data){
            draft=(MissionDraft)data;Status="复核 · "+draft.Book.Next.Label;
        }
        internal override void Exit(){if(work!=null)work.Dispose();}
        internal override void Tick(){
            if(Now<draft.Ready)return;
            draft.Stable();
            if(started){Plan();return;}
            started=true;
            var leg=draft.Book.Next;
            var Ship=draft.Ship;var Route=draft.Route;var Order=draft.Order;
            var Rendezvous=draft.Rendezvous;
            Check(leg.From==Ship.mainBody.bodyName,"交接时中心天体不符");
            if(leg.Kind==Job.Launch){
                var launch=StackProfile.Fits(Ship)&&leg.Pe==90000?new StepSpec("标定发射",Now+6):
                    Plans.Pad(new PadSurvey(Ship,leg.Pe),5,1);
                Finish("发射条件满足",launch);return;
            }
            if(!PadSurvey.AtPad(Ship))JobPlan.Budget=draft.Available=draft.Propulsion();
            if(leg.Kind==Job.Joint||leg.Kind==Job.Tour){
                var steps=new List<StepSpec>();
                bool joint=leg.Kind==Job.Joint;
                if(joint)Check(Order!=null&&leg.To==Order.Name&&Now<Order.Latest,"联合转移计划失效");
                else Check(Route!=null&&Route.Stops.Last().Body.Name==leg.To,"星际方案失效");
                double estimate=joint?Order.Choice.Total:Route.Total;
                if(!PadSurvey.AtPad(Ship)||StackProfile.Fits(Ship))
                    Check(MissionBook.Affordable(PadSurvey.AtPad(Ship)?StackProfile.UpperBudget(Ship):draft.Available,estimate,draft.Reserve),"转移燃料或着陆预留不足");
                if(Route!=null)steps.AddRange(Plans.TourSteps(Ship,Route,draft.launch,Order,draft.Warp,draft.Setting));
                if(joint){
                    var context=JobPlan;var mission=draft;
                    steps.Add(new StepSpec("卫星转移",new MoonRequest{Order=Order,Warp=draft.Warp,
                        Budget=()=>Math.Min(mission.Propulsion()-mission.Reserve,Order.Cap-(context.Spent-context.Ascent))}));
                }
                Finish(leg.Label,steps.ToArray());return;
            }
            Check(Ship.situation==Vessel.Situations.ORBITING&&Ship.orbit.PeA>Ship.mainBody.atmosphereDepth,"交接轨道不安全");
            if(leg.Kind==Job.Land){
                Finish("重算着陆",new StepSpec("自主着陆",new LandRequest{Orbital=true,Auto=true}));return;
            }
                    if(leg.Kind==Job.Orbit&&Math.Abs(Ship.orbit.PeA-leg.Pe)<100&&Math.Abs(Ship.orbit.ApA-leg.Ap)<100){
                        Finish("已在目标轨道");return;
                    }
                    ITargetable target=null;
                    if(leg.Kind==Job.Moon){
                        var b=FlightGlobals.Bodies.FirstOrDefault(x=>x.bodyName==leg.To);
                        Check(b!=null&&b.orbit.referenceBody==Ship.mainBody,"目标卫星不属于当前中心天体");
                        target=b;
                    }else if(leg.Kind==Job.Meet){
                        Check(Rendezvous!=null&&Rendezvous!=Ship&&Rendezvous.mainBody==Ship.mainBody,"伴飞目标已改变");
                        target=Rendezvous;
                    }
                    if(target!=null)Lease.Target(target);
                    search=new Search(Ship,target,Math.Max(1,leg.Pe/1000),300,leg.Kind==Job.Meet?1:0,0);
                    work=search.Run().GetEnumerator();deadline=Now+170;
            Status="重算 · "+leg.Label;
        }
        void Plan(){
            var Ship=draft.Ship;
            Check(search.Current(Ship,FlightGlobals.fetch.VesselTarget)&&Now<deadline,"规划过期或目标改变");
            var timer=System.Diagnostics.Stopwatch.StartNew();
            do{
                if(!work.MoveNext()){
                    work.Dispose();work=null;
                    double Available=draft.Propulsion();
                    string issue="未找到可执行方案";
                    foreach(Plan p in search.Options.OrderBy(p=>draft.Fast?p.Arrival:p.Total)){
                        if(!MissionBook.Affordable(Available,p.Total,draft.Reserve)){issue="当前级燃料不足或着陆预留不足";continue;}
                        var nodes=new NodeSet();
                        try{
                            nodes.Create(search,p);
                            draft.Nodes=nodes;
                            Finish("节点已校验",new StepSpec("节点机动",new NodeRequest{Nodes=nodes,Warp=draft.Warp,Aero=draft.Setting}));
                            return;
                        }catch(Exception ex){
                            issue=ex.Message;
                            if(nodes.Owned)nodes.Undo();
                            if(Ship.patchedConicSolver.maneuverNodes.Count!=0)throw;
                        }
                    }
                    throw new InvalidOperationException(issue);
                }
            }while(timer.Elapsed.TotalMilliseconds<2.5);
            Status="按当前轨道重算 · "+search.Progress.ToString("P0");
        }
    }
    internal sealed class LegReviewStep : FlightStep
    {
        MissionDraft d;
        internal override void Enter(object data){d=(MissionDraft)data;Status="复核 "+d.Book.Next.Label;}
        internal override void Tick(){
            var Ship=d.Ship;var Book=d.Book;int index=Book.Index;var leg=Book.Next;
            if(leg.Kind!=Job.Land)BurnControl.Require(Ship.situation==Vessel.Situations.ORBITING&&
                Ship.orbit.PeA>Ship.mainBody.atmosphereDepth&&Ship.orbit.eccentricity<1,"未建立安全轨道");
            Book.Advance(true,Ship.mainBody.bodyName,Ship.orbit.PeA,Ship.orbit.ApA,Ship.orbit.inclination,Ship.LandedOrSplashed);
            d.Costs[index]=JobPlan.Spent-d.Spent;d.Spent=JobPlan.Spent;
            d.Nodes=null;d.Snapshot();d.Ready=Planetarium.GetUniversalTime()+3;
            Finish(Book.Complete?"任务完成":"完成 · "+leg.Label);
        }
        internal override void Describe(FlightSnapshot f){
            if(d==null)return;
            for(int i=0;i<d.Book.Index;i++)f.Add("{0}   {1:F2} m/s",d.Book[i].Label,d.Costs[i]);
            if(d.Order!=null&&d.Book.Index>0){
                double cost=d.Costs[0]-JobPlan.Ascent;
                f.Add("上升 {0:F1}    转移 {1:F1}    预算差 {2:+0.0;-0.0;0} m/s",JobPlan.Ascent,cost,cost-d.Order.Choice.Total);
            }
        }
    }
}
