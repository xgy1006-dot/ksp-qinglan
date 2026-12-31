using System;
using System.Collections.Generic;
using System.Linq;

namespace QingLan.Transfers
{
    internal sealed class ClimbOptimizer
    {
        readonly ClimbModel model;
        internal int Trials,Halvings;
        internal double SeedDV;
        internal ClimbOptimizer(ClimbModel model){this.model=model;}

        internal bool Corners(ClimbPlan p,double step,bool exact)
        {
            foreach(double d in new[]{.7,1.3})foreach(double thrust in new[]{.98,1.02}){
                var z=model.Fly(p,step,d,thrust,(1-thrust)*.1*model.Stack.Stages[0].Start,.998,exact);
                if(z==null)return false;
                p.LastAuthorized=Math.Max(Math.Max(p.Final,p.LastAuthorized),z.Plan.Final);
            }
            return true;
        }
        ClimbPlan Screen(ClimbPlan seed)
        {
            Trials++;
            var z=model.Fly(seed,.45,1,1,0,1,false);
            return z==null?null:z.Plan;
        }
        static ClimbPlan Move(ClimbPlan p,int j,double s)
        {
            var q=p.CopyControls();
            switch(j){
                case 0:q.Turn+=24*s;break;
                case 1:q.Scale+=155*s;break;
                case 2:q.Slope+=.005*s;break;
                case 3:q.Bend+=6*s;break;
                case 4:q.QCap+=3*s;break;
                case 5:q.Incidence+=1.75*s;break;
                default:q.Scale+=150*s;q.Slope+=.004*s;break;
            }
            return q;
        }
        internal ClimbResult Solve(double target)
        {
            var air=model.Air;
            var seeds=new List<ClimbPlan>();
            foreach(double turn in new[]{25d,40,55,75,95,145})
            foreach(double scale in new[]{370d,510,675,850,1100,1400})
            foreach(double slope in new[]{-.003,.003,.009}){
                var p=Screen(new ClimbPlan{Target=target,Turn=turn,Scale=scale,Slope=slope,
                    QCap=air.MaxQ-2,GCap=air.MaxG-.07,Optimized=true});
                if(p!=null)seeds.Add(p);
            }
            var pool=new List<ClimbPlan>();
            foreach(var p in seeds.OrderBy(x=>x.DV)){
                if(Corners(p,.45,false))pool.Add(p);
                if(pool.Count>=6)break;
            }
            if(pool.Count==0)throw new ArgumentException("未找到满足载荷限制和圆化余量的稳健路线，请检查推重比、分级和燃料");
            SeedDV=pool[0].DV;
            // Two independent basins. Positive spanning set plus a coupled scale/slope move.
            var other=pool.FirstOrDefault(x=>x.Turn!=pool[0].Turn||x.Scale!=pool[0].Scale);
            foreach(var start in (other==null?pool.Take(1).ToArray():new[]{pool[0],other})){
                var best=start;
                double radius=1;
                for(int pass=0;pass<13&&radius>=.0625;pass++){
                    var trial=new List<ClimbPlan>();
                    for(int j=0;j<7;j++)for(int k=-1;k<=1;k+=2){
                        var q=Move(best,j,k*radius);
                        if(q.Incidence<1.5||q.Incidence>5.5||q.Turn<18||q.Turn>210||q.Scale<250||q.Scale>1800||Math.Abs(q.Bend)>20||
                            Math.Abs(q.Slope)>.025||q.QCap<air.MaxQ*.6||q.QCap>air.MaxQ-1)continue;
                        var n=Screen(q);
                        if(n!=null&&n.DV<best.DV-.25)trial.Add(n);
                    }
                    var hit=trial.OrderBy(x=>x.DV).FirstOrDefault(x=>Corners(x,.45,false));
                    if(hit==null){radius*=.5;Halvings++;}
                    else {best=hit;pool.Add(hit);}
                }
            }
            ClimbResult winner=null;
            foreach(var p in pool.OrderBy(x=>x.DV)){
                if(winner!=null&&p.DV>winner.Plan.DV+5)break;
                var z=model.Fly(p,.1);
                if(z==null||z.Plan.Final!=p.Final||!Corners(z.Plan,.18,true))continue;
                if(winner==null||z.Plan.DV<winner.Plan.DV)winner=z;
            }
            if(winner==null)throw new ArgumentException("有限推力圆化或扰动复核未通过，请更换火箭或目标高度");
            return winner;
        }
    }
}
