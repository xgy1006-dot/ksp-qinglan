using System;
using System.Collections.Generic;
using System.Linq;

namespace QingLan.Transfers
{
    internal enum PadAction { None,Control,Motor,Fairing,Decouple,Separator,Other }
    internal sealed class PadPart
    {
        internal int Parent,Stage;
        internal PadAction Action;
        internal double Mass,Fuel,Ox,Thrust,Isp,Sea,X,Z;
    }
    internal sealed class PadStage
    {
        internal int Index,Cut=-1;
        internal int[] Motors,Tanks;
        internal double Start,Fuel,Thrust,Isp,Sea,Offset;
        internal double Flow {get{return Thrust/(Isp*9.80665);}}
        internal double TWR {get{return Thrust*Sea/(Isp*Start*9.81);}}
        internal double DV {get{return Isp*9.80665*Math.Log(Start/(Start-Fuel));}}
        internal double Reserve {get{return Math.Max(.03,Flow*.55);}}
        internal double ThrustAt(double atm){return Thrust*(1+(Sea/Isp-1)*atm);}
    }
    // Read the part tree instead of assuming that part order is staging order.
    // Only authorize consecutive axial liquid stages. Payload events are never consumed.
    internal sealed class LaunchStack
    {
        internal readonly List<PadStage> Stages=new List<PadStage>();
        internal double CdA;
        internal string Boundary="";
        internal int First;
        static void Require(bool ok,string reason){if(!ok)throw new ArgumentException(reason);}
        internal static LaunchStack Read(PadPart[] p,int top,double vacuumGravity=0)
        {
            Require(p.Length>0&&p.Length<3000&&top>=0&&top<100,"无有效发射级");
            Require(p.Count(a=>a.Parent<0)==1&&p.Any(a=>a.Action==PadAction.Control),"缺少控制舱或根节点");
            var tree=new List<int>[p.Length];
            for(int i=0;i<p.Length;i++){
                Require(p[i].Mass>=0&&p[i].Fuel>=0&&p[i].Ox>=0&&p[i].Mass+.001>=p[i].Fuel+p[i].Ox,"零件质量无效");
                tree[i]=new List<int>();
                for(int j=i;j>=0;j=p[j].Parent){
                    Require(j<p.Length&&!tree[i].Contains(j),"零件连接异常");tree[i].Add(j);
                }
            }
            int[] ids=Enumerable.Range(0,p.Length).ToArray();
            var stack=new LaunchStack{First=top};
            var live=ids.ToList();
            int index=top;
            while(index>=0&&stack.Stages.Count<6){
                int[] motors=live.Where(i=>p[i].Stage==index&&p[i].Action==PadAction.Motor).ToArray();
                if(motors.Length==0){stack.Boundary="下一组不含可节流液体发动机";break;}
                bool bad=live.Any(i=>p[i].Stage==index&&p[i].Action!=PadAction.Motor&&
                    p[i].Action!=PadAction.None&&p[i].Action!=PadAction.Control);
                if(bad){stack.Boundary="点火级同时触发其他动作";break;}
                var stage=new PadStage{Index=index,Motors=motors,Start=live.Sum(i=>p[i].Mass)};
                int next=-1,cut=-1;
                for(int k=index-1;k>=0;k--){
                    var actions=live.Where(i=>p[i].Stage==k&&p[i].Action!=PadAction.None&&p[i].Action!=PadAction.Control).ToArray();
                    if(actions.Length==1&&p[actions[0]].Action==PadAction.Fairing&&cut<0)continue;
                    if(actions.Length==1&&cut<0&&(p[actions[0]].Action==PadAction.Decouple||p[actions[0]].Action==PadAction.Separator)){
                        cut=actions[0];continue;
                    }
                    if(actions.Length>0&&actions.All(i=>p[i].Action==PadAction.Motor)&&cut>=0)next=k;
                    break;
                }
                if(cut>=0&&motors.All(i=>tree[i].Contains(cut))){
                    stage.Cut=cut;
                    if(live.Any(i=>tree[i].Contains(cut)&&p[i].Action==PadAction.Control)){
                        stack.Boundary="分离会带走控制舱";break;
                    }
                }else next=-1;
                // Resource domains end at every non-crossfeeding separator, even
                // when that separator belongs to the payload and is never staged.
                Func<int,int> group=i=>tree[i].Where(a=>p[a].Action==PadAction.Decouple||
                    p[a].Action==PadAction.Separator).DefaultIfEmpty(-1).First();
                int zone=group(motors[0]);
                if(motors.Any(i=>group(i)!=zone)||zone!=stage.Cut){stack.Boundary="发动机与油箱分区不明";break;}
                stage.Tanks=live.Where(i=>group(i)==zone&&p[i].Fuel+p[i].Ox>0).ToArray();
                stage.Fuel=Math.Min(stage.Tanks.Sum(i=>p[i].Fuel)/.45,stage.Tanks.Sum(i=>p[i].Ox)/.55);
                stage.Thrust=motors.Sum(i=>p[i].Thrust);
                double flow=motors.Sum(i=>p[i].Thrust/p[i].Isp);
                stage.Isp=stage.Thrust/flow;stage.Sea=motors.Sum(i=>p[i].Thrust*p[i].Sea/p[i].Isp)/flow;
                double dx=motors.Sum(i=>p[i].Thrust*p[i].X)/stage.Thrust-live.Sum(i=>p[i].Mass*p[i].X)/stage.Start;
                double dz=motors.Sum(i=>p[i].Thrust*p[i].Z)/stage.Thrust-live.Sum(i=>p[i].Mass*p[i].Z)/stage.Start;
                stage.Offset=Math.Sqrt(dx*dx+dz*dz);
                if(!(stage.Thrust>0&&stage.Sea>0&&stage.Isp>0&&stage.Fuel>stage.Reserve&&stage.Fuel<stage.Start)){
                    stack.Boundary="本级无可用推进剂或推力";break;
                }
                if(!(stage.Offset<.06)){stack.Boundary="推力中心偏移超过 6 cm";break;}
                stack.Stages.Add(stage);
                if(next<0)break;
                live.RemoveAll(i=>tree[i].Contains(cut));
                index=next;
            }
            Require(stack.Stages.Count>0,stack.Boundary!=""?stack.Boundary:"没有可用级");
            var first=stack.Stages[0];
            Require((vacuumGravity>0?first.Thrust/(first.Start*vacuumGravity):first.TWR)>1.08,"起飞推重比不足 1.08");
            stack.CdA=Math.Max(.4,Math.Min(30,7.833*Math.Pow(first.Start/302.325,2.0/3)));
            return stack;
        }
    }
}
