using System;
using System.Collections.Generic;
using System.Linq;
using UnityEngine;

namespace QingLan.Transfers
{
    internal static class ClimbSurvey
    {
        // Copy the live stack only at preflight. Never set drag weights on KSP parts.
        internal static ClimbModel Read(PadSurvey survey)
        {
            var v=survey.Ship;
            var parts=survey.parts;
            var raw=survey.snapshot;
            var stack=survey.Stack;
            if(Math.Abs(Math.IEEERemainder(v.longitude+74.557,360))>.1||Math.Abs(v.latitude)>.2)
                throw new ArgumentException("优化仅支持 KSC 发射台向东入轨");
            var profiles=new List<ClimbDrag>();
            var keep=parts.Select(p=>true).ToArray();
            var released=new HashSet<int>();
            double fairMass=0;
            for(int k=0;k<stack.Stages.Count;k++){
                var stage=stack.Stages[k];
                var faces=new List<double[]>();
                stage.Start-=fairMass;
                for(int i=0;i<parts.Length;i++){
                    if(!keep[i]||released.Contains(i))continue;
                    var p=parts[i];
                    if(p.hasLiftModule||p.FindModuleImplementing<ModuleLiftingSurface>()!=null)
                        throw new ArgumentException("优化不支持机翼或独立升力面");
                    if(p.ShieldedFromAirstream&&released.Count==0)continue;
                    var cubes=p.DragCubes;
                    if(cubes==null||cubes.WeightedArea.Length!=6||cubes.WeightedDrag.Length!=6)
                        throw new ArgumentException("缺少阻力立方体");
                    double up=Vector3.Dot(v.ReferenceTransform.up,p.transform.up);
                    if(Math.Abs(up)<.99)throw new ArgumentException("优化要求轴向安装零件");
                    var f=new double[12];
                    for(int j=0;j<6;j++){
                        int face=up<0&&(j==2||j==3)?5-j:j;
                        f[2*j]=Math.Max(0,cubes.AreaOccluded[face]);
                        f[2*j+1]=cubes.WeightedDrag[face];
                    }
                    // Removing the joint exposes the nozzle of the next stage.
                    if(k>0&&stage.Motors.Contains(i))f[6]=cubes.WeightedArea[up>0?3:2];
                    faces.Add(f);
                }
                profiles.Add(new ClimbDrag(faces));
                if(k+1==stack.Stages.Count)break;
                int next=stack.Stages[k+1].Index;
                for(int i=0;i<parts.Length;i++){
                    if(!keep[i])continue;
                    if(raw[i].Action==PadAction.Fairing&&raw[i].Stage<stage.Index&&raw[i].Stage>next){
                        var shell=parts[i].FindModuleImplementing<ModuleProceduralFairing>();
                        double panels=shell.GetFairingArea()*shell.UnitAreaMass;
                        if(!(panels>0&&panels<raw[i].Mass))throw new ArgumentException("无法估算整流罩抛弃质量");
                        fairMass+=panels;released.Add(i);
                    }
                    for(int j=i;j>=0;j=raw[j].Parent)if(j==stage.Cut){keep[i]=false;break;}
                }
            }
            return new ClimbModel(stack,profiles.ToArray(),new ClimbEnvironment{Pad=v.altitude,
                Radius=v.mainBody.Radius,Mu=v.mainBody.gravParameter,Omega=2*Math.PI/v.mainBody.rotationPeriod});
        }
    }
}
