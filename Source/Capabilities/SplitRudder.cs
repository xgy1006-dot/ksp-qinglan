using System;
using UnityEngine;

namespace QingLan
{
    sealed class SplitRudder
    {
        readonly ModuleControlSurface[] leaves=new ModuleControlSurface[4];
        readonly WingControl law=new WingControl();
        readonly float[] original=new float[4];
        readonly bool[] deployed=new bool[4];
        uint reference;
        bool owned;
        public double Left{get{return law.Left;}}
        public double Right{get{return law.Right;}}
        public double Beta{get{return law.Beta;}}
        public bool Preset;
        public static SplitRudder Detect(Vessel v)
        {
            if(v==null||v.ReferenceTransform==null||!v.loaded||v.packed)return null;
            var r=new SplitRudder{reference=v.referenceTransformId};
            var geometry=new WingLeaf[4];
            int n=0;
            foreach(Part part in v.parts){
                var m=part.FindModuleImplementing<ModuleControlSurface>();
                if(m==null||!m.ignorePitch||!m.ignoreYaw||!m.ignoreRoll)continue;
                var p=v.ReferenceTransform.InverseTransformPoint(part.transform.position);
                var a=new WingLeaf{X=p.x,Y=p.y,Z=p.z,Type=part.partInfo.name,Invert=m.deployInvert};
                if(r.leaves[a.Slot]!=null)return null;
                geometry[a.Slot]=a;r.leaves[a.Slot]=m;n++;
            }
            if(n!=4||!WingControl.Matched(geometry))return null;
            r.Preset=v.vesselName=="QL-01"&&geometry[0].Type=="airlinerCtrlSrf"&&
                Math.Abs(geometry[0].X+7.528)<.25;
            return r;
        }
        public bool Intact(Vessel v)
        {
            if(v==null||v.referenceTransformId!=reference)return false;
            for(int i=0;i<4;i++){
                var m=leaves[i];
                if(m==null||m.part==null||m.part.vessel!=v||!m.ignorePitch||!m.ignoreYaw||
                   !m.ignoreRoll||m.deployInvert!=(i%2==1))return false;
            }
            return true;
        }
        public void Close()
        {
            law.Reset();
            if(!owned)return;
            for(int i=0;i<4;i++){
                var m=leaves[i];
                if(m!=null){m.deployAngle=original[i];m.deploy=deployed[i];}
            }
            owned=false;
        }
        public void Step(Vessel v,float yaw,double dt)
        {
            var t=v.ReferenceTransform;
            Vector3 vel=v.srf_velocity;
            double slip=Math.Atan2(Vector3.Dot(vel,t.right),Vector3.Dot(vel,t.up))*180/Math.PI;
            if(!law.Step(slip,yaw,v.dynamicPressurekPa,dt)){Close();return;}
            if(!owned){
                for(int i=0;i<4;i++){
                    original[i]=leaves[i].deployAngle;deployed[i]=leaves[i].deploy;
                }
                owned=true;
            }
            for(int i=0;i<4;i++){
                var m=leaves[i];
                m.deployAngle=(float)(i<2?Left:Right);
                m.deploy=true;
            }
        }
    }
}
