using System;
using UnityEngine;

namespace QingLan.Handbook
{
    // Main thread. Read-only examples. These deliberately install no flight callbacks.
    public static class ReadOnly
    {
        static bool Valid(Vector3d v)
        { return MathCore.Finite(v.x) && MathCore.Finite(v.y) && MathCore.Finite(v.z); }

        public static bool AirNow(Vessel v,out double qGame,out double qCheck)
        {
            qGame=qCheck=double.NaN;
            if(!FlightGlobals.ready || v==null || !v.loaded || v.packed || v.HoldPhysics ||
               v.Splashed || !(v.atmDensity>=0 && v.srfSpeed>=0) ||
               !MathCore.Finite(v.atmDensity+v.srfSpeed)) return false;
            qGame=v.dynamicPressurekPa;
            qCheck=MathCore.QkPa(v.atmDensity,v.srfSpeed);
            return MathCore.Finite(qGame+qCheck) && qGame>=0;
        }

        // Pass two already-selected, continuous patches and a bracket inside their common UT interval.
        // Use KSP native orbit axes for BOTH r and v. No Unity world vectors here.
        public static bool ClosestInBracket(Orbit a, Orbit b, double lo, double hi,
            double tolerance, out double t, out double distance, out double relativeSpeed)
        {
            t=distance=relativeSpeed=double.NaN;
            if(a==null || b==null || a.referenceBody==null || a.referenceBody!=b.referenceBody ||
               !a.activePatch || !b.activePatch || !(lo>=Math.Max(a.StartUT,b.StartUT)) ||
               !(hi<=Math.Min(a.EndUT,b.EndUT))) return false;
            Func<double,double> g=delegate(double ut) {
                Vector3d r=b.getRelativePositionAtUT(ut)-a.getRelativePositionAtUT(ut);
                Vector3d v=b.getOrbitalVelocityAtUT(ut)-a.getOrbitalVelocityAtUT(ut);
                return Valid(r) && Valid(v)?Vector3d.Dot(r,v):double.NaN;
            };
            if(!MathCore.RefineMinimum(g,lo,hi,tolerance,out t))return false;
            distance=(b.getRelativePositionAtUT(t)-a.getRelativePositionAtUT(t)).magnitude;
            relativeSpeed=(b.getOrbitalVelocityAtUT(t)-a.getOrbitalVelocityAtUT(t)).magnitude;
            return MathCore.Finite(distance+relativeSpeed);
        }

        // Input dV is in world-oriented axes. The node component convention follows MechJeb.
        // Verify the three axes with a disposable maneuver node before enabling any writes.
        public static bool NodeComponents(Orbit o,double ut,Vector3d dvWorld,out Vector3d node)
        {
            node=Vector3d.zero;
            if(o==null || !MathCore.Finite(ut) || !Valid(dvWorld) ||
               !(ut>=o.StartUT && ut<=o.EndUT)) return false;
            Vector3d r=o.getRelativePositionAtUT(ut).xzy;
            Vector3d v=o.getOrbitalVelocityAtUT(ut).xzy;
            Vector3d n=o.GetOrbitNormal().xzy;
            if(!Valid(r)||!Valid(v)||!Valid(n)||v.magnitude<1e-8||n.magnitude<1e-8)return false;
            Vector3d p=v.normalized;
            Vector3d x=r-p*Vector3d.Dot(r,p);
            if(x.magnitude<1e-8)return false;
            node=new Vector3d(Vector3d.Dot(x.normalized,dvWorld),Vector3d.Dot(n.normalized,dvWorld),
                Vector3d.Dot(p,dvWorld));
            return Valid(node);
        }

        // Chaser minus target. Target port outward axis is positive on the approach side.
        // Same fixed tick and physics frame. Geometry only; no docking authorization implied.
        public static bool PortErrors(ModuleDockingNode own,ModuleDockingNode target,
            out double axial,out double lateral,out double closing,out double tiltDeg)
        {
            axial=lateral=closing=tiltDeg=double.NaN;
            if(!FlightGlobals.ready || own==null || target==null || own.IsDisabled || target.IsDisabled ||
               own.part==null || target.part==null || own.nodeTransform==null || target.nodeTransform==null)
                return false;
            Vessel a=own.GetVessel(), b=target.GetVessel();
            if(a==null || b==null || a==b || a.mainBody!=b.mainBody ||
               !a.loaded || !b.loaded || a.packed || b.packed || a.HoldPhysics || b.HoldPhysics) return false;
            Rigidbody ra=own.part.rb, rb=target.part.rb;
            if(ra==null || rb==null || ra.isKinematic || rb.isKinematic) return false;
            Vector3 pa=own.nodeTransform.position, pb=target.nodeTransform.position;
            Vector3 d=pa-pb, n=target.GetFwdVector().normalized, f=own.GetFwdVector().normalized;
            if(n.sqrMagnitude<.99f || f.sqrMagnitude<.99f)return false;
            Vector3 u=ra.GetPointVelocity(pa)-rb.GetPointVelocity(pb)-Vector3.Cross(rb.angularVelocity,d);
            axial=Vector3.Dot(d,n);
            lateral=Vector3.ProjectOnPlane(d,n).magnitude;
            closing=-Vector3.Dot(u,n);
            tiltDeg=Vector3.Angle(f,-n);
            return MathCore.Finite(axial+lateral+closing+tiltDeg);
        }
    }
}
