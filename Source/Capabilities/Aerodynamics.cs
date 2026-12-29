using System;
using UnityEngine;

namespace QingLan
{
    // Stock game units: tonne, kN, kPa, m/s. Loads are diagnostics only.
    public struct Aerodynamics
    {
        public double Drag, Lift, Thrust, Mass, BodyDrag, SurfaceDrag, Side, Rho, Mach, Q, Track;
        public static Aerodynamics ReadForces(Vessel v)
        {
            var a=new Aerodynamics { Mass=v.GetTotalMass(), Rho=v.atmDensity, Mach=v.mach, Q=v.dynamicPressurekPa };
            Vector3 velocity=v.srf_velocity;
            Vector3 direction=velocity.normalized;
            Vector3 side=Vector3.Cross(v.upAxis,direction).normalized;
            Vector3 normal=Vector3.Cross(direction,side);
            a.Track=Guidance.Wrap(Math.Atan2(Vector3.Dot(direction,v.east),Vector3.Dot(direction,v.north))*180/Math.PI);
            Vector3 body=Vector3.zero, surface=Vector3.zero;
            foreach(Part part in v.parts)
            {
                if (part==null)continue;
                if(!part.ShieldedFromAirstream)
                {
                    body-=part.dragVectorDir*part.dragScalar;
                    if(!part.hasLiftModule && part.DragCubes!=null)
                    {
                        var local=part.DragCubes.LiftForce*part.bodyLiftScalar;
                        body+=Vector3.ProjectOnPlane(part.transform.TransformDirection(local),part.dragVectorDir);
                    }
                }
                for(int i=0;i<part.Modules.Count;i++)
                {
                    var module=part.Modules[i];
                    var wing=module as ModuleLiftingSurface;
                    if(wing!=null && !part.ShieldedFromAirstream)surface+=wing.liftForce+wing.dragForce;
                    var engine=module as ModuleEngines;
                    if(engine!=null && engine.EngineIgnited) a.Thrust+=engine.finalThrust;
                }
            }
            a.BodyDrag=-Vector3.Dot(body,direction);
            a.SurfaceDrag=-Vector3.Dot(surface,direction);
            a.Drag=a.BodyDrag+a.SurfaceDrag;
            a.Lift=Vector3.Dot(body+surface,normal);
            a.Side=Vector3.Dot(body+surface,side);
            return a;
        }
    }
}
