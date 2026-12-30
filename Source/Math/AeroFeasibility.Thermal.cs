using System;
namespace QingLan.Transfers
{
    // SI, except flight mass (t) and thrust (kN) as in FiniteBurn.
    internal sealed class ThermalPart {
        internal string Id=null;
        internal double Kg=0,SkinLimit=0,CoreLimit=0,SkinCapacity=0,CoreCapacity=0,Conductance=0;
        internal double Face=0,Radiator=0,Exposure=0,Emissivity=0,Initial=0,SourceW=0;
    }
    internal sealed class BrakeVehicle {
        internal string Name=null,Shield=null;
        internal ThermalPart[] Parts=null;
        internal Power Engine=new Power();
        internal double Dry=0,Area=0;
        // Optional measured effective area law (altitude m, speed m/s, density kg/m3).
        internal Func<double,double,double,double> CdA=null;
        internal void Validate(){
            double kg=0;
            if(!(Engine.Mass>Dry&&Dry>0&&Engine.Isp>0&&Engine.Thrust>0&&(Area>0||CdA!=null))||
                Parts==null||Parts.Length==0)throw new ArgumentException("vehicle");
            foreach(var p in Parts){
                if(!(p.Kg>0&&p.SkinLimit>0&&p.CoreLimit>0&&p.SkinCapacity>0&&p.CoreCapacity>0&&
                    (Shield!="none"||p.Exposure==1)&&p.Exposure>0&&p.Exposure<=1&&p.Face>0&&p.Radiator>0&&p.Emissivity>0&&p.Emissivity<=1&&
                    p.Conductance>=0&&p.SourceW>=0&&p.Initial>0))throw new ArgumentException("thermal data");
                kg+=p.Kg;
            }
            if(Math.Abs(kg-Dry*1000)>.1)throw new ArgumentException("dry mass mismatch");
        }
    }
    internal sealed class PartHeat {
        internal ThermalPart Part;
        internal double Skin,Core,PeakSkin,PeakCore,Ratio,StartSkin,StartCore;
        readonly double rad,area,cs,ci,limit;
        internal PartHeat(ThermalPart p,double heat,double capacity,double tolerance){
            Part=p;Skin=Core=p.Initial;
            rad=5.670374419e-8*p.Emissivity*p.Radiator;
            area=p.Face*p.Exposure*heat;
            cs=p.SkinCapacity*capacity;ci=p.CoreCapacity*capacity;limit=tolerance;
            ResetPeak();
        }
        internal PartHeat Copy(){return (PartHeat)MemberwiseClone();}
        internal void ResetPeak(){
            StartSkin=PeakSkin=Skin;StartCore=PeakCore=Core;
            Ratio=Math.Max(Skin/Part.SkinLimit,Core/Part.CoreLimit)/limit;
        }
        internal void Advance(double flux,double dt,double bg4){
            // Positive backward Euler. Eliminate core from the two heat balances,
            // then solve the monotone scalar quartic for the skin.
            double g=Part.Conductance,h=ci/dt,c=cs/dt,link=g/(g+h);
            double a=c+link*h,b=Skin*c+flux*area+rad*bg4+link*(h*Core+Part.SourceW);
            double y=Skin;
            if(rad*y*y*y*y+a*y<b)y=Math.Min(b/a,Math.Sqrt(Math.Sqrt(b/rad)));
            for(int j=0;j<12;j++){
                double r=rad*y*y*y;
                double d=(b-(a+r)*y)/(a+4*r);
                y+=d;if(Math.Abs(d)<.00001)break;
            }
            Skin=y;Core=(h*Core+g*y+Part.SourceW)/(h+g);
            PeakSkin=Math.Max(PeakSkin,Skin);PeakCore=Math.Max(PeakCore,Core);
            Ratio=Math.Max(PeakSkin/Part.SkinLimit,PeakCore/Part.CoreLimit)/limit;
        }
    }
    internal sealed class HeatTrack {
        internal readonly PartHeat[] Parts;
        readonly double background,coefficient;
        internal HeatTrack(BrakeVehicle ship,BrakeLimits limits,bool stress){
            background=Math.Pow(limits.Background,4);
            coefficient=limits.Heating;
            Parts=Array.ConvertAll(ship.Parts,p=>new PartHeat(p,stress?limits.HeatFactor*Math.Sqrt(1+limits.Drag):1,
                stress?limits.CapacityFactor:1,stress?limits.LimitFactor:1));
        }
        internal void Air(double density,double speed,double dt){
            double q=coefficient*Math.Sqrt(density)*speed*speed*speed;
            foreach(var p in Parts)p.Advance(q,dt,background);
        }
        internal void Cool(double duration){
            double h=.25;
            while(duration>0){
                double dt=Math.Min(h,duration);
                foreach(var p in Parts)p.Advance(0,dt,background);
                h=Math.Min(120,h*1.25);duration-=dt;
            }
        }
        internal PartHeat Worst(){
            PartHeat best=Parts[0];
            foreach(var p in Parts)if(p.Ratio>best.Ratio)best=p;
            return best;
        }
    }
}
