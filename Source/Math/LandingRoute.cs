using System;
namespace QingLan.Transfers
{
    // Planet-fixed, right-handed coordinates. Latitude and east longitude in degrees.
    internal sealed class LandingRoute
    {
        internal Approach Path;
        internal AirlessWorld World;
        internal double Lat,Lon,Elevation,Slope,Delay,Clearance;
        internal V3 Ignition;
        const double Deg=180/Math.PI;
        internal static double Wrap(double degrees){return Math.IEEERemainder(degrees,360);}
        internal static double Remaining(double target,double lon,double radius){return Wrap(target-lon)*radius/Deg;}
        internal static V3 Surface(double lat,double lon)
        {
            double c=Math.Cos(lat/Deg);
            return new V3(c*Math.Cos(lon/Deg),c*Math.Sin(lon/Deg),Math.Sin(lat/Deg));
        }
        internal static double Latitude(V3 x){return Deg*Math.Atan2(x.Z,Math.Sqrt(x.X*x.X+x.Y*x.Y));}
        internal static double Longitude(V3 x){return Deg*Math.Atan2(x.Y,x.X);}
        static V3 Spin(V3 x,double a)
        {
            return new V3(x.X*Math.Cos(a)-x.Y*Math.Sin(a),x.X*Math.Sin(a)+x.Y*Math.Cos(a),x.Z);
        }
        // Build the ground trace from the orbit basis. During braking the thrust
        // opposes surface-relative velocity, so the track curves under Coriolis.
        static V3 Trace(V3 start,V3 forward,AirlessWorld b,Approach path,double w,Func<V3,double,bool> clear)
        {
            double a=path.Distances[0]/b.Radius+b.SpinProjection*w*path.Coast;
            V3 up=Spin(start*Math.Cos(a)+forward*Math.Sin(a),-w*path.Coast);
            V3 tangent=Spin(forward*Math.Cos(a)-start*Math.Sin(a),-w*path.Coast);
            V3 omega=new V3(0,0,w);
            double r=b.Radius+path.Heights[0];
            V3 d=(tangent*(path.Speeds[0]+w*b.SpinProjection*r)-omega.Cross(up)*r).Unit;
            double last=-1e20;
            for(int i=0;i<path.Distances.Count-1;i++){
                double distance=path.Distances[i],height=path.Heights[i];
                if(clear!=null&&distance-last>Math.Min(350,height*.15)){
                    if(!clear(up,height))return new V3();
                    last=distance;
                }
                double ds=(path.Distances[i+1]-distance)/b.Radius,dt=.08;
                double u=(path.Heights[i+1]-height)/dt;
                V3 change=(omega.Cross(d)*(-2)-omega.Cross(up)*(2*u/Math.Max(1,path.Speeds[i]))
                    -omega.Cross(omega.Cross(up))*((height+b.Radius)/Math.Max(1,path.Speeds[i])))*dt;
                up=(up+d*ds).Unit;d+=change;d=(d-up*d.Dot(up)).Unit;
            }
            return up;
        }
        internal static LandingRoute Search(AirlessWorld body,double lat,double lon,double northSpeed,
            double acceleration,double isp,double feet,double budget,Func<double,double,double> terrain,double eastSpeed=double.NaN)
        {
            double r=body.Radius+body.Parking,n=Math.Sqrt(body.Mu/(r*r*r)),w=2*Math.PI/body.Period;
            if(double.IsNaN(eastSpeed))eastSpeed=Math.Sqrt(Math.Max(0,n*n*r*r-northSpeed*northSpeed));
            double ceiling=Math.Abs(body.Radius-300000)<1&&Math.Abs(body.Mu/207481499474-1)<.0001?101000:80000;
            if(!(body.Parking>=10000&&body.Parking<=ceiling&&body.Parking<.5*body.Radius&&
                n>w&&acceleration>=2*body.G&&acceleration<=12*body.G&&isp>0&&feet>0&&
                budget>0&&Math.Abs(lat)<=90&&Math.Abs(Math.Sqrt(northSpeed*northSpeed+eastSpeed*eastSpeed)-n*r)<.02*n*r&&
                TransferMath.Valid(lat+lon+northSpeed+budget+acceleration+isp+feet)))
                throw new ArgumentException("需要低圆轨道和 2–12 倍当地推重比");
            V3 origin=Surface(lat,lon),east=Surface(0,lon+90);
            V3 track=(east*eastSpeed+origin.Cross(east)*northSpeed).Unit;
            body.SpinProjection=origin.Cross(track).Z;
            Func<V3,double> ground=p=>terrain(Latitude(p),Longitude(p));
            int[] ns={1,-1,0,0,1,1,-1,-1},es={0,0,1,-1,1,-1,1,-1};
            double[] rim=new double[8];
            bool lowFuel=false;
            foreach(double pe in new[]{2500.0,4500,7000}){
                double lead=.55*Math.Sqrt(body.Mu/body.Radius)/acceleration;
                var rough=ApproachMath.Fly(body,acceleration/body.G,isp,pe,lead,.16);
                if(rough==null)continue;
                if(rough.Total>budget){lowFuel=true;continue;}
                for(int j=0;j<12;j++){
                    double delay=120+j*25,alpha=n*delay;
                    V3 start=Spin(origin*Math.Cos(alpha)+track*Math.Sin(alpha),-w*delay);
                    V3 forward=Spin(track*Math.Cos(alpha)-origin*Math.Sin(alpha),-w*delay);
                    Func<double,double,V3> at=(angle,time)=>Spin(start*Math.Cos(angle)+forward*Math.Sin(angle),-w*time);
                    double h=ground(at(rough.Range/body.Radius+body.SpinProjection*w*rough.Time,rough.Time));
                    for(int iteration=0;iteration<5;iteration++){
                        if(!TransferMath.Valid(h)||Math.Abs(h)>.12*body.Radius)break;
                        var local=new AirlessWorld(body.Radius+h+feet,body.Mu,body.Period,body.Parking-h-feet,0,null);
                        local.SpinProjection=body.SpinProjection;
                        if(local.Parking<pe+1200)break;
                        var path=ApproachMath.Fly(local,acceleration/local.G,isp,pe,lead,.08,1,0,null,true);
                        if(path==null||path.Hand<500||path.Hand>3000||path.Distances.Count<2)break;
                        if(budget<path.Total*1.08+50){lowFuel=true;break;}
                        V3 site=Trace(start,forward,local,path,w,null);
                        double center=ground(site);
                        if(Math.Abs(center-h)>2){h=center;continue;}
                        V3 ex=Surface(0,Longitude(site)+90),ny=site.Cross(ex);
                        for(int i=0;i<8;i++)rim[i]=ground((site+(ny*ns[i]+ex*es[i])*(6/local.Radius)).Unit);
                        double slope;
                        if(!TransferMath.Valid(LandingMath.SurfaceScore(center,rim,6,out slope)))break;
                        var route=new LandingRoute{World=local,Delay=delay,Ignition=start,Lat=Latitude(site),Lon=Longitude(site),
                            Path=path,Slope=slope,Elevation=center,Clearance=double.PositiveInfinity};
                        Func<V3,double,bool> clear=(pos,height)=>{
                            double gap=height+h-ground(pos);
                            route.Clearance=Math.Min(route.Clearance,gap);
                            return gap>400;
                        };
                        if(Trace(start,forward,local,path,w,clear).Len<.9)break;
                        if(ApproachMath.Fly(local,acceleration/local.G,isp,pe,lead,.04,.99,-.25,path,false,.65)==null)break;
                        double speed=Math.Sqrt(2*body.Mu*(local.Radius+pe)/(r*(r+local.Radius+pe)));
                        var orbit=new CoastArc(new State(new V3(r,0,0),new V3(0,speed,0)),body.Mu);
                        bool ok=true;
                        double interval=750/Math.Sqrt(2*body.Mu/local.Radius);
                        for(double t=0;t<path.Coast;t+=interval){
                            var pos=orbit.At(t).R;
                            if(!clear(at(Math.Atan2(pos.Y,pos.X),t),pos.Len-local.Radius)){ok=false;break;}
                        }
                        if(ok)return route;
                        break;
                    }
                }
            }
            throw new InvalidOperationException(lowFuel?"着陆燃料余量不足或地形受限":"未找到平坦且沿途净空充足的落点");
        }
    }
}
