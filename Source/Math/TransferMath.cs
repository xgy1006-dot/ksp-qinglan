using System;
using System.Collections.Generic;

// Independent implementation of Izzo's lambda,x geometry (arXiv:1403.2705).
// Bracket both monotone branches instead of relying on an unconstrained iteration.
// All vectors use one common inertial frame. SI, seconds and radians.
namespace QingLan.Transfers
{
    public struct V3
    {
        public readonly double X,Y,Z;
        public V3(double x,double y,double z){X=x;Y=y;Z=z;}
        public static V3 operator +(V3 a,V3 b){return new V3(a.X+b.X,a.Y+b.Y,a.Z+b.Z);}
        public static V3 operator -(V3 a,V3 b){return new V3(a.X-b.X,a.Y-b.Y,a.Z-b.Z);}
        public static V3 operator *(V3 a,double k){return new V3(a.X*k,a.Y*k,a.Z*k);}
        public static V3 operator /(V3 a,double k){return a*(1/k);}
        public double Dot(V3 b){return X*b.X+Y*b.Y+Z*b.Z;}
        public V3 Cross(V3 b){return new V3(Y*b.Z-Z*b.Y,Z*b.X-X*b.Z,X*b.Y-Y*b.X);}
        public double Len {get{return Math.Sqrt(Dot(this));}}
        public V3 Unit {get{return this/Len;}}
    }

    public struct State
    {
        public V3 R,V;
        public State(V3 r,V3 v){R=r;V=v;}
    }

    public struct Arc
    {
        public V3 Start,End;
        public int Turns,Branch;
        public bool Long;
        public double MinR,MaxR;
    }

    public static class TransferMath
    {
        const double Pi=Math.PI;
        public static bool Valid(double x){return !double.IsNaN(x)&&!double.IsInfinity(x);}
        public static double Period(double mu,double a){return 2*Pi*a*Math.Sqrt(a/mu);}
        public static double Circular(double mu,double r){return Math.Sqrt(mu/r);}
        public static double ExcessBurn(double mu,double r,double vinf)
        {
            return Math.Sqrt(2*mu/r+vinf*vinf)-Circular(mu,r);
        }
        public static double BurnTime(double massT,double thrustKN,double isp,double dv)
        {
            if(!(massT>0&&thrustKN>0&&isp>0&&dv>=0))return double.NaN;
            double ve=isp*9.80665;
            return massT*ve*(1-Math.Exp(-dv/ve))/thrustKN;
        }

        // Tangent transfer to a circular orbit. The initial radial speed is explicitly cancelled.
        public static bool ToRadius(double mu,State origin,double radius,out Arc arc,out double dt)
        {
            arc=new Arc();dt=0;
            double r=origin.R.Len;
            V3 h=origin.R.Cross(origin.V);
            if(!(r>0&&radius>0&&mu>0&&h.Len>0))return false;
            V3 tangent=h.Unit.Cross(origin.R.Unit);
            double a=(r+radius)*.5;
            arc.Start=tangent*(Circular(mu,r)*Math.Sqrt(radius/a));
            arc.End=tangent*(-Circular(mu,radius)*Math.Sqrt(r/a));
            arc.MinR=Math.Min(r,radius);arc.MaxR=Math.Max(r,radius);
            dt=Period(mu,a)*.5;
            return Valid(dt+arc.Start.Len+arc.End.Len);
        }

        // Nondimensional time. Around x=1 evaluate the regular Battin series to avoid cancellation.
        static double Time(double x,double l,int m)
        {
            double d=(1-x)*(1+x);
            double y=Math.Sqrt(Math.Max(0,1-l*l*d));
            if(m==0 && Math.Abs(x-1)<.13)
            {
                double eta=y-l*x, z=.5*(1-l-x*eta);
                double term=1, sum=1;
                for(int j=0;j<64;j++)
                {
                    term*=z*(j+3)/(j+2.5);
                    sum+=term;
                    if(Math.Abs(term)<2e-16)break;
                }
                return .5*eta*((4.0/3)*eta*eta*sum+4*l);
            }
            double root=Math.Sqrt(Math.Abs(d)), psi;
            if(d>0)psi=Math.Atan2(root*(y-l*x),x*y+l*d);
            else
            {
                double v=root*(y-l*x);
                psi=Math.Log(v+Math.Sqrt(v*v+1));
            }
            return ((psi+m*Pi)/root-x+l*y)/d;
        }
        static double MinimumX(double l,int m)
        {
            double lo=0,hi=1;
            for(int i=0;i<48;i++)
            {
                double x=(lo+hi)*.5, y=Math.Sqrt(1-l*l*(1-x*x));
                double slope=3*x*Time(x,l,m)-2+2*l*l*l*x/y;
                if(slope>0)hi=x;else lo=x;
            }
            return (lo+hi)*.5;
        }
        static double Root(double lo,double hi,double t,double l,int m,bool rising)
        {
            for(int i=0;i<65;i++)
            {
                double x=(lo+hi)*.5;
                if(x==lo||x==hi)return x;
                double time=Time(x,l,m);
                if(Math.Abs(time-t)<1e-13*t)return x;
                if((time<t)==rising)lo=x;else hi=x;
            }
            return (lo+hi)*.5;
        }
        static double Angle(V3 a,V3 b,V3 n)
        {
            double angle=Math.Atan2(n.Dot(a.Cross(b)),a.Dot(b));
            return angle<0?angle+2*Pi:angle;
        }
        // Include only apses actually crossed between the two endpoints.
        static void Bounds(double mu,V3 a,V3 b,V3 n,ref Arc arc)
        {
            V3 h=a.Cross(arc.Start), ev=arc.Start.Cross(h)/mu-a.Unit;
            double e=ev.Len,p=h.Dot(h)/mu, span=Angle(a,b,n);
            arc.MinR=Math.Min(a.Len,b.Len);arc.MaxR=Math.Max(a.Len,b.Len);
            if(e<1e-12)return;
            if(arc.Turns>0||Angle(a,ev,n)<=span+1e-10)
                arc.MinR=Math.Min(arc.MinR,p/(1+e));
            if(e<1 && (arc.Turns>0||Angle(a,ev*(-1),n)<=span+1e-10))
                arc.MaxR=Math.Max(arc.MaxR,p/(1-e));
        }

        // Both angular directions; a 180 degree transfer uses the caller's plane normal.
        // Coincident rays have no unique plane and must be handled as phasing problems.
        public static void Solve(double mu,V3 r0,V3 r1,V3 normal,double seconds,int maxTurns,List<Arc> output)
        {
            output.Clear();
            double a=r0.Len,b=r1.Len,c=(r1-r0).Len;
            if(!(mu>0&&seconds>0&&a>0&&b>0&&c>0&&maxTurns>=0&&maxTurns<=2)
                ||!Valid(a+b+c+mu+seconds))return;
            V3 u=r0/a,v=r1/b, pole=u.Cross(v);
            if(pole.Len<1e-11)
            {
                if(u.Dot(v)>0)return;
                pole=normal-u*u.Dot(normal);
                if(!(pole.Len>1e-12))return;
            }
            pole=pole.Unit;
            double s=.5*(a+b+c), t=seconds*Math.Sqrt(2*mu/s)/s;
            double gamma=Math.Sqrt(mu*s*.5),rho=(a-b)/c;
            // Equivalent to sqrt(1-c/s), but well conditioned near opposition.
            double lambda=Math.Sqrt(a*b)*(u+v).Len/(2*s);
            double sigma=Math.Sqrt(a*b)*(u-v).Len/c;
            if(!(lambda<1 && t>0 && Valid(t)))return;
            for(int dir=1;dir>=-1;dir-=2)
            {
                V3 n=pole*dir;
                double l=lambda*dir;
                for(int m=0;m<=maxTurns;m++)
                {
                    double centre=0,upper=1;
                    if(m==0){
                        while(Time(upper,l,0)>t && upper<1048576)upper*=2;
                    }else{
                        if(t<m*Pi)break;
                        centre=MinimumX(l,m);
                        if(Time(centre,l,m)>t+1e-13*t)break;
                    }
                    double prev=double.NaN;
                    for(int k=0;k<=(m==0?0:1);k++)
                    {
                        double x=k==0?Root(-1,m==0?upper:centre,t,l,m,false):Root(centre,1,t,l,m,true);
                        if(Math.Abs(x-prev)<1e-8 || !(Math.Abs(Time(x,l,m)-t)<=1e-8*t))continue;
                        prev=x;
                        double y=Math.Sqrt(Math.Max(0,1-l*l*(1-x*x)));
                        double sum=l*y+x,diff=l*y-x,transverse=gamma*sigma*(y+l*x);
                        Arc arc=new Arc { Turns=m,Branch=k,Long=dir<0,
                            Start=(u*(gamma*(diff-rho*sum))+n.Cross(u)*transverse)/a,
                            End=(v*(-gamma*(diff+rho*sum))+n.Cross(v)*transverse)/b };
                        Bounds(mu,r0,r1,n,ref arc);
                        if(Valid(arc.Start.Len+arc.End.Len+arc.MinR+arc.MaxR))output.Add(arc);
                    }
                }
            }
        }
    }
}
