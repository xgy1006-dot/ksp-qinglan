using System;
using System.Collections.Generic;

namespace QingLan.Transfers
{
    // Face order in the rocket frame +X,-X,nose,tail,+Z,-Z. Pairs of m² and raw Cd.
    internal sealed partial class ClimbDrag
    {
        const int Last=240;
        readonly double[] axis=new double[Last+1],side=new double[Last+1],baseArea=new double[Last+1];
        static double Curve(double[] keys,double x)
        {
            if(x<=keys[0])return keys[1];
            for(int i=4;i<keys.Length;i+=4){
                if(x>keys[i])continue;
                double h=keys[i]-keys[i-4],u=(x-keys[i-4])/h,v=1-u;
                return v*v*((1+2*u)*keys[i-3]+u*h*keys[i-1])+u*u*((1+2*v)*keys[i+1]-v*h*keys[i+2]);
            }
            return keys[keys.Length-3];
        }
        // Average the two transverse axes. Tabulate the three angular terms once per stack.
        internal ClimbDrag(IEnumerable<double[]> exposed)
        {
            for(int i=0;i<=Last;i++){
                double m=i/20.0,t=Curve(TIP,m),b=Curve(TAIL,m),s=Curve(SURFACE,m);
                double pow=Curve(CD_POWER,m),scale=.8*Curve(MULTIPLIER,m);
                foreach(var f in exposed)for(int j=0;j<12;j+=2){
                    double a=scale*f[j]*Math.Pow(Curve(CD,f[j+1]),pow);
                    baseArea[i]+=s*a;
                    if(j==4||j==6)axis[i]+=((j==4?t:b)-s)*a;
                    else side[i]+=(t+b-2*s)*a*.25;
                }
            }
            if(!(axis[0]+baseArea[0]>0))throw new ArgumentException("未取得有效阻力立方体");
        }
        public double Area(double mach,double alpha,double flux)
        {
            double z=Math.Min(Last,20*mach),c=Math.Cos(alpha),s=Math.Abs(Math.Sin(alpha));
            int k=Math.Min(Last-1,(int)z);
            double a=baseArea[k]+c*axis[k]+s*side[k];
            double b=baseArea[k+1]+c*axis[k+1]+s*side[k+1];
            return (a+(z-k)*(b-a))*Curve(PSEUDOREYNOLDS,flux);
        }
        // Rebuild stack-node occlusion after each separation, without mutating the vessel.
        internal static ClimbDrag Stack(double[][] parts,int[] parents,bool[] live)
        {
            var cubes=new double[parts.Length][];
            var faces=new List<double[]>();
            for(int i=0;i<parts.Length;i++)if(live[i]){
                cubes[i]=(double[])parts[i].Clone();
                faces.Add(cubes[i]);
            }
            for(int i=0;i<parts.Length;i++){
                int p=parents[i];
                if(!live[i]||p<0||!live[p])continue;
                double cover=Math.Min(cubes[p][6],cubes[i][4]);
                cubes[p][6]-=cover;cubes[i][4]-=cover;
            }
            return new ClimbDrag(faces);
        }
    }
}
