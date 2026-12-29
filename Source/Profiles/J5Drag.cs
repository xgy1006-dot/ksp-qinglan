using System;
namespace QingLan.Transfers
{
    // KSP stock drag cubes. This profile assumes the fully inflated shield faces
    // the air and all stack nodes match the QL-J5A craft. SI throughout.
    internal static partial class J5Drag
    {
        static double Curve(double[] c,double x)
        {
            if(x<=c[0])return c[1];
            for(int i=4;i<c.Length;i+=4){
                if(x>c[i])continue;
                double width=c[i]-c[i-4],u=(x-c[i-4])/width,v=1-u;
                return (1+2*u)*v*v*c[i-3]+u*v*v*width*c[i-1]
                     +(1+2*v)*u*u*c[i+1]-v*u*u*width*c[i+2];
            }
            return c[c.Length-3];
        }
        internal static double FaceSum(double mach,double angle,int first,int last)
        {
            double tip=Curve(TIP,mach),tail=Curve(TAIL,mach),side=Curve(SURFACE,mach),power=Curve(CD_POWER,mach);
            double sum=0,c=Math.Cos(angle),s=Math.Sin(angle);
            for(int i=first*12;i<last*12;i+=2){
                int face=i%12;
                double dot=face==0?s:face==2?-s:face==4?c:face==6?-c:0;
                double mod=side+Math.Abs(dot)*((dot>0?tip:tail)-side);
                sum+=Faces[i]*Math.Pow(Curve(CD,Faces[i+1]),power)*mod;
            }
            return sum*Factor*Curve(MULTIPLIER,mach);
        }
        internal static Func<double,double,double,double> Profile(double[] temp,double top,double angle=0)
        {
            if(temp.Length<2||top<=0)throw new ArgumentException("大气温度曲线无效");
            var area=new double[1002];
            for(int i=0;i<area.Length;i++)area[i]=FaceSum(i*.025,angle,0,Faces.Length/12);
            return (h,speed,density)=>{
                double z=Math.Max(0,Math.Min(1,h/top))*(temp.Length-1);
                int j=Math.Min(temp.Length-2,(int)z);
                double kelvin=temp[j]+(z-j)*(temp[j+1]-temp[j]);
                double m=Math.Min(1000,40*speed/Math.Sqrt(Gamma*Gas*kelvin));
                int k=(int)m;
                return (area[k]+(m-k)*(area[k+1]-area[k]))*Curve(PSEUDOREYNOLDS,density*speed);
            };
        }
    }
}
