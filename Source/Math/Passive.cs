using System;
using System.Collections.Generic;

namespace QingLan.Transfers
{
    internal sealed partial class AssistSearch
    {
        // Azimuth in the encounter B-plane, independent of the requested outgoing leg.
        static V3 EncounterSide(World w,V3 v,double az)
        {
            V3 u=v.Unit,a=Side(u,w.Pole.Cross(u),w.Pole);
            return a*Math.Cos(az)+u.Cross(a)*Math.Sin(az);
        }

        double[] Variables(Tour tour)
        {
            int d=path.Length;
            var x=new double[d+2*(d-2)];
            x[0]=(tour.Stops[0].Exit-gridStart)/(End-Start);
            double prev=tour.Stops[0].Exit;
            for(int i=1;i<d;i++){
                Passage p=tour.Stops[i];
                double span=(p.Entry-prev)/scale[i];
                x[i]=(span-.25)/1.26;prev=p.Entry;
                if(i==d-1)break;
                V3 u=p.In.V.Unit,a=EncounterSide(p.Body,u,0);
                x[d+2*i-2]=Math.Max(0,Math.Log(p.Radius/(p.Body.Safe+500)));
                x[d+2*i-1]=Math.Atan2(-p.In.R.Dot(u.Cross(a)),-p.In.R.Dot(a));
            }
            return x;
        }
        // Approximate centre-to-centre constraints generate seeds only. Final residuals
        // are full velocity vectors at the *actual* outgoing SOI locations and dates.
        double[] Residual(double[] x,double weight,bool exact)
        {
            int d=path.Length;
            var f=new double[(d-2)*(exact?3:2)+1];
            if(exact){
                Tour r=Patch(x,true);if(r==null)return null;
                for(int i=1;i<d-1;i++){
                    Passage p=r.Stops[i];
                    V3 diff=r.Legs[i].Start-p.Body.At(p.Exit).V-p.Out.V;
                    f[3*i-3]=diff.X;f[3*i-2]=diff.Y;f[3*i-1]=diff.Z;
                }
                f[f.Length-1]=weight*(r.First+r.Last);
            }else{
                if(Seed(x)>=bad)return null;
                for(int i=1;i<d-1;i++){
                    V3 u=incoming[i-1],v=outgoing[i];
                    double max=2*Math.Asin(1/(1+(path[i].Safe+500)*u.Dot(u)/path[i].Mu));
                    f[2*i-2]=v.Len-u.Len;
                    f[2*i-1]=Math.Sqrt(v.Len*u.Len)*Math.Max(0,Angle(u,v)-max);
                }
                double vc=TransferMath.Circular(Home.Mu,Park);
                V3 depart=outgoing[0];
                double e=1+Park*depart.Dot(depart)/Home.Mu;
                double sin2=depart.Unit.Z*depart.Unit.Z/Math.Max(1e-12,1-1/(e*e));
                double vp=Math.Sqrt(2*vc*vc+depart.Dot(depart));
                f[f.Length-1]=weight*(Math.Sqrt(vp*vp+vc*vc-2*vp*vc*Math.Sqrt(Math.Max(0,1-sin2)))+
                    TransferMath.ExcessBurn(Goal.Mu,Capture,incoming[d-2].Len));
            }
            return f;
        }
        static double Norm2(double[] a)
        {
            if(a==null)return bad;
            double sum=0;foreach(double x in a)sum+=x*x;
            return TransferMath.Valid(sum)?sum:bad;
        }
        internal static double[] Direction(double[,] jac,double[] f,double[] x,double[] max,double damping)
        {
            int n=x.Length;
            var m=new double[n,n+1];var delta=new double[n];
            // Freeze only the bounds that point outwards, then re-solve the reduced system.
            var active=new bool[n];
            for(int pass=0;pass<=n;pass++){
                for(int i=0;i<n;i++){
                    for(int j=0;j<=n;j++){
                        double v=0;
                        if(!active[i]&&(j==n||!active[j])){
                            for(int k=0;k<f.Length;k++)v+=jac[k,i]*(j==n?-f[k]:jac[k,j]);
                        }
                        m[i,j]=v;
                    }
                    m[i,i]+=damping*Math.Max(100,m[i,i]);
                }
                for(int i=0;i<n;i++){
                    if(!(m[i,i]>0))return null;
                    for(int j=i+1;j<n;j++){
                        double c=m[j,i]/m[i,i];
                        for(int k=i+1;k<=n;k++)m[j,k]-=c*m[i,k];
                    }
                }
                bool changed=false;
                for(int i=n-1;i>=0;i--){
                    double z=m[i,n];
                    for(int j=i+1;j<n;j++)z-=m[i,j]*delta[j];
                    delta[i]=z/m[i,i];
                    if(max[i]>0&&!active[i]&&((x[i]<1e-10&&delta[i]<0)||(x[i]>max[i]-1e-10&&delta[i]>0))){
                        active[i]=true;changed=true;
                    }
                }
                if(!changed)return delta;
            }
            return null;
        }
        double[] Relax(double[] seed,double weight,int iterations,bool exact)
        {
            int n=seed.Length,d=path.Length;
            double[] x=(double[])seed.Clone(),max=new double[n];
            for(int j=0;j<n;j++){
                if(j<d)max[j]=(j>0&&j<d-1)?1.8:1;
                else if((j-d)%2==0){
                    World w=path[1+(j-d)/2];max[j]=Math.Log(.48*w.Soi/(w.Safe+500));
                }
            }
            double[] f=Residual(x,weight,exact);
            double value=Norm2(f),lambda=.002;
            if(f==null)return x;
            var jac=new double[f.Length,n];
            for(int iter=0;iter<iterations&&!Cancel&&value>1e-14;iter++){
                for(int j=0;j<n;j++){
                    double old=x[j],h=j<d?2e-7:1e-5;
                    if(max[j]>0&&old+h>max[j])h=-h;
                    x[j]=old+h;var perturbed=Residual(x,weight,exact);x[j]=old;
                    for(int k=0;k<f.Length;k++)jac[k,j]=perturbed==null?0:(perturbed[k]-f[k])/h;
                }
                bool accepted=false;
                for(int i=0;i<9&&!Cancel;i++){
                    var delta=Direction(jac,f,x,max,lambda);
                    if(delta==null)break;
                    var trial=new double[n];
                    double factor=1;
                    for(int j=0;j<n;j++)factor=Math.Max(factor,Math.Abs(delta[j])/(j<d?.065:.8));
                    for(int j=0;j<n;j++){
                        trial[j]=x[j]+delta[j]/factor;
                        if(max[j]>0)trial[j]=Math.Max(0,Math.Min(max[j],trial[j]));
                    }
                    var g=Residual(trial,weight,exact);
                    double next=Norm2(g);
                    if(next<value){
                        accepted=true;x=trial;f=g;
                        double improvement=value-next;value=next;
                        lambda=Math.Max(1e-10,lambda*.25);
                        if(improvement<1e-10*Math.Max(1,value))return x;
                        break;
                    }
                    lambda*=6;
                }
                if(!accepted)break;
            }
            return x;
        }
        void DeepReturn()
        {
            int d=path.Length;
            for(int j=1;j<d;j++)scale[j]=.5*TransferMath.Period(Mu,.5*(path[j-1].A+path[j].A));
            var seeds=new List<Tour>();
            var sample=new Random(917);
            double cap=bad;
            foreach(Tour r in Results)if(r.Legs.Length==1)cap=Math.Min(cap,1.65*r.Total);
            const int attempts=1600;
            for(int pass=0;pass<attempts&&!Cancel;pass++){
                Progress=40+42*pass/attempts;
                var x=new double[d];
                for(int j=0;j<d;j++)x[j]=sample.NextDouble();
                x=Relax(x,.13,26,false);
                if(Seed(x)>cap)continue;
                x=Relax(x,.01,15,false);
                Tour candidate=Patch(x);
                if(candidate==null)continue;
                if(seeds.Exists(r=>Math.Abs(r.Depart-candidate.Depart)<.0011*Home.Period&&
                    Math.Abs(r.Arrival-candidate.Arrival)<.011*Home.Period&&r.Trim<=candidate.Trim+10))continue;
                seeds.Add(candidate);
            }
            seeds.Sort((a,b)=>(a.Trim+.7*a.Total).CompareTo(b.Trim+.7*b.Total));
            int length=Math.Min(40,seeds.Count);
            for(int i=0;i<length&&!Cancel;i++){
                Progress=82+18*i/length;
                Results.Add(seeds[i]);
                Ballistic(seeds[i]);
            }
            if(!Cancel)Progress=100;
        }
        void Ballistic(Tour seed)
        {
            if(seed==null||Cancel)return;
            double[] x=Variables(seed);
            foreach(double w in new[]{.15,.035,.003,0}){
                x=Relax(x,w,22,true);
                Tour t=Patch(x,true);
                if(t!=null)Results.Add(t);
            }
        }
    }
}
