using System;
using System.IO;
class ThermalChecks {
    static int Main(string[] args){
        bool dry=args.Length>1&&args[1]=="dry";
        bool drop=args.Length>1&&!dry;
        using(var log=new ThermalStream(args[0])){
            double t0=328563800;
            for(int i=0;i<16;i++)log.Event(t0,"part\t"+i+"\t"+(101+i)+"\t"+(i==2||i==3?"rtg":"part"));
            log.Event(t0,dry?"phase\t1\tVacuum":"phase\t1\tEntry");
            double[] a=log.Row;
            for(int k=0;k<=(dry?6250:29000);k++){
                double t=k*.02;
                if(drop&&k==4301)continue;
                a[0]=k;a[1]=t0+t;a[2]=a[5]=.02;a[6]=a[7]=1;a[11]=1;
                a[15]=dry?250000:185600+14400*Math.Pow((t-268)/188,2);
                a[18]=t-268;
                for(int i=0;i<16;i++){
                    int p=ThermalStream.Head+i*ThermalStream.Stride;
                    a[p]=101+i;a[p+1]=250;a[p+2]=!dry&&k==4300&&i==3?1440:280;
                    a[p+4]=a[p+5]=1200;a[p+11]=i==2||i==3?350:double.NaN;
                }
                log.Commit();
            }
            if(dry?log.Safety!=null:log.Safety==null||!log.Safety.Contains("104"))throw new Exception("missed one-step alarm");
            if((log.Problem!=null)!=drop)throw new Exception("live gap detection");
            log.Event(t0+(dry?125:580),"end\t"+(dry?"Vacuum":"Synthetic")+"\t"+log.Written+"\t"+log.Problem);
        }
        return 0;
    }
}
