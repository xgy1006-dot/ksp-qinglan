using System;
using System.IO;
using System.Text;
using System.Globalization;

// Test-only. Fixed-width little-endian doubles. A single write represents one physics step.
// No Unity calls or allocation in Commit. Absence is NaN, never an invented zero.
internal sealed class ThermalStream : IDisposable
{
    internal const int Count=16;
    internal const string Frames="step ut dt fixedTime render fixedDt timeScale rate index packed analytic phase alert failed peak height airSpeed orbitalSpeed radialSpeed density qKPa noseDeg pitchAoA rollDeg qw qx qy qz wx wy wz pe ap sma ecc inc lan argPe trueAnomaly mass lf ox ec mono rcs sas wheelCount throttle shieldAnim shieldFace control orbitEpoch stage";
    internal const string Parts="id temp skin unexposed maxTemp skinMaxTemp mass resources thermalMass skinThermalMass shielded core exposedArea skinExposedArea radiativeArea convection radiation conduction internalFlux skinToInternal skinFlux exposedFlux wheelState wheelEnabled";
    internal static readonly int Head=Frames.Split(' ').Length,Stride=Parts.Split(' ').Length;
    internal readonly double[] Row=new double[Head+Stride*Count];
    readonly byte[] block;
    readonly StreamWriter events;
    readonly FileStream data;
    internal string Problem{get;private set;}
    internal string Safety{get;private set;}
    internal int Written{get;private set;}
    double last,step;
    internal ThermalStream(string dir){
        if(!BitConverter.IsLittleEndian||Directory.Exists(dir))throw new IOException("需要新的小端记录目录");
        Directory.CreateDirectory(dir);
        File.WriteAllText(Path.Combine(dir,"schema.txt"),Frames+"\n"+Parts+"\n",Encoding.ASCII);
        block=new byte[Row.Length*sizeof(double)];
        data=new FileStream(Path.Combine(dir,"physics.bin"),FileMode.CreateNew,FileAccess.Write,FileShare.Read,262144);
        try{events=new StreamWriter(Path.Combine(dir,"events.tsv"),false,new UTF8Encoding(false));}
        catch{data.Dispose();throw;}
    }
    internal void Issue(string reason){if(Problem==null)Problem=reason;}
    internal void Event(double ut,string text){
        events.WriteLine(ut.ToString("F6",CultureInfo.InvariantCulture)+"\t"+text);events.Flush();
    }
    internal void Commit(){
        double t=Row[1],dt=Row[2];
        if(!(t>0&&dt>0&&dt<.06&&Math.Abs(dt-Row[5])<.0001&&Row[6]==1&&Row[7]==1&&Row[8]==0&&Row[9]==0&&Row[10]==0))
            Issue("非固定 1×、打包或热积分状态异常");
        if(Written!=0&&(Row[0]!=step+1||Math.Abs(t-last-dt)>.001))Issue("物理步采样断档");
        for(int i=Head;i<Row.Length;i+=Stride){
            if(!(Row[i]>0&&Row[i+1]>0&&Row[i+2]>0&&Row[i+4]>0&&Row[i+5]>0))Issue("部件温度或标识缺失");
            if(Safety==null&&Math.Max(Row[i+1]/Row[i+4],Row[i+2]/Row[i+5])>=.78)
                Safety="物理步温限达到 78%，部件 "+Row[i].ToString("F0",CultureInfo.InvariantCulture);
        }
        if(Safety==null&&Row[15]<=200000&&(Row[20]>70||Row[21]>.035*180/Math.PI))
            Safety="物理步动压或迎风姿态越界";
        step=Row[0];last=t;
        Buffer.BlockCopy(Row,0,block,0,block.Length);
        data.Write(block,0,block.Length);
        if(++Written%50==0)data.Flush();
    }
    public void Dispose(){try{data.Dispose();}finally{events.Dispose();}}
}
