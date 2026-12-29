using System;
using System.IO;

namespace QingLan.Transfers
{
    // Mission data only. No KSP objects, callbacks or serialized types from saves.
    internal sealed class NavRecord
    {
        internal string Vessel,Body,Phase;
        internal uint Control;
        internal int Parts,Stage,Leg,Course,Moon;
        internal double UT,Wake,Deadline,Mass,Used,Ascent,CentralMu,LocalMu,Second;
        internal bool Split,Sas;
        internal string Gimbals="";
        internal V3 Impulse;
        internal State Snapshot;
        internal Tour Route;
        internal DeparturePlan Pending;
        static void SaveBurns(BinaryWriter w,DeparturePlan p){
            w.Write(p.Count);w.Write(p.Index);
            for(int i=p.Index;i<p.Count;i++){
                var burn=p.Burns[i];
                w.Write(burn.Start);Write(w,burn.Impulse);w.Write(burn.Duration);
                Write(w,p.Starts[i]);
                if(i+1<p.Count){w.Write(p.Pe[i]);w.Write(p.Ap[i]);}
            }
        }
        static DeparturePlan LoadBurns(BinaryReader r,Tour route,double wake){
            int n=r.ReadInt32(),index=r.ReadInt32();
            if(n<2||n>DeparturePlan.MaxBurns||index<1||index>=n)throw new InvalidDataException("离轨序号异常");
            var p=new DeparturePlan{Index=index,Burns=new FiniteBurn[n],Starts=new State[n],Pe=new double[n-1],Ap=new double[n-1]};
            double last=wake-route.Depart-60;
            for(int i=index;i<n;i++){
                var b=p.Burns[i]=new FiniteBurn{Start=r.ReadDouble(),Impulse=Vector(r),Duration=r.ReadDouble()};
                var a=p.Starts[i]=Read(r);
                if(!(b.Start>=last+239.99&&b.Start<500&&b.Duration>0&&b.Duration<1000&&b.Impulse.Len>0&&b.Impulse.Len<route.First+100&&
                    a.R.Len>route.Stops[0].Body.Safe&&a.R.Len<route.Stops[0].Radius*1.25&&a.V.Len>0&&a.V.Len<100000))throw new InvalidDataException("点火断点异常");
                if(i+1<n){
                    p.Pe[i]=r.ReadDouble();p.Ap[i]=r.ReadDouble();
                    if(!(p.Pe[i]>route.Stops[0].Body.Safe&&p.Ap[i]>p.Pe[i]&&p.Ap[i]<DeparturePlan.Ceiling(route.Stops[0])))throw new InvalidDataException("中间轨道异常");
                }
                last=b.Start+b.Duration;
            }
            return p;
        }
        internal bool Fits(string vessel,string body,uint control,int parts,int stage,double mass,double ut,State now)
        {
            if(vessel!=Vessel||body!=Body||control!=Control||parts!=Parts||stage!=Stage||
               !(Math.Abs(mass-Mass)<.002&&ut>=UT-.1&&ut+5<Wake))return false;
            var coast=new CoastArc(Snapshot,LocalMu);
            State expected=coast.At(ut-UT);
            return (expected.R-now.R).Len<Math.Max(250,now.R.Len*1e-7)&&(expected.V-now.V).Len<.15;
        }
        static void Write(BinaryWriter w,V3 v){w.Write(v.X);w.Write(v.Y);w.Write(v.Z);}
        static void Write(BinaryWriter w,State s){Write(w,s.R);Write(w,s.V);}
        static V3 Vector(BinaryReader r){return new V3(r.ReadDouble(),r.ReadDouble(),r.ReadDouble());}
        static State Read(BinaryReader r){return new State(Vector(r),Vector(r));}
        static void Stops(BinaryWriter w,Passage[] stops)
        {
            w.Write(stops.Length);
            foreach(var p in stops){
                var b=p.Body;
                w.Write(b.Name);w.Write(b.Mu);w.Write(b.Radius);w.Write(b.Safe);w.Write(b.Soi);
                w.Write(b.Epoch);Write(w,b.At(b.Epoch));
                w.Write(p.Entry);w.Write(p.Peri);w.Write(p.Exit);w.Write(p.Radius);w.Write(p.Turn);
                Write(w,p.In);Write(w,p.Out);
            }
        }
        static Passage[] Stops(BinaryReader r,double mu,bool moons)
        {
            int n=r.ReadInt32();
            if(moons?n<0||n>2:n<2||n>5)throw new InvalidDataException();
            var a=new Passage[n];
            for(int i=0;i<n;i++){
                var w=new World(r.ReadString(),r.ReadDouble(),r.ReadDouble(),r.ReadDouble(),r.ReadDouble(),mu,r.ReadDouble(),Read(r));
                a[i]=new Passage{Body=w,Entry=r.ReadDouble(),Peri=r.ReadDouble(),Exit=r.ReadDouble(),
                    Radius=r.ReadDouble(),Turn=r.ReadDouble(),In=Read(r),Out=Read(r)};
                if(!(a[i].Radius>=w.Safe-1&&a[i].Radius<w.Soi))throw new InvalidDataException();
            }
            return a;
        }
        internal string Pack()
        {
            using(var buf=new MemoryStream())
            using(var w=new BinaryWriter(buf)){
                w.Write(Pending!=null&&Pending.Starts!=null?3:Route.CaptureAp==0?1:2);w.Write(Vessel);w.Write(Body);w.Write(Phase);
                w.Write(Control);w.Write(Parts);w.Write(Stage);w.Write(Leg);w.Write(Course);w.Write(Moon);
                w.Write(UT);w.Write(Wake);w.Write(Deadline);w.Write(Mass);w.Write(Used);w.Write(Ascent);
                w.Write(CentralMu);w.Write(LocalMu);w.Write(Second);w.Write(Split);w.Write(Sas);w.Write(Gimbals);Write(w,Impulse);Write(w,Snapshot);
                w.Write(Route.First);w.Write(Route.Last);w.Write(Route.Trim);Write(w,Route.DepartureAxis);
                Stops(w,Route.Stops);Stops(w,Route.Moons);
                foreach(double d in Route.Corrections)w.Write(d);
                if(Pending!=null&&Pending.Starts!=null){w.Write(Route.CaptureAp);SaveBurns(w,Pending);}
                else if(Route.CaptureAp!=0)w.Write(Route.CaptureAp);
                return BitConverter.ToString(buf.ToArray()).Replace("-","");
            }
        }
        internal static NavRecord Unpack(string text)
        {
            if(string.IsNullOrEmpty(text)||text.Length>32768||text.Length%2!=0)throw new InvalidDataException();
            byte[] data=new byte[text.Length/2];
            for(int i=0;i<data.Length;i++)data[i]=Convert.ToByte(text.Substring(2*i,2),16);
            using(var buf=new MemoryStream(data))
            using(var r=new BinaryReader(buf)){
                int version=r.ReadInt32();if(version<1||version>3)throw new InvalidDataException();
                var c=new NavRecord{Vessel=r.ReadString(),Body=r.ReadString(),Phase=r.ReadString(),Control=r.ReadUInt32(),
                    Parts=r.ReadInt32(),Stage=r.ReadInt32(),Leg=r.ReadInt32(),Course=r.ReadInt32(),Moon=r.ReadInt32(),
                    UT=r.ReadDouble(),Wake=r.ReadDouble(),Deadline=r.ReadDouble(),Mass=r.ReadDouble(),
                    Used=r.ReadDouble(),Ascent=r.ReadDouble(),CentralMu=r.ReadDouble(),LocalMu=r.ReadDouble(),
                    Second=r.ReadDouble(),Split=r.ReadBoolean(),Sas=r.ReadBoolean(),Gimbals=r.ReadString(),Impulse=Vector(r),Snapshot=Read(r)};
                var t=c.Route=new Tour{First=r.ReadDouble(),Last=r.ReadDouble(),Trim=r.ReadDouble(),DepartureAxis=Vector(r)};
                t.Stops=Stops(r,c.CentralMu,false);
                int n=t.Stops.Length-1;
                t.Moons=Stops(r,t.Stops[n].Body.Mu,true);
                t.Legs=new Arc[n];t.Corrections=new double[n];
                for(int i=0;i<n;i++)t.Corrections[i]=r.ReadDouble();
                if(version>=2){
                    t.CaptureAp=r.ReadDouble();
                    if(!(version==3&&t.CaptureAp==0)&&!(t.Stops[n].Body.Name=="Jool"&&t.CaptureAp>1.1*t.Stops[n].Radius&&
                       t.CaptureAp<t.Stops[n].Body.Soi&&t.Last>0))throw new InvalidDataException();
                }
                if(version==3){
                    if(c.Phase!="Kick"||!c.Split)throw new InvalidDataException("分次离轨阶段不符");
                    c.Pending=LoadBurns(r,t,c.Wake);
                }else if(c.Phase=="Second"){
                    if(!c.Split||!(c.Second>c.Wake+40&&c.Second<t.Depart+500&&c.Impulse.Len>0&&c.Impulse.Len<t.First+100))
                        throw new InvalidDataException("旧二段记录不可恢复");
                    c.Pending=new DeparturePlan{Index=1,Burns=new[]{null,new FiniteBurn{Start=c.Second-t.Depart,Impulse=c.Impulse}}};
                }else if(c.Phase=="Kick")throw new InvalidDataException("缺少多段点火记录");
                if(!(buf.Position==buf.Length&&t.Total>0&&c.Leg>=0&&c.Leg<n&&c.Moon>=0&&c.Moon<=t.Moons.Length&&
                   c.Course>=0&&c.Course<=3&&c.Wake>c.UT&&c.LocalMu>0&&c.CentralMu>0))throw new InvalidDataException();
                return c;
            }
        }
    }
}
