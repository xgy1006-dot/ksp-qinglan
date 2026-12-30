using System;
using System.Collections.Generic;
using System.Globalization;
using System.Text;
using QingLan.Transfers;

namespace QingLan.Diagnostics
{
    // Value data only. Never hand Unity objects to the writer or the threaded log callback.
    internal struct FlightStamp {
        internal double Ut;
        internal int Frame,Physics;
        internal string Context;
        internal FlightStamp(double ut,int frame,int physics,string context){
            Ut=ut;Frame=frame;Physics=physics;Context=context;
        }
        internal string Format(DateTime utc){
            return string.Format(CultureInfo.InvariantCulture,"{0:O} UT={1:F3} frame={2} physics={3} {4}",
                utc,Ut,Frame,Physics,Context);
        }
    }
    internal static class FlightRecord {
        internal const string Fields="utc,ut,frame,physics,sample,scene,save,paused,warp,warpIndex,id,persistentId,vessel,type,situation,body,landed,packed,parts,crew,altitude,radar,surfaceSpeed,orbitSpeed,ap,pe,ecc,inc,period,massT,thrustKN,throttle,stage,lf,ox,mono,ec,lfFlow,oxFlow,monoFlow,ecFlow,rcs,sas,qx,qy,qz,qw,wx,wy,wz,target,targetType,hottest,heatRatio,qKPa,mach,density,g,reference";
        internal const string PlanFields="plan,state,index,total,step,phase,status,confirm,budget,cost,residual,command,firing,countdown,coastSeconds,angle,correction,alert,fault,peak,rows";
        internal const string Header=Fields+","+PlanFields;
        internal static string Clip(string text,int n){
            if(text==null)return "";
            return text.Length>n?text.Substring(0,n)+" [truncated]":text;
        }
        internal static string Line(string s){return Clip(s,4096).Replace("\r","").Replace("\n","\\n");}
        internal static string Csv(params object[] fields){
            var b=new StringBuilder(512);
            for(int i=0;i<fields.Length;i++){
                if(i!=0)b.Append(',');
                var v=fields[i];
                if(v==null)continue;
                string s=v as string;
                if(s==null)b.Append(Convert.ToString(v,CultureInfo.InvariantCulture));
                else b.Append('"').Append(Line(s).Replace("\"","\"\"")).Append('"');
            }
            return b.ToString();
        }
        internal static string Plan(FlightSnapshot s){
            if(s==null)s=new FlightSnapshot();
            return Csv(s.Plan,s.State,s.Index,s.Total,s.Step,s.Phase,s.Status,s.Confirm,s.Budget,s.Cost,s.Residual,
                s.Throttle,s.Firing,s.Countdown,s.CoastSeconds,s.Angle,s.Correction,s.AeroAlert,s.AeroFault,
                s.AeroPeak,s.Rows==null?"":string.Join(" | ",s.Rows));
        }
        internal static bool Incident(FlightSnapshot s){
            return s!=null&&(s.State==RunState.Stopped||s.State==RunState.Failed||s.AeroAlert||!string.IsNullOrEmpty(s.AeroFault));
        }
        internal static bool IsMark(bool rightControl,bool semicolonDown){return rightControl&&semicolonDown;}
        internal static bool Keep(string text,bool error){
            if(text!=null&&text.StartsWith("[QLSession]",StringComparison.Ordinal))return false;
            return error||text!=null&&(text.StartsWith("[QL",StringComparison.Ordinal)||text.StartsWith("[QingLan]",StringComparison.Ordinal));
        }
    }
    internal sealed class Recent {
        struct Item {internal double Time;internal string Text;}
        readonly Queue<Item> data=new Queue<Item>();
        readonly int count,capacity;
        int length;
        internal Recent(int maxRows,int chars){count=maxRows;capacity=chars;}
        internal void Add(double t,string s){
            if(s.Length>capacity)return;
            data.Enqueue(new Item{Time=t,Text=s});length+=s.Length;
            while(data.Count>count||length>capacity)length-=data.Dequeue().Text.Length;
        }
        internal string Read(double t){
            var b=new StringBuilder(length);
            foreach(var row in data)if(row.Time>=t-90)b.AppendLine(row.Text);
            return b.ToString();
        }
    }
}
