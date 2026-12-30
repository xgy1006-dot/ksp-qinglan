using System;
using System.IO;
using System.Text;
using System.Security.Cryptography;
using System.Collections.Generic;

namespace QingLan.Diagnostics
{
    internal sealed class SessionFiles:IDisposable {
        const string Help=@"青岚飞行黑匣子 v1 · 时间均为 UTC，latest.txt 为最近目录名
飞行时按右 Ctrl + 分号 (;) 标记问题。marks 为手动现场及截图，incidents 为自动现场。
先读 summary.txt。telemetry.csv 是定时状态，events.log 是事件和错误，previous 为上一段。
meta.txt 是版本及环境。最多保留 12 次普通会话，有现场的不会自动清理，请自行移走重要证据。
退出后压缩该次目录，另附 KSP.log、必要时 Player.log 和操作步骤。仅本地保存，不自动上传。
公开前检查截图、存档名、路径、用户名、模组与异常内容，勿公开私人存档或令牌。
在本目录新建 disabled.flag 后重新进入飞行可关闭。";
        const string Owner=".qinglan-session-v1";
        const int Segment=8*1024*1024;
        readonly string dir;
        readonly Recent events=new Recent(1800,1000000),rows=new Recent(500,1200000);
        StreamWriter log,telemetry;
        readonly Dictionary<string,double> images=new Dictionary<string,double>();
        static readonly UTF8Encoding Utf=new UTF8Encoding(false);
        static string Digest(string file){
            try{
                using(var stream=File.OpenRead(file))
                using(var sha=SHA256.Create())
                    return stream.Length+" bytes SHA256="+BitConverter.ToString(sha.ComputeHash(stream)).Replace("-","");
            }catch{return "unknown";}
        }
        static bool Link(string p){return (File.GetAttributes(p)&FileAttributes.ReparsePoint)!=0;}
        static long Size(string p){
            long bytes=0;
            foreach(string f in Directory.GetFiles(p))if(!Link(f))bytes+=new FileInfo(f).Length;
            foreach(string child in Directory.GetDirectories(p))if(!Link(child))bytes+=Size(child);
            return bytes;
        }
        // Never recursively delete a directory or touch a live, unrecognised or marked session.
        internal static void Prune(string root,int keep,long quota){
            var dirs=Directory.GetDirectories(root);
            Array.Sort(dirs,StringComparer.Ordinal);
            var removable=new List<string>();long bytes=0;
            foreach(var p in dirs){
                if(Link(p)||!File.Exists(Path.Combine(p,Owner)))continue;
                bytes+=Size(p);
                if(!File.Exists(Path.Combine(p,"closed.txt"))||File.Exists(Path.Combine(p,"protected.flag")))continue;
                bool plain=true;
                foreach(string child in Directory.GetDirectories(p))
                    if(Path.GetFileName(child)!="marks"||Link(child)||Directory.GetFileSystemEntries(child).Length>0)plain=false;
                foreach(string f in Directory.GetFiles(p)){
                    switch(Path.GetFileName(f)){
                        case Owner:case "meta.txt":case "events.log":case "telemetry.csv":case "closed.txt":
                        case "previous-events.log":case "previous-telemetry.csv":break;
                        default:plain=false;break;
                    }
                    if(Link(f))plain=false;
                }
                if(plain)removable.Add(p);
            }
            for(int i=0;i<removable.Count&&(removable.Count-i>=keep||bytes>=quota);i++){
                string p=removable[i];bytes-=Size(p);
                foreach(string f in Directory.GetFiles(p))File.Delete(f);
                foreach(string child in Directory.GetDirectories(p))Directory.Delete(child);
                Directory.Delete(p);
            }
            if(bytes>=quota)throw new IOException("诊断目录已满，请移走已标记的会话");
        }
        internal SessionFiles(string path){dir=path;}
        internal bool Open(string meta,string dll){
            string root=Path.GetDirectoryName(dir);
            Directory.CreateDirectory(root);
            if(File.Exists(Path.Combine(root,"disabled.flag")))return false;
            lock(typeof(SessionFiles)){
                Prune(root,12,1024L*1024*1024);
                if(Directory.Exists(dir))throw new IOException("session already exists");
                Directory.CreateDirectory(Path.Combine(dir,"marks"));
                File.WriteAllText(Path.Combine(dir,Owner),"1");
                if(!File.Exists(Path.Combine(root,"README.md")))File.WriteAllText(Path.Combine(root,"README.md"),Help,Encoding.UTF8);
                File.WriteAllText(Path.Combine(root,"latest.txt"),Path.GetFileName(dir),Utf);
            }
            log=OpenSegment("events.log",false);
            telemetry=OpenSegment("telemetry.csv",true);
            File.WriteAllText(Path.Combine(dir,"meta.txt"),meta+"\ndll="+dll+"\ndllDigest="+Digest(dll)
                +"\nphysicsCfg="+Digest(Path.Combine(Path.GetDirectoryName(root),"Physics.cfg"))+"\n",Utf);
            return true;
        }
        StreamWriter OpenSegment(string name,bool csv){
            string p=Path.Combine(dir,name);
            if(File.Exists(p)){
                string prev=Path.Combine(dir,"previous-"+name);
                if(File.Exists(prev))File.Delete(prev);
                File.Move(p,prev);
            }
            var writer=new StreamWriter(p,false,Utf,16384);
            if(csv)writer.WriteLine(FlightRecord.Header);
            return writer;
        }
        internal void Event(double t,string s){
            if(log.BaseStream.Position>=Segment){log.Dispose();log=OpenSegment("events.log",false);}
            log.WriteLine(s);events.Add(t,s);
        }
        internal void Sample(double t,string s){
            if(telemetry.BaseStream.Position>=Segment){telemetry.Dispose();telemetry=OpenSegment("telemetry.csv",true);}
            telemetry.WriteLine(s);rows.Add(t,s);
        }
        internal void Snapshot(double t,string id,string summary,string parts){
            File.WriteAllText(Path.Combine(dir,"protected.flag"),"1");
            string target=Path.Combine(dir,id);
            Directory.CreateDirectory(target);
            File.WriteAllText(Path.Combine(target,"events.log"),events.Read(t),Utf);
            File.WriteAllText(Path.Combine(target,"telemetry.csv"),FlightRecord.Header+Environment.NewLine+rows.Read(t),Utf);
            File.WriteAllText(Path.Combine(target,"parts.csv"),parts,Utf);
            File.WriteAllText(Path.Combine(target,"summary.txt"),summary+
                "\n现场文件：events.log, telemetry.csv, parts.csv\n另附本次 meta.txt、标记后的主日志及原始 KSP.log。",Encoding.UTF8);
            if(id.StartsWith("marks/",StringComparison.Ordinal))images.Add(id,t);
        }
        internal void Flush(double t,bool final){
            if(images.Count!=0)foreach(string id in new List<string>(images.Keys)){
                string png=Path.Combine(dir,id+".png");
                bool ok=File.Exists(png)&&new FileInfo(png).Length>8;
                if(!ok&&!final&&t-images[id]<12)continue;
                string msg=ok?"PNG "+Path.GetFileName(png):"PNG 未生成（超时或退出），请检查 events.log 和 KSP.log";
                File.AppendAllText(Path.Combine(dir,id,"summary.txt"),"\n"+msg,Encoding.UTF8);
                Event(t,DateTime.UtcNow.ToString("O")+" "+id+" "+msg);
                images.Remove(id);
            }
            telemetry.Flush();log.Flush();
        }
        internal void End(){
            string utc=DateTime.UtcNow.ToString("O");
            File.AppendAllText(Path.Combine(dir,"meta.txt"),"endUTC="+utc+"\n",Utf);
            File.WriteAllText(Path.Combine(dir,"closed.txt"),utc,Utf);
        }
        public void Dispose(){try{if(log!=null)log.Dispose();}finally{if(telemetry!=null)telemetry.Dispose();}}
    }
}
