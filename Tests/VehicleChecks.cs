using System;
using System.IO;
using System.Linq;
using System.Text.RegularExpressions;
using QingLan.Transfers;
using E=QingLan.Transfers.Equipment;
class VehicleChecks
{
    static void Check(bool ok,string what){if(!ok)throw new Exception(what);}
    static void Equal(double a,double b,string what){Check(Math.Abs(a-b)<1e-7,what);}
    static void Main(){
        var d=new DriveModel{Mass=5};
        Check(d.Problem(.965)!=null,"no engine");
        foreach(int side in new[]{-1,1}){
            d.Engine(60,345,275);
            d.Nozzle(new V3(2*side,-4,0),new V3(0,1,0),60);
            double rate=60.0/345/9.80665;
            d.Feed(1,.90,.45*rate);
            d.Feed(2,1.10,.55*rate);
        }
        Equal(d.Budget,345*9.80665*Math.Log(5.0/3),"shared fuel");
        Equal(d.Fuel,2,"mass");
        Equal(d.LocalThrust,120*275.0/345,"local pressure");
        Equal(d.Offset,0,"balanced pair");
        Check(d.Problem(.999)==null,"available stage");
        d.Feed(3,0,.2);Check(d.Problem(.965)!=null,"empty supply");
        var other=new DriveModel{Mass=12};
        other.Engine(60,345,345);other.Engine(30,300,280);
        other.Nozzle(new V3(.3,0,0),new V3(0,1,0),90);
        Equal(other.Isp,90/(60.0/345+30.0/300),"flow weighting");
        Equal(other.Offset,.3,"off-axis motor");
        other.Feed(7,4,.2);other.Feed(8,.5,.1);Equal(other.Endurance,5,"limiting resource");
        other.Nozzle(new V3(),new V3(0,-1,0),10);
        Check(other.Problem(.965)!=null,"reversed engine");
        var invalid=new DriveModel{Mass=1};
        invalid.Engine(30,300,0);invalid.Nozzle(new V3(),new V3(0,1,0),30);
        invalid.Feed(1,10000,.2);
        Check(invalid.Problem(.999)!=null&&invalid.Budget==0,"invalid tank data");
        Console.WriteLine("PASS shared tanks, mixture bounds, mass, pressure, thrust offset, thrust orientation");
        int[] parent={-1,0,1,2,3,4},peer={-1,2,1,-1,-1,-1};
        var eq=new[]{E.Command,E.Port,E.Port,E.Command,E.Motor,E.Feet};
        int count;
        Check(ModuleTree.Identify(parent,peer,eq,out count)==2,"lander below");
        parent=new[]{1,2,3,4,5,-1};
        Check(ModuleTree.Identify(parent,peer,eq,out count)==2,"re-rooted");
        eq[0]|=E.Feet;
        Check(ModuleTree.Identify(parent,peer,eq,out count)<0&&count<0,"ambiguous feet");
        eq[0]=E.None;
        Check(ModuleTree.Identify(parent,peer,eq,out count)<0,"uncontrolled mother");
        parent[5]=1;Check(ModuleTree.Identify(parent,peer,eq,out count)<0,"cycle");
        Replay("Records/J5B/QLJ5B01/orbit.sfs",true);
        Replay("Records/Return/QLReturn01/livefinal.sfs",true);
        Replay("Records/Universal/munend.sfs",false);
        Replay("Records/Universal/kerbinend.sfs",false);
        Console.WriteLine("PASS tree structure, role selection, refusal and saved layouts");
    }
    // Read saved parent indices and module classes. The leg fixtures have
    // landing gear only. Port pairing is reconstructed from the adjacent pair.
    static void Replay(string file,bool expect){
        string text=File.ReadAllText(file).Replace("\r","");
        var raw=Regex.Matches(text,@"(?ms)^\t{3}PART\n\t{3}\{\n(.*?)^\t{3}\}").Cast<Match>().Select(m=>m.Groups[1].Value).ToArray();
        int n=raw.Length;
        Check(n>0,"missing fixture "+file);
        var parent=new int[n];var peer=new int[n];var eq=new E[n];
        for(int i=0;i<n;i++){
            string part=raw[i];
            int p=int.Parse(Regex.Match(part,@"parent = (\d+)").Groups[1].Value);
            parent[i]=i==p?-1:p;peer[i]=-1;
            if(part.Contains("name = ModuleCommand\n"))eq[i]|=E.Command;
            if(part.Contains("name = ModuleEngines"))eq[i]|=E.Motor;
            if(part.Contains("name = ModuleWheelBase\n"))eq[i]|=E.Feet;
            if(part.Contains("name = ModuleDockingNode\n"))eq[i]|=E.Port;
        }
        for(int i=0;i<n;i++){
            int p=parent[i];
            if(p>=0&&(eq[i]&eq[p]&E.Port)!=0){peer[i]=p;peer[p]=i;}
        }
        Check(peer.Count(x=>x>=0)==2,"adjacent pair");
        int count;int id=ModuleTree.Identify(parent,peer,eq,out count);
        Check(expect==(id>=0),"unexpected result "+file);
        if(expect){
            for(int extras=1;extras<=100;extras++){
                var pa=parent.Concat(Enumerable.Repeat(id,extras)).ToArray();
                var pp=peer.Concat(Enumerable.Repeat(-1,extras)).ToArray();
                var roles=eq.Concat(Enumerable.Repeat(E.None,extras)).ToArray();
                Check(ModuleTree.Identify(pa,pp,roles,out count)==id,"payload change");
            }
        }
        Console.WriteLine("PASS {0} parts={1} lander port={2}",file,n,id);
    }
}
