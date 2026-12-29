using UnityEngine;
using System;
using System.Reflection;
using System.IO;
using System.Runtime.CompilerServices;
using QingLan;

class LayoutChecks
{
    static void Main(string[] args)
    {
        AppDomain.CurrentDomain.AssemblyResolve+=(sender,e)=>{
            string name=new AssemblyName(e.Name).Name;
            return name=="UnityEngine.CoreModule"?Assembly.LoadFrom(Path.Combine(args[0],name+".dll")):null;
        };
        Run();
    }
    static void Verify(bool ok){if(!ok)throw new Exception("Screen layout check failed");}
    [MethodImpl(MethodImplOptions.NoInlining)]
    static void Run()
    {
        int[,] sizes={{800,600},{1024,768},{1280,720},{1366,768},{1440,900},{1600,900},
            {1920,1080},{2560,1440},{3840,2160}};
        int cases=0;
        foreach(float scale in new[]{.8f,1f,1.25f,1.5f,2f}){
            foreach(bool inset in new[]{false,true}){
                Rect last=new Rect(),win=new Rect(22,76,456,590);
                for(int i=0;i<sizes.GetLength(0);i++){
                    int w=sizes[i,0],h=sizes[i,1];
                    var ui=new ScreenLayout(w,h,inset?new Rect(25,6,w-40,h-18):new Rect(0,0,w,h),scale);
                    win=ui.Place(win,last,456,590);last=ui.Area;
                    Verify(ui.Scale>0&&win.xMin>=last.xMin-.01f&&win.yMin>=last.yMin-.01f&&
                        win.xMax<=last.xMax+.01f&&win.yMax<=last.yMax+.01f);
                    Rect stop=ui.Pixels(15,523,426,42);
                    Verify(stop.xMax<=win.width && stop.yMax<=win.height);
                    Rect edge=ui.Place(new Rect(10000,10000,335,522),last,335,522);
                    Verify(Math.Abs(edge.xMax-last.xMax)<.01 && Math.Abs(edge.yMax-last.yMax)<.01);
                    if(w==1920&&scale==1&&!inset)Verify(ui.Scale==1);
                    if(w==3840&&scale==1&&!inset)Verify(ui.Scale==2);
                    win.x=last.xMax-win.width;win.y=last.yMax-win.height;
                    var wide=new ScreenLayout(w,h,last,scale,true);
                    Rect assist=wide.Place(new Rect(33,54,850,624),new Rect(),850,624);
                    Verify(assist.xMin>=last.xMin-.01&&assist.xMax<=last.xMax+.01&&
                        assist.yMin>=last.yMin-.01&&assist.yMax<=last.yMax+.01);
                    cases++;
                }
            }
        }
        Console.WriteLine("PASS "+cases+" flight, transfer and multi-assist layout cases incl 1080p, 4K, insets and UI scaling");
    }
}
