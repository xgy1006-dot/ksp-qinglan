using QingLan.Transfers;
using System;
using UnityEngine;

namespace QingLan
{
    public sealed partial class FlightPanel
    {
        static readonly Color Navy=new Color32(13,23,35,248), Surface=new Color32(29,47,64,255),
            Aqua=new Color32(89,229,205,255), Pale=new Color32(229,241,250,255),
            Muted=new Color32(163,187,207,255), Amber=new Color32(255,194,100,255);
        ScreenLayout layout;
        Rect previousFlight,previousTransfer;
        bool Launcher(float y,float width,string title,bool accent=false)
        {
            return Key(14+layout.Area.x/layout.Scale,y+layout.Area.y/layout.Scale,width,30,title,accent);
        }
        GUIStyle text;
        Font face;
        bool fine;
        Aerodynamics loads;
        float nextSample;
        void InitGui()
        {
            if(text!=null) return;
            face=Font.CreateDynamicFontFromOSFont(new string[]{"Microsoft YaHei","SimHei","Arial"},15);
            text=new GUIStyle(GUI.skin.label);
            if(face!=null)text.font=face;
            text.clipping=TextClipping.Clip;
            text.padding=new RectOffset(0,0,0,0);
        }
        void Box(float x,float y,float w,float h,Color color)
        {
            Color before=GUI.color;
            GUI.color=color;
            GUI.DrawTexture(layout.Pixels(x,y,w,h),Texture2D.whiteTexture);
            GUI.color=before;
        }
        void Label(float x,float y,float w,float h,string s,int size,Color c,TextAnchor align=TextAnchor.MiddleLeft)
        {
            text.fontSize=Math.Max(1,Mathf.RoundToInt(size*layout.Scale));
            text.normal.textColor=c;
            text.alignment=align;
            GUI.Label(layout.Pixels(x,y,w,h),s,text);
        }
        bool Key(float x,float y,float w,float h,string s,bool accent=false)
        {
            Rect r=layout.Pixels(x,y,w,h);
            bool over=r.Contains(Event.current.mousePosition);
            Color bg=accent?Aqua:Surface;
            Box(x,y,w,h,over?Color.Lerp(bg,Color.white,.18f):bg);
            Label(x,y,w,h,s,14,accent?Navy:Pale,TextAnchor.MiddleCenter);
            return GUI.Button(r,GUIContent.none,GUIStyle.none);
        }
        void Value(float x,float y,string title,string value)
        {
            Label(x,y,146,18,title,12,Muted);
            Label(x,y+17,146,29,value,18,Pale);
        }
        void OnGUI()
        {
            if(hidden || ship==null || ship.ReferenceTransform==null || FlightDriver.Pause) return;
            if(Screen.width<1 || Screen.height<1)return;
            layout=new ScreenLayout(Screen.width,Screen.height,Screen.safeArea,GameSettings.UI_SCALE);
            DrawTransfers();
            if(queue!=null || MapView.MapIsEnabled || transferOpen || !InAir(ship)) return;
            if(!visible && !hasSplit && ship.vesselType!=VesselType.Plane) return;
            InitGui();
            if(!visible)
            {
                if(Launcher(134,145,hasSplit && Running && Snapshot.Rudder?"青岚 · 增稳开  F8":"青岚飞控  F8")) visible=true;
                return;
            }
            window=layout.Place(window,previousFlight,335,!hasSplit?448:522);
            previousFlight=layout.Area;
            if(Time.unscaledTime>=nextSample){
                nextSample=Time.unscaledTime+.15f;
                loads=Aerodynamics.ReadForces(ship);
            }
            window=GUI.Window(GetInstanceID(),window,Draw,"",GUIStyle.none);
        }
        void Draw(int id)
        {
            var view=Snapshot;
            var c=Running&&view.Holding?view:null;
            bool rudderEnabled=Running&&view.Rudder,stickHold=Running&&view.Stabilized;
            var x=WingSensors.Read(ship);
            string block=WingSensors.Block(ship,x,c!=null);
            Box(0,0,335,!hasSplit?448:522,Navy);
            Box(0,0,335,3,c!=null?Aqua:Muted);
            Label(15,6,200,30,"青岚   /   飞行控制",16,Pale);
            if(c==null && Key(261,8,60,25,"收起"))visible=false;
            Label(15,36,310,24,block??(stickHold && c==null?"手飞增稳 · 保持俯仰和坡度":Running?view.Status:status),14,block!=null?Amber:Aqua);
            Box(15,64,305,1,Surface);
            Value(15,72,"海拔   m",x.Alt.ToString("N0"));
            Value(174,72,"机头航向   °",Guidance.Wrap(Math.Round(x.Heading,1)).ToString("000.0"));
            Value(15,120,"地速   m/s",x.Speed.ToString("F1"));
            Value(174,120,"升降率   m/s",x.Climb.ToString("+0.0;-0.0;0.0"));
            Label(15,170,310,23,string.Format("俯仰 {0:F1}°     坡度 {1:F1}°     迎角 {2}",x.Pitch,x.Bank,x.Speed<5?"—":x.Alpha.ToString("F1")+"°"),13,Muted);
            Label(15,193,310,23,string.Format("离地 {0:N0} m      动压 {1:F1} kPa",x.Agl,x.Q),13,Muted);
            Box(15,222,305,1,Surface);
            if(c==null)
            {
                Label(15,231,309,24,"接通时锁定当前海拔，油门由你控制",14,Pale);
                Label(15,257,309,24,"定高改平会保持机翼水平",13,Muted);
                bool enabled=GUI.enabled;
                GUI.enabled=enabled && block==null;
                if(Key(15,290,146,36,"定高改平"))Capture(false);
                if(Key(174,290,146,36,"定高 + 航向",block==null))Capture(true);
                GUI.enabled=enabled;
                Label(15,331,308,25,"F8 显示或收起   ·   接通后按 F8 断开",12,Muted);
            }
            else
            {
                if(Key(242,8,78,25,fine?"小步长":"大步长")) fine=!fine;
                Label(15,230,162,28,"海拔   "+c.TargetAlt.ToString("N0")+" m",15,Aqua);
                int d=fine?10:100;
                if(Key(178,230,68,28,"−"+d)) director.Command("alt",-d);
                if(Key(252,230,68,28,"+"+d)) director.Command("alt",d);
                if(c.Turn)
                {
                    Label(15,264,162,28,"航向   "+Guidance.Wrap(Math.Round(c.TargetHeading,1)).ToString("000.0")+"°",15,Aqua);
                    int h=fine?1:10;
                    if(Key(178,264,68,28,"−"+h+"°")) director.Command("heading",-h);
                    if(Key(252,264,68,28,"+"+h+"°")) director.Command("heading",h);
                }
                else Label(15,264,290,28,"机翼改平   /   目标坡度 0°",14,Aqua);
                if(Key(15,299,305,32,"断开飞控    F8"))Abort();
                Label(15,334,310,24,"俯仰或滚转输入断开   ·   注意地形和速度",12,Amber);
            }

            Box(15,365,305,1,Surface);
            Label(15,370,310,23,string.Format("航迹 {0:000.0}°    M {1:F2}    ρ {2:F3} kg/m³",loads.Track,loads.Mach,loads.Rho),13,Muted);
            Label(15,393,310,23,string.Format("估算法向力 {0:F1} kN   阻力 {1:F1} kN",loads.Lift,loads.Drag),14,Pale);
            Label(15,416,312,22,string.Format("机体 {0:F1}   翼面 {1:F1}   推力 {2:F1} kN",loads.BodyDrag,loads.SurfaceDrag,loads.Thrust),13,Muted);
            if(hasSplit)
            {
                Box(15,445,305,1,Surface);
                Label(15,450,202,28,string.Format("开裂舵   侧滑 {0:F2}°",view.Beta),14,Aqua);
                if(Key(217,451,103,26,rudderEnabled?"关闭增稳":preset?"启用增稳":"启用开裂舵"))
                {
                    if(rudderEnabled)Abort();else Wing(false,false,true);
                }
                if(!preset&&!rudderEnabled)Label(15,482,310,22,"仅接管四片专用舵，先确认左右与反向展开。",12,Amber);
                else Label(15,482,310,22,string.Format("左 {0:F1}°      右 {1:F1}°      A / D 偏航",view.Left,view.Right),13,Pale);
                Box(15,507,305,4,Surface);
                Box(166-(float)view.Left*18,507,(float)view.Left*18,4,Amber);
                Box(168,507,(float)view.Right*18,4,Aqua);
            }
            GUI.DragWindow(layout.Pixels(0,0,251,35));
        }
    }
}
