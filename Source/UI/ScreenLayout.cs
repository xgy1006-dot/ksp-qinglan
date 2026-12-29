using System;
using UnityEngine;

namespace QingLan
{
    // Compute UI geometry in the current game's pixel coordinates. The OS
    // desktop may span monitors of unrelated resolutions and scale factors.
    internal struct ScreenLayout
    {
        internal readonly Rect Area;
        internal readonly float Scale;
        internal ScreenLayout(int width,int height,Rect safe,float preference,bool wide=false)
        {
            float left=Math.Max(0,safe.xMin),right=Math.Min(width,safe.xMax);
            float top=Math.Max(0,height-safe.yMax),bottom=Math.Min(height,height-safe.yMin);
            if(right<=left || bottom<=top){left=top=0;right=width;bottom=height;}
            float w=right-left,h=bottom-top;
            Area=new Rect(left,top,w,h);
            float density=Math.Max(1f,Math.Min(w/1366f,h/1080f));
            float wanted=density*(preference>0?Math.Max(.8f,Math.Min(2f,preference)):1f);
            // Keep the entire 456 x 590 transfer panel accessible.
            Scale=Math.Min(wanted,wide?Math.Min(w/870f,h/646f):Math.Min(w/472f,h/616f));
        }
        internal Rect Pixels(float x,float y,float width,float height)
        {
            return new Rect(x*Scale,y*Scale,width*Scale,height*Scale);
        }
        internal Rect Place(Rect window,Rect previous,float width,float height)
        {
            float w=width*Scale,h=height*Scale;
            float dx=Math.Max(0,Area.width-w),dy=Math.Max(0,Area.height-h);
            float x,y;
            if(previous.width<=0 || previous.height<=0){
                x=window.x*Scale;y=window.y*Scale;
            }else{
                x=(window.x-previous.x)*dx/Math.Max(1,previous.width-window.width);
                y=(window.y-previous.y)*dy/Math.Max(1,previous.height-window.height);
            }
            return new Rect(Area.x+Math.Max(0,Math.Min(dx,x)),Area.y+Math.Max(0,Math.Min(dy,y)),w,h);
        }
    }
}
