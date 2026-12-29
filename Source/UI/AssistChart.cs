using System;
using System.Collections.Generic;
using UnityEngine;
using QingLan.Transfers;

namespace QingLan
{
    // Parent equatorial projection. Cache a texture instead of issuing a draw call per segment.
    internal sealed class AssistChart
    {
        internal static readonly Color32[] Ink={new Color32(84,231,205,255),new Color32(255,194,100,255),
            new Color32(168,159,255,255),new Color32(255,132,162,255)};
        const int N=720;
        readonly Color32[] pixels=new Color32[N*N];
        double scale;
        internal readonly Vector2[] Marks;
        internal readonly Texture2D Image;
        Vector2 Point(V3 r){return new Vector2((float)(N/2+r.X*scale),(float)(N/2+r.Y*scale));}
        void Dot(Vector2 v,Color32 color,int radius)
        {
            int x=(int)Math.Round(v.x),y=(int)Math.Round(v.y);
            for(int i=-radius;i<=radius;i++)for(int j=-radius;j<=radius;j++){
                if(i*i+j*j<=radius*radius&&x+i>=0&&x+i<N&&y+j>=0&&y+j<N)pixels[x+i+N*(y+j)]=color;
            }
        }
        void Segment(Vector2 a,Vector2 b,Color32 c,int width)
        {
            int steps=(int)Math.Ceiling((a-b).magnitude);
            for(int i=0;i<=steps;i++)Dot(Vector2.Lerp(a,b,i/(float)Math.Max(1,steps)),c,width);
        }
        internal readonly double MinDay,MaxDay,MinCost,MaxCost;
        // Cost vs. date. Use the visible options for the axis limits, plot other trials in range.
        internal AssistChart(AssistSearch search,Tour selected,List<Tour> rows,bool flight,int filter)
        {
            Func<Tour,double> days=t=>(t.Arrival-(flight?t.Depart:search.Home.Epoch))/21600;
            MinDay=MaxDay=days(selected);MinCost=MaxCost=selected.Total;
            foreach(Tour r in rows){
                MinDay=Math.Min(MinDay,days(r));MaxDay=Math.Max(MaxDay,days(r));
                MinCost=Math.Min(MinCost,r.Total);MaxCost=Math.Max(MaxCost,r.Total);
            }
            double dt=Math.Max(1,(MaxDay-MinDay)*.07),dv=Math.Max(10,(MaxCost-MinCost)*.08);
            MinDay=Math.Max(0,MinDay-dt);MaxDay+=dt;MinCost=Math.Max(0,MinCost-dv);MaxCost+=dv;
            Color32 bg=new Color32(9,18,30,255),grid=new Color32(45,65,83,255);
            for(int i=0;i<pixels.Length;i++)pixels[i]=bg;
            for(int j=0;j<=4;j++){
                float x=(60+68*j)*N/356f,y=(54+62*j)*N/356f;
                Segment(new Vector2(x,54*N/356f),new Vector2(x,302*N/356f),grid,1);
                Segment(new Vector2(60*N/356f,y),new Vector2(332*N/356f,y),grid,1);
            }
            Func<Tour,Vector2> pos=t=>new Vector2((float)((60+272*(days(t)-MinDay)/(MaxDay-MinDay))*N/356),
                (float)((54+248*(t.Total-MinCost)/(MaxCost-MinCost))*N/356));
            double record=double.PositiveInfinity;
            Vector2 prev=Vector2.zero;
            foreach(Tour t in search.Results){
                if(!AssistSearch.Matches(t,filter))continue;
                double x=days(t);
                if(x<MinDay||x>MaxDay||t.Total<MinCost||t.Total>MaxCost)continue;
                Vector2 point=pos(t);
                Dot(point,new Color32(95,122,149,255),4);
                if(x>=record)continue;
                if(record<double.PositiveInfinity)Segment(prev,point,Ink[0],1);
                prev=point;record=x;
            }
            Marks=new Vector2[rows.Count];
            for(int i=0;i<rows.Count;i++){
                Vector2 p=pos(rows[i]);
                Dot(p,bg,12);Dot(p,rows[i]==selected?Ink[1]:Ink[0],8);
                Marks[i]=new Vector2(p.x/N,1-p.y/N);
            }
            Image=Upload();
        }
        internal AssistChart(AssistSearch search,Tour tour)
        {
            Color32 grid=new Color32(49,70,86,255),orbit=new Color32(76,105,129,255);
            Color32 bg=new Color32(9,18,30,255);
            for(int i=0;i<pixels.Length;i++)pixels[i]=bg;
            for(int i=0;i<N;i+=6){pixels[i+N*N/2]=grid;pixels[N*i+N/2]=grid;}
            double radius=0;
            foreach(Arc arc in tour.Legs)radius=Math.Max(radius,arc.MaxR);
            foreach(Passage s in tour.Stops)radius=Math.Max(radius,s.Body.At(s.Peri).R.Len);
            scale=.445*N/radius;
            var seen=new HashSet<World>();
            foreach(Passage s in tour.Stops){
                World w=s.Body;
                if(!seen.Add(w))continue;
                Vector2 old=Point(w.At(w.Epoch).R);
                for(int j=1;j<=360;j++){
                    Vector2 next=Point(w.At(w.Epoch+w.Period*j/360).R);
                    if(j%4!=0)Segment(old,next,orbit,0);
                    old=next;
                }
            }
            Marks=new Vector2[tour.Stops.Length];
            for(int i=0;i<tour.Legs.Length;i++){
                Passage a=tour.Stops[i],b=tour.Stops[i+1];Arc arc=tour.Legs[i];
                V3 start=a.Body.At(a.Exit).R+a.Out.R,finish=b.Body.At(b.Entry).R+b.In.R;
                V3 h=start.Cross(arc.Start),u=start.Unit,v=h.Unit.Cross(u),e=arc.Start.Cross(h)/search.Mu-u;
                double l=h.Dot(h)/search.Mu,angle=Math.Atan2(v.Dot(finish),u.Dot(finish));
                if(angle<0)angle+=2*Math.PI;
                Vector2 old=Point(start);
                for(int j=1;j<=360;j++){
                    double f=angle*j/360;
                    V3 d=u*Math.Cos(f)+v*Math.Sin(f);
                    Vector2 next=Point(d*(l/(1+e.Dot(d))));
                    Segment(old,next,Ink[i],1);
                    if(j==190){
                        Vector2 dir=(next-old).normalized,side=new Vector2(-dir.y,dir.x);
                        Segment(next,next-dir*15+side*7,Ink[i],2);
                        Segment(next,next-dir*15-side*7,Ink[i],2);
                    }
                    old=next;
                }
            }
            Dot(new Vector2(N/2,N/2),new Color32(255,216,141,255),8);
            for(int i=0;i<tour.Stops.Length;i++){
                Passage s=tour.Stops[i];
                Vector2 v=Point(s.Body.At(s.Peri).R);
                Dot(v,bg,10);Dot(v,i==0?(Color32)Color.white:Ink[i-1],7);Dot(v,bg,3);
                Marks[i]=new Vector2(v.x/N,1-v.y/N);
            }
            Image=Upload();
        }
        Texture2D Upload()
        {
            var tex=new Texture2D(N,N,TextureFormat.RGBA32,false);
            tex.hideFlags=HideFlags.HideAndDontSave;
            tex.SetPixels32(pixels);tex.Apply(false,false);return tex;
        }
    }
}
