"""Ballistic Kerbin -> Mun -> Kerbin escape -> Duna search. SI, KSP orbit-native axes.
Input is a snapshot from Export.cs.txt. All patches join at finite spheres of influence.
"""
import csv
from pathlib import Path
import numpy as np
from numpy import sqrt,cos,sin,cross


here=Path(__file__).resolve().parent
def dot(x,y):return (x*y).sum(axis=-1)
def length(x):return sqrt(dot(x,x))
def mul(x,s):return x*np.asarray(s)[...,None]
def unit(x):return mul(x,1/length(x))

with (here/'flyby.csv').open(encoding='utf-8-sig') as stream:
    data={row[0]:np.asarray(row[1:],float) for row in list(csv.reader(stream))[1:]}
epoch=data['Vessel'][0]
K,M,S,D=[data[k][1] for k in ('Kerbin','Mun','Sun','Duna')]
rm,sm=data['Mun'][2:4]
sk=data['Kerbin'][3]
rd,sd=data['Duna'][2:4]
def elements(r,v,mu):
    h=cross(r,v)
    evec=cross(v,h)/mu-unit(r)
    e=length(evec)
    x=unit(np.where((e<1e-12)[...,None],r,evec))
    y=unit(cross(h,x))
    p=dot(h,h)/mu
    f=np.arctan2(dot(r,y),dot(r,x))
    return x,y,e,p,f
def mean(e,f):
    # Mean anomaly for an ellipse or a hyperbola, relative to periapsis.
    s=sqrt(abs(1-e*e))*sin(f)/(1+e*cos(f))
    return np.where(e<1,np.arctan2(s,(e+cos(f))/(1+e*cos(f)))-e*s,e*s-np.arcsinh(s))
def state(x,y,e,p,f,mu):
    r=mul(mul(x,cos(f))+mul(y,sin(f)),p/(1+e*cos(f)))
    v=mul(mul(y,e+cos(f))-mul(x,sin(f)),sqrt(mu/p))
    return r,v
def outbound(r,v,mu,radius):
    x,y,e,p,f=elements(r,v,mu)
    end=np.arccos((p/radius-1)/e)
    dt=(mean(e,end)-mean(e,f))*sqrt(abs(p/(1-e*e))**3/mu)
    return *state(x,y,e,p,end,mu),dt,p/(1+e)
def drift(r,v,mu,dt):
    # Elliptic Kepler propagation.
    x,y,e,p,f=elements(r,v,mu)
    a=p/(1-e*e)
    m=mean(e,f)+dt*sqrt(mu/a**3)
    E=m+e*sin(m)
    for _ in range(9):E-=(E-e*sin(E)-m)/(1-e*cos(E))
    return state(x,y,e,p,np.arctan2(sqrt(1-e*e)*sin(E),cos(E)-e),mu)
def planet(name,t):
    a=data[name]
    mu={'Vessel':K,'Mun':K,'Minmus':K,'Ike':D}.get(name,S)
    return drift(a[4:7],a[7:10],mu,t)

def inject(t,dv,normal=0,radial=0):
    r,v=planet("Vessel",t)
    z=unit(v);h=unit(cross(r,v))
    return r,v+mul(z,dv)+mul(h,normal)+mul(cross(z,h),radial)
def fly(t,dv,normal=0,radial=0):
    r,v=inject(t,dv,normal,radial)
    x,y,e,p,f0=elements(r,v,K)
    scale=sqrt(abs(p/(1-e*e))**3/K)
    m0=mean(e,f0)
    f=np.arccos((p/(RM-sm*.78)-1)/e)
    for _ in range(7):
        u,w=state(x,y,e,p,f,K)
        ts=t+scale*(mean(e,f)-m0)
        q,b=planet('Mun',ts)
        dr=u-q;vel=w-b
        f=f-(length(dr)-sm)*length(dr)/dot(dr,vel)*sqrt(K*p)/dot(u,u)
    l,c,dt,peri=outbound(dr,vel,M,sm)
    te=ts+dt
    q,b=planet('Mun',te)
    out,ov,dt2,_=outbound(q+l,b+c,K,sk)
    tx=te+dt2
    a,h=planet('Kerbin',tx)
    good=(abs(length(dr)-sm)<.01)&(dot(dr,vel)<0)&(dt>0)&(ts>t)&(dt2>0)&(dot(q+l,b+c)>0)
    return tx, out+a,ov+h,peri-rm,good,ts,te,ov

def angle(r):return np.arctan2(r[...,1],r[...,0])
R0=length(data['Vessel'][4:7]);RM=length(data['Mun'][4:7])
w0,wm=sqrt(K/R0**3),sqrt(K/RM**3)
synodic=2*np.pi/(w0-wm)
def departure(k,dv,gap,normal=0,radial=0):
    # gap = signed along-track offset from the moon at its orbital radius, m.
    x,y,e,p,f0=elements(*inject(0,dv,normal,radial),K)
    f=np.arccos((p/RM-1)/e)
    dt=(mean(e,f)-mean(e,f0))*sqrt(abs(p/(1-e*e))**3/K)
    theta=angle(data['Mun'][4:7])+wm*dt-angle(data['Vessel'][4:7])-(f-f0)+gap/RM
    return (theta+2*np.pi*k)/(w0-wm)
def start(k,dv,gap,normal=0,radial=0):
    t=departure(k,dv,gap,normal,radial)
    return t,fly(t,dv,normal,radial)

target=rd+100000.
def aim(tx,a,b,ti,side=1):
    r,v=drift(a,b,S,ti-tx)
    q,w=planet("Duna",ti)
    vel=v-w
    impact=target*sqrt(1+2*D*(1/target-1/sd)/dot(vel,vel))
    offset=mul(unit(cross(vel,cross(q,w))),side*impact)-mul(unit(vel),sqrt(sd**2-impact**2))
    return r-q-offset,sqrt(dot(vel,vel)+2*D*(1/target-1/sd))-sqrt(D/target)
def evaluate(k,z,ti,side=1):
    pro,g,n,rad=np.moveaxis(z,-1,0)
    t,(tx,a,b,h,good,ts,te,ov)=start(k,pro,g*1000,n,rad)
    miss,brake=aim(tx,a,b,ti,side)
    return miss,brake,t,h,good,ts,te,tx
def refine(k,z,ti,side=1,niter=12):
    z=z.copy()
    for i in range(niter):
        miss=evaluate(k,z,ti,side)[0]
        if (length(miss)<.01).all():break
        step=np.eye(4)[:3]*1e-5
        j=np.stack([(evaluate(k,z+s,ti,side)[0]-miss)*1e5 for s in step],axis=-1)
        d=np.linalg.solve(j,miss[...,None])[...,0]
        z[...,:3]-=mul(d,1/np.maximum(1,length(d)/50))
    return z

def windows():
    """Follow two encounter families. Grid search arrival dates and radial burns on the prograde capture branch."""
    for k,pro,gap,n in [(-5,485.758,-487.78,.55),(6,547.31,-738.61,2.41)]:
        dates,rad=np.meshgrid(np.arange(-100000,500001,10000.),np.arange(-90,91,15.))
        ti=285678569.42-epoch+dates.ravel()
        z=np.tile([pro,gap,n,0.],(ti.size,1))
        z=refine(k,z,ti)
        for frac in [.5,1.]:
            z[:,3]=rad.ravel()*frac
            z=refine(k,z,ti,niter=8)
        miss,b,t,h,g,ts,te,tx=evaluate(k,z,ti)
        cost=b+length(z[:,[0,2,3]])
        for i in np.argsort(cost):
            if not (g[i] and h[i]>20000 and length(miss[i])<.05 and tx[i]<ti[i] and cost[i]<1274.831326):continue
            yield dict(family=k,depart=epoch+t[i],radial=z[i,3],normal=z[i,2],prograde=z[i,0],
                       mun_entry=epoch+ts[i],mun_height=h[i],mun_exit=epoch+te[i],escape=epoch+tx[i],
                       duna_entry=epoch+ti[i],brake=b[i],total=cost[i],fit_m=length(miss[i]))
def save(rows,path):
    with (here/path).open("w",newline="") as f:
        w=csv.DictWriter(f,rows[0].keys())
        w.writeheader()
        w.writerows(rows)
if __name__=="__main__":
    with np.errstate(all="ignore"):
        rows=list(windows())
    if not rows:raise RuntimeError("No valid trajectory in this window")
    save(rows,"solutions.csv")
    candidates=[]
    for k in sorted({r['family'] for r in rows}):
        family=[r for r in rows if r["family"]==k]
        for delay in [None,0,100000,200000,300000,400000]:
            valid=[r for r in family if delay is None or abs(r["duna_entry"]-285678569.42-delay)<.1]
            if valid and valid[0] not in candidates:candidates.append(valid[0])
    save(candidates,"candidates.csv")
    print(len(rows),"solutions,",len(candidates),"selected")
    for row in candidates:print(row["family"],round(row["depart"],3),round(row["mun_height"],1),round(row["total"],3))
