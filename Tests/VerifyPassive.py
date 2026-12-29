"""Independent Kerbin/Jool comparison. SI, DOP853, stock patched two-body model."""
from pathlib import Path
import csv, math
import numpy as np
from numpy.linalg import norm
from scipy.integrate import solve_ivp
from scipy.optimize import minimize_scalar, least_squares

base = Path(__file__).resolve().parents[1]
out = base / 'Records' / 'Passive'
with (base/'Flyby'/'bodies.csv').open(encoding='utf-8-sig') as f:
    bodies = {x[0]:np.array(x[1:11],float) for x in list(csv.reader(f))[1:]}
with (out/'routes.csv').open(encoding='utf-8-sig') as f:
    raw=list(csv.reader(f))[1:]
mu=bodies['Sun'][1]
planets=['Moho','Eve','Kerbin','Duna','Dres','Jool','Eeloo']
moons={'Kerbin':['Mun','Minmus'],'Eve':['Gilly'],'Duna':['Ike']}
unit=lambda v:v/norm(v)
cross=np.cross

def state(body,t,gm=mu):
    epoch,m,r,soi,*x=bodies[body]
    pos,vel=np.array(x[:3]),np.array(x[3:])
    h=cross(pos,vel)
    ev=cross(vel,h)/gm-unit(pos)
    e=norm(ev)
    p=unit(pos) if e<1e-11 else unit(ev)
    q=cross(unit(h),p)
    a=1/(2/norm(pos)-vel@vel/gm)
    b=a*np.sqrt(1-e*e)
    u=np.arctan2(pos@q/b,pos@p/a+e)
    n=np.sqrt(gm/a**3)
    mean=u-e*np.sin(u)+(np.asarray(t)-epoch)*n
    E=mean.copy()
    for i in range(12):
        E-=(E-e*np.sin(E)-mean)/(1-e*np.cos(E))
    c,s=np.cos(E),np.sin(E)
    return np.r_[p[...,None]*(a*(c-e))+q[...,None]*(b*s),
                 (q[...,None]*(b*c)-p[...,None]*(a*s))*(n/(1-e*c))].squeeze()

def prop(y,gm,dt,drive=None):
    def deriv(t,y):
        r=y[:3]
        a=-gm*r/norm(r)**3
        if drive is not None:
            m,axis=drive
            a+=axis*(thrust/(m-thrust*t/ve))
        return np.r_[y[3:],a]
    z=solve_ivp(deriv,(0,dt),y,method='DOP853',rtol=1e-12,atol=1e-9,dense_output=True)
    assert z.success
    return z.sol

def clearance(curve,epoch,dt,targets,gm):
    # Sampled minima refined locally. Endpoints are expected SOI crossings.
    if not targets:return
    ts=np.linspace(0,dt,4097)
    pos=curve(ts)[:3]
    for body in targets:
        target=state(body,ts+epoch,gm)[:3]
        ratio=norm(pos-target,axis=0)/bodies[body][3]
        dips=np.where((ratio[1:-1]<ratio[:-2])&(ratio[1:-1]<=ratio[2:]))[0]+1
        for j in dips:
            z=minimize_scalar(lambda t:norm(curve(t)[:3]-state(body,epoch+t,gm)[:3])/bodies[body][3],
                 bounds=sorted((ts[j-1],ts[j+1])), method='bounded')
            if z.fun<1:raise ValueError(f'unplanned encounter {body} {z.fun} at {epoch+z.x}')
            if z.fun<4:print('close pass',body,round(z.fun,4),'SOI')

def check(tag):
    rows=[(a[1],np.array(a[2:],float)) for a in raw if a[0]==tag]
    maxdr=maxdv=0.
    for j,(name,p) in enumerate(rows):
        gm=bodies[name][1]
        if j:
            dt=(p[2] if j<len(rows)-1 else p[1])-p[0]
            arc=prop(p[6:12],gm,dt)
            pe=arc(p[1]-p[0])
            maxdr=max(maxdr,abs(norm(pe[:3])-bodies[name][2]-p[3]))
            clearance(arc,p[0],dt,moons.get(name,[]),gm)
            if j==len(rows)-1:break
            end=arc(dt)
            maxdr=max(maxdr,norm(end[:3]-p[12:15]))
            maxdv=max(maxdv,norm(end[3:]-p[15:18]))
        else:
            first=prop(p[12:18],gm,p[1]-p[2])
            dep=first(p[1]-p[2])
            maxdr=max(maxdr,abs(norm(dep[:3])-bodies[name][2]-p[3]))
            clearance(first,p[2],p[1]-p[2],moons[name],gm)
        xx=state(name,p[2])
        mismatch=norm(xx[3:]+p[15:18]-p[18:21])
        assert abs(mismatch-p[5])<.00001
        other,b=rows[j+1]
        dt=b[0]-p[2]
        leg=prop(np.r_[xx[:3]+p[12:15],p[18:21]],mu,dt)
        clearance(leg,p[2],dt,planets,mu)
        diff=leg(dt)-state(other,b[0])-b[6:12]
        maxdr=max(maxdr,norm(diff[:3]))
        maxdv=max(maxdv,norm(diff[3:]))
    print(tag,'max endpoint error (m, m/s)',maxdr,maxdv)
    assert maxdr<5 and maxdv<1e-5
    return rows,dep,pe

if __name__=='__main__':
    for tag in ['direct','legacy','passive','shorter']:
        check(tag)


def sensitivity():
    # Isolate each periapsis error. Keep energy and flyby plane fixed at ingress.
    # Report the correction required at the modified exit to retarget the nominal solar arc.
    rows=[(a[1],np.array(a[2:],float)) for a in raw if a[0]=='passive']
    for i,(name,p) in enumerate(rows[1:-1],1):
        gm,bod,soi=bodies[name][1:4]
        v=p[9:12]
        line=unit(v)
        side=unit(p[6:9]-line*(p[6:9]@line))
        central=state(name,p[2])
        target=np.r_[central[:3]+p[12:15],p[18:21]]
        def mismatch(error):
            rp=bod+p[3]+error
            impact=rp*np.sqrt(1+2*gm*(1/rp-1/soi)/(v@v))
            r=-np.sqrt(soi**2-impact**2)*line+impact*side
            a=gm/(v@v-2*gm/soi)
            e=1+rp/a
            H=np.arccosh((soi/a+1)/e)
            dt=2*np.sqrt(a**3/gm)*(e*np.sinh(H)-H)
            now=p[0]+dt
            y=prop(np.r_[r,v],gm,dt)(dt)+state(name,now)
            diff=y-prop(target,mu,now-p[2])(now-p[2])
            return norm(diff[3:])
        print('offset test',i,name,'+1 m, +100 m, +1000 m -> velocity gap m/s',
            *(round(mismatch(dx),6) for dx in (1,100,1000)))

if __name__=='__main__':
    sensitivity()
