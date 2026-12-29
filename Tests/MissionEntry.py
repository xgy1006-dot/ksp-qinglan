"""Independent, rotating, zero-lift Jool entry replay from the archived SOI crossing."""
from MoonStates import load, bodies, state, names, raw, base, prop, unit, norm, cross
import csv, math
import numpy as np
from scipy.integrate import solve_ivp
from scipy.optimize import brentq, minimize_scalar

load()
folder=base/'Records/Mission'
with (base/'Records/Entry/density.csv').open() as f:
    data=next(np.array(row[1:],float) for row in csv.reader(f) if row[0]=='Jool')
gm,radius,top,w=data[:4]
rho=data[4:]
alt=np.linspace(0,top,len(rho))
with (folder/'entry.csv').open() as f:cases=list(csv.DictReader(f))
with (base/'Records/Capture/elliptical.csv').open() as f:
    refs={r['case']:r for r in csv.DictReader(f) if float(r['buffer_km'])==500}

def margin(curve,epoch,dt):
    sample=np.linspace(0,dt,8193)
    loc=curve(sample)[:3]
    nearest=(float('inf'),'')
    for name in names:
        dist=norm(loc-state(name,sample+epoch,gm)[:3],axis=0)/bodies[name][3]
        k=int(np.argmin(dist))
        small=minimize_scalar(lambda t:norm(curve(t)[:3]-state(name,epoch+t,gm)[:3])/bodies[name][3],
                     bounds=(sample[max(0,k-1)],sample[min(k+1,len(sample)-1)]),method='bounded')
        nearest=min(nearest,(min(small.fun,dist[k]),name))
    return nearest

def replay(row,circle=False):
    route=row['route']; beta=float(row['beta'])
    rec=next(a for a in raw if a[0]==route and a[1]=='Jool')
    epoch=float(rec[2])
    x,v=np.array(rec[8:14],float).reshape(2,3)
    rp=radius+float(row['pe'])
    r=norm(x)
    vr2=v@v
    vt=rp/r*math.sqrt(vr2+2*gm*(1/rp-1/r))
    aim=unit(cross(cross(x,v),x))*vt-unit(x)*math.sqrt(vr2-vt**2)
    assert abs(norm(aim-v)-float(row['aim']))<1e-5
    dt=float(rec[3])-epoch
    inbound=prop(np.r_[x,aim],gm,dt+2000)
    f=lambda t:norm(inbound(t)[:3])-radius-top
    tmin=minimize_scalar(f,bounds=(dt-2000,dt+2000),method='bounded').x
    entry=brentq(f,0,tmin)
    mini=margin(inbound,epoch,entry)
    def rate(t,s):
        x=s[:3];v=s[3:];u=v-np.array([-w*x[1],w*x[0],0])
        return np.r_[v,-gm*x/norm(x)**3-u*(.5*norm(u)*np.interp(norm(x)-radius,alt,rho)/beta)]
    def outer(t,s):return norm(s[:3])-radius-top
    outer.terminal=True;outer.direction=1
    flight=solve_ivp(rate,(0,4800),inbound(entry),method='DOP853',events=outer,rtol=2e-11,atol=1e-8,max_step=.8)
    assert flight.status==1
    departure=flight.y[:,-1]
    x,v=departure[:3],departure[3:]
    a=1/(2/norm(x)-v@v/gm)
    ra=a*(1+norm(cross(v,cross(x,v))/gm-unit(x)))
    assert abs(ra-radius-float(row['ap']))<300
    half=math.pi*math.sqrt(a**3/gm)
    curve=prop(departure,gm,half)
    ap=brentq(lambda t:curve(t)[:3]@curve(t)[3:],0,half)
    mini=min(mini,margin(curve,epoch+entry+flight.t[-1],ap))
    raise_dv=math.sqrt(2*gm*(radius+250000)/(ra*(ra+radius+250000)))-norm(curve(ap)[3:])
    assert abs(raise_dv-float(row['raise']))<.01
    total=float(refs[route]['before_brake_mps'])+norm(aim-np.array(rec[11:14],float))+raise_dv
    if circle:
        assert abs(raise_dv-float(row['lift']))<.01
        goal=radius+250000
        close=math.sqrt(2*gm*ra/(goal*(goal+ra)))-math.sqrt(gm/goal)
        assert abs(close-float(row['close']))<1
        total+=float(row['close'])
        assert abs(total-float(row['total']))<.01
        diff=float(circular_refs[route+'-Tylo-Laythe']['total_mps'])-total
        assert diff>0 and mini[0]>1
        print('circle',route,beta,'closest moon',mini[1],round(mini[0],4),'SOI, Ap error m',round(ra-radius-float(row['ap']),3),
              'total',round(total,3),'vs Tylo+Laythe',round(diff,3),'vs powered',round(float(circular_refs[route]['total_mps'])-total,3))
        return
    diff=float(refs[route+'-Tylo-Laythe']['total_mps'])-total
    print(route,beta,'closest moon',mini[1],round(mini[0],4),'SOI, Ap error m',round(ra-radius-float(row['ap']),3),
          'total',round(total,3),'vs moon-assisted finite burn',round(diff,3))
    assert mini[0]>1
for row in cases:replay(row)
assert len(cases)==8
with (base/'Records/Capture/saved.csv').open() as f:
    circular_refs={r['case']:r for r in csv.DictReader(f)}
with (folder/'circle.csv').open() as f:cases=list(csv.DictReader(f))
assert len(cases)==8
for row in cases:replay(row,True)
