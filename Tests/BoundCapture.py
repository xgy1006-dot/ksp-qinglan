"""Partial capture burn after two moon flybys. Offline QL-J5 controls only."""
import csv
from math import pi, exp, sqrt
import numpy as np
from scipy.optimize import least_squares, minimize_scalar
from MoonStates import load, bodies, folder, state, prop, norm, unit, raw
from PoweredComparison import motor, ve, wet, dry, thrust

gm=bodies['Jool'][1]
radius=bodies['Jool'][2]
rp=radius+250000.

def orbit(y):
    x,v=y[:3],y[3:]
    a=1/(2/norm(x)-v@v/gm)
    assert a>0
    e=sqrt(max(0.,1-norm(np.cross(x,v))**2/(gm*a)))
    return a*(1-e),a*(1+e),2*pi*sqrt(a**3/gm)

def natural(y,epoch):
    # Search one osculating period at a time. Stop on first SOI entry.
    _,ra,period=orbit(y)
    bodies['flight']=np.r_[epoch,0,0,0,y]
    for j in range(100):
        times=epoch+np.linspace(j,j+1,1025)*period
        dist=norm(state('flight',times,gm)[:3]-state('Laythe',times,gm)[:3],axis=0)
        for k in np.where((dist[1:-1]<dist[:-2])&(dist[1:-1]<=dist[2:]))[0]+1:
            if dist[k]>bodies['Laythe'][3]*1.2:continue
            f=lambda t:norm(state('flight',t+epoch,gm)[:3]-state('Laythe',t+epoch,gm)[:3])
            t=minimize_scalar(f,bounds=(times[k-1]-epoch,times[k+1]-epoch),method='bounded').x
            if f(t)<bodies['Laythe'][3]:
                from scipy.optimize import brentq
                t=brentq(lambda s:f(s)-bodies['Laythe'][3],j*period,t)
                return t/period
    return float('inf')

def capture(y,mass,ra):
    start=norm(y[3:])-sqrt(2*gm*ra/rp/(rp+ra))
    direction=-unit(y[3:])
    def simulate(x,lag=0.,scale=1.):
        end,d,lead=motor(mass,start+x[0])
        burn=-lead+x[1]+lag
        pre=prop(y,gm,burn)(burn)
        # Same duration with a force bias. Both acceleration and mass flow change.
        powered=prop(pre,gm,d,(mass/scale,direction))
        final=powered(d)
        low,high,_=orbit(final)
        return np.array([(low-rp)/10,(high-ra)/100]),low,high,end,d,-burn,powered
    fit=least_squares(lambda z:simulate(z)[0],[0.,0.],xtol=1e-11,gtol=1e-10,ftol=1e-11,diff_step=.0001)
    err,lo,hi,m,d,lead,arc=simulate(fit.x)
    assert abs(lo-rp)<.1 and abs(hi-ra)<1 and m>dry and start+fit.x[0]>0
    clearance=1e20;floor=1e20
    for lag in [-.25,0,.25]:
        for scale in [.99,1,1.01]:
            _,l,h,_,_,_,arc=simulate(fit.x,lag,scale)
            floor=min(floor,l,norm(arc(np.linspace(0,d,512))[:3],axis=0).min())
            clearance=min(clearance,inner-h)
    assert floor>radius+210000 and clearance>0
    return start+fit.x[0],d,lead,clearance,floor-radius,m-dry

if __name__=='__main__':
    load()
    inner=27184000.-bodies['Laythe'][3]
    with (folder/'saved.csv').open(encoding='utf-8-sig') as f:
        refs={v['case']:v for v in csv.DictReader(f)}
    with (folder/'passes.csv').open(encoding='utf-8-sig') as f:
        data=list(csv.reader(f))[1:]
    out=[]
    incoming=[]
    for tag in ['passive-Tylo-Laythe','direct-Tylo-Laythe','passive','direct']:
        ref=refs[tag]
        pre=float(ref['departure_mps'])+float(ref['retarget_mps'])
        mass=wet*exp(-pre/ve)
        if '-' in tag:
            end=np.array(next(r[2:] for r in data if r[0]==tag and r[1]=='Laythe'),float)
            t0=end[2]
            x=state('Laythe',t0,gm)+end[11:17]
        else:
            end=np.array(next(r[2:] for r in raw if r[0]==tag and r[1]=='Jool'),float)
            t0=end[0]
            x=end[6:12]
        t=float(ref['peri_ut'])
        y=prop(x,gm,t-t0)(t-t0)
        assert abs(norm(y[:3])-rp)<.5 and abs(y[3:]@unit(y[:3]))<.001
        if '-' in tag:
            lo,high,period=orbit(y)
            assert abs(lo-rp)<.5 and high<43152000.-bodies['Vall'][3]
            again=natural(y,t)
            print(tag,'natural Pe/Ap km',(lo-radius)/1e3,(high-radius)/1e3,'period',period,'next Laythe (orbits)',again)
        else:
            high=again=float('nan')
            print(tag,'no moon assists')
        incoming.append([tag,mass/1000,gm,t,*y])
        for margin in [500000.,1500000.,3500000.]:
            ra=inner-margin
            dv,d,lead,gap,floor,left=capture(y,mass,ra)
            saving=float(ref['total_mps'])-pre-dv
            print('  buffer km %.0f brake %.3f total %.3f delta vs circle %.3f fuel left %.3f t min gap %.3f km min height %.3f km'%(margin/1e3,dv,pre+dv,saving,left/1000,gap/1000,floor/1000))
            out.append([tag,pre,(high-radius)/1e3,again,margin/1e3,(ra-radius)/1e3,dv,pre+dv,saving,d,lead,gap/1e3,floor/1e3,left])
    assert len(out)==12
    with (folder/'incoming.csv').open('w',newline='') as f:
        csv.writer(f).writerows(incoming)
    for i in range(3):
        for k in [0,3]:
            assert out[k+i][7]<out[k+6+i][7]
            print('matched',out[k+i][0],out[i][4],'satellite saving',out[k+6+i][7]-out[k+i][7])
    with (folder/'elliptical.csv').open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow('case,before_brake_mps,free_ap_km,next_Laythe_orbits,buffer_km,target_ap_km,brake_mps,total_mps,vs_circle_mps,burn_s,lead_s,worst_gap_km,min_height_km,fuel_kg'.split(','))
        w.writerows(out)
