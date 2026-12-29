"""Ideal QL-J5 finite-thrust shooting test, independent of KSP control code.
A matched solution for offline comparison does not authorize automatic staging.
"""
import numpy as np
from math import sqrt,exp,pi,sin,cos
from scipy.optimize import least_squares
import VerifyPassive as model
from VerifyPassive import check,prop,unit,norm,cross,bodies
ve=model.ve=350*9.80665
thrust=model.thrust=250000.
wet,dry=48130.,8130.

def motor(mass,dv):
    end=mass*exp(-dv/ve)
    duration=(mass-end)*ve/thrust
    lead=ve*mass/thrust*(1-(1-exp(-dv/ve))/(dv/ve))
    assert end>dry
    return end,duration,lead

def split(dep,kick=650.):
    gm=bodies['Kerbin'][1]
    r=690000.
    p=unit(dep[:3])
    z=np.array([0.,0.,1.])
    t=unit(cross(z,p))
    v=sqrt(gm/r)
    w=v/r
    cmd=dep[3:]-t*v
    m1,d1,l1=motor(wet,kick)
    v2=cmd-kick*t
    _,_,l2=motor(m1,norm(v2))
    def evaluate(x,report=False):
        phi=-w*l1+x[0]*.012
        start=np.r_[r*(cos(phi)*p+sin(phi)*t),v*(-sin(phi)*p+cos(phi)*t)]
        axis=unit(t+x[1]*.08*p+x[2]*.035*z)
        burn1=prop(start,gm,d1,(wet,axis))
        a=burn1(d1)
        sma=1/(2/norm(a[:3])-a[3:]@a[3:]/gm)
        period=2*pi*sqrt(sma**3/gm)
        u=v2+100*x[4:7]
        m2,d2,lead=motor(m1,norm(u))
        offset=10*x[3]
        coast=period+l1-d1-lead+offset
        # Propagating through one complete period is the identity for a two-body ellipse.
        b=prop(a,gm,coast-period)(coast-period)
        bstart=-lead+x[7]*15
        burn2=prop(b,gm,d2,(m1,unit(u)))
        end=burn2(d2)
        wanted=prop(dep,gm,d2+bstart)(d2+bstart)
        error=end-wanted
        if not report:return np.r_[error[:3]/300,error[3:]]
        full=prop(a,gm,coast)
        assert norm(full(coast)[:3]-b[:3])<.01
        hmin=1e9
        for arc,dt in [(burn1,d1),(full,coast),(burn2,d2)]:
            h=norm(arc(np.linspace(0,dt,2049))[:3],axis=0)-600000
            hmin=min(hmin,h.min())
            assert h.min()>71000 and h.max()<8e6
        print("tilt",axis@z,unit(u)@z,"ideal",unit(cmd)@z)
        maximum=max(d1*w,d2*sqrt(gm/norm(b[:3])**3))
        print('  split burns',kick,round(norm(u),4),'m/s; burn seconds',round(d1,3),round(d2,3),
              'coast',round(coast,3),'min altitude',round(hmin,2),'arc index',round(maximum,4),
              'error',norm(error[:3]),norm(error[3:]))
        assert maximum<.65 and norm(error[:3])<.1 and norm(error[3:])<.0001
        return m2,kick+norm(u)
    initial=np.zeros(8)
    initial[2]=(cmd@z)/norm(cmd)/.035
    initial[6]=-kick*(cmd@z)/norm(cmd)/100
    fit=least_squares(evaluate,initial,gtol=1e-9,ftol=1e-11,xtol=1e-11,max_nfev=90)
    return evaluate(fit.x,True)

def brake(peri,m):
    gm=bodies['Jool'][1]
    r=6250000.
    vc=sqrt(gm/r)
    p=unit(peri[:3])
    t=unit(peri[3:])
    dv=norm(peri[3:])-vc
    def evaluate(x,report=False):
        q=dv+x[0]
        end,d,lead=motor(m,q)
        ignition=-lead+x[1]
        s=prop(peri,gm,ignition)(ignition)
        arc=prop(s,gm,d/2,(m,unit(-t+.001*x[2]*p)))
        late=prop(arc(d/2),gm,d/2,(m-thrust*d/2/ve,unit(-t-.001*x[2]*p)))
        a=late(d/2)
        residual=np.array([(norm(a[:3])-r)/100,unit(a[:3])@a[3:],norm(a[3:])-vc])
        if not report:return residual
        hmin=min(norm(c(np.linspace(0,d/2,1025))[:3],axis=0).min() for c in [arc,late])-6e6
        assert hmin>201000 and norm(residual)<1e-4
        print('  capture',round(q,4),'m/s; burn seconds',round(d,3),'min altitude',round(hmin,2))
        return q,end
    fit=least_squares(evaluate,[8,0,0],max_nfev=45)
    return evaluate(fit.x,True)

if __name__=='__main__':
    for tag in ['direct','passive']:
        rows,dep,pe=check(tag)
        m,leave=split(dep)
        trim=sum(p[5] for _,p in rows)
        capture,end=brake(pe,m*exp(-trim/ve))
        print(tag,'total',leave+trim+capture,'remaining kg',end-dry)


