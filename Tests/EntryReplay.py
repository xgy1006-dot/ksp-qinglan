"""Second integrator, numerical accuracy only. No thermal or vehicle model."""
import csv, math
from pathlib import Path
import numpy as np
from scipy.integrate import solve_ivp
path=Path(__file__).resolve().parents[1]/'Records/Entry'
with (path/'density.csv').open() as f:
    tables={r[0]:np.array(r[1:],float) for r in csv.reader(f)}
with (path/'paths.csv').open() as f:
    rows=list(csv.DictReader(f))
errors=[]
for row in rows:
    q=tables[row['body']]
    mu,r,top,w=q[:4]
    rho=q[4:]
    knots=np.linspace(0,top,len(rho))
    beta,v,inc,goal,pe=map(float,[row[k] for k in ['beta','vinf','angle','apGoal','pe']])
    entry=r+top
    p=r+pe
    # Orient with the initial radius along +X, since rotating the apsis in this
    # inclined orbit would change the local air velocity, reconstruct its bearing.
    north=np.array([1.,0,0])
    along=np.array([0,math.cos(inc),math.sin(inc)])
    h0=math.sqrt(2*mu*entry)
    phi=math.atan2(-v*h0/mu,1.)
    h=p*math.sqrt(v*v+2*mu/p)
    vt=h/entry
    vr=-math.sqrt(v*v+2*mu/entry-vt*vt)
    anomaly=math.atan2(vr*h/mu,h*vt/mu-1)
    c,s=math.cos(anomaly-phi),math.sin(anomaly-phi)
    radial=c*north+s*along
    tangential=c*along-s*north
    y0=np.r_[entry*radial,vr*radial+vt*tangential]
    def f(t,y):
        x=y[:3]
        dist=np.linalg.norm(x)
        rel=y[3:]+np.array([w*x[1],-w*x[0],0.])
        d=np.interp(dist-r,knots,rho)
        g=-mu*x/dist**3-d*rel*np.linalg.norm(rel)/(2*beta)
        return np.concatenate((y[3:],g))
    def exit_at(t,y):
        return np.linalg.norm(y[:3])-entry
    exit_at.terminal=True
    exit_at.direction=1
    traj=solve_ivp(f,(0,4800),y0,rtol=3e-10,atol=1e-7,method='DOP853',events=exit_at,max_step=2.)
    assert traj.status==1
    x=traj.y[:3,-1]
    velocity=traj.y[3:,-1]
    a=1/(2/np.linalg.norm(x)-velocity@velocity/mu)
    ecc=math.sqrt(1-np.linalg.norm(np.cross(x,velocity))**2/(mu*a))
    ap=a*(1+ecc)-r
    errors.append(abs(ap-float(row['apo'])))
    print(row['body'],int(beta),round(goal/1000),round(ap-goal,3))
print('DOP853 vs fixed RK4 altitude difference (m) max',max(errors),'median',np.median(errors))
assert len(errors)==60 and max(errors)<150
