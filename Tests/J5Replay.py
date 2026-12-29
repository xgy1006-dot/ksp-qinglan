"""Independent DOP853 entry, aerodynamic moments and stability screen. SI except t and kN."""
from MoonStates import load,names,state,norm,base,bodies,prop,raw
import numpy as np, csv, math,re
from scipy.integrate import solve_ivp
from scipy.interpolate import CubicHermiteSpline
from scipy.optimize import brentq
load()
folder=base/'Records/J5A'
def rows(name):
 with (folder/name).open() as f:return list(csv.DictReader(f))
cfg=(base.parent/'Physics.cfg').read_text(encoding='utf-8-sig')
def curve(name):
 x,y,l,r=np.array([s.strip().split() for s in re.findall(r'key = ([^\n]+)',cfg.split('DRAG_'+name+' ')[1].split('}')[0])],float).T
 # incoming and outgoing derivatives can be different
 c=[CubicHermiteSpline(x[j:j+2],y[j:j+2],[r[j],l[j+1]]) for j in range(len(x)-1)]
 def sample(v):
  if v<=x[0]:return y[0]
  if v>=x[-1]:return y[-1]
  return float(c[np.searchsorted(x,v)-1](v))
 return sample
tip,tail,side,mult,cd,pw,reyn=[curve(k) for k in ['TIP','TAIL','SURFACE','MULTIPLIER','CD','CD_POWER','PSEUDOREYNOLDS']]
a=np.loadtxt(folder/'faces.csv',delimiter=',').reshape((-1,6,2))
basecd=np.vectorize(cd)(a[:,:,1])
h,pressure,temp,sun=np.loadtxt(folder/'air.csv',delimiter=',').T
gas=3779.3
w=math.pi/18000
R=6000000;gm=282528004209995;edge=R+200000;ve=350*9.80665
stack=rows('stack.csv')[:16]
def air(r,v):
 z=min(h[-1],r-R)
 t=np.interp(z,h,temp)+30*np.interp(z,h,sun)
 rho=np.interp(z,h,pressure)*1000/(gas*t)
 m=v/math.sqrt(1.43*gas*t)
 area=a[:,:,0]*basecd**pw(m)
 per=area@np.array([side(m),side(m),tip(m),tail(m),side(m),side(m)])*.8*mult(m)*reyn(rho*v)
 return rho*v*v/2,per,rho,t,m
def motion(t,s):
 x,y,z,u,v,b=s;dx=u+w*y;dy=v-w*x
 r=math.sqrt(x*x+y*y+z*z);speed=math.sqrt(dx*dx+dy*dy+b*b)
 q,cda,*_=air(r,speed)
 d=-q*cda.sum()/mass/speed
 g=-gm/r**3
 return u,v,b,g*x+d*dx,g*y+d*dy,g*z+d*b
def done(t,s):return norm(s[:3])-edge
done.terminal=True;done.direction=1
def stability(sol):
 # Worst-axis pitch, with all component forces treated as adverse (no lift stabilization).
 # CoP from the stock shield config. Add 1 m to cover center-of-pressure uncertainty.
 wet=np.array([float(q['mass']) for q in stack])
 y=np.array([float(q['y']) for q in stack])
 reserve=np.array([float(q['fuel'])+float(q['ox']) for q in stack])
 wet-=reserve*(wet.sum()-mass/1000)/reserve.sum()
 com=y@wet/wet.sum()
 inertia=wet@((y-com)**2+np.array([.2,5,.04,.04,.2,.25,.6,5,.25,.25,.25,.25,.25,.25,.25,.5]))
 y[1]-=2.5
 dt=.04
 ts=np.arange(0,sol.t[-1],dt)
 X=sol.sol(ts)
 arm=[];force=[];speed=[];qmax=0;hmax=0
 for x,y0,z,u,v,b in X.T:
  r=math.sqrt(x*x+y0*y0+z*z);vel=math.sqrt((u+w*y0)**2+(v-w*x)**2+b*b)
  q,area,rho,T,m=air(r,vel)
  arm.append(q*area@(abs(y-com)+1)/1000)
  force.append(q*area.sum()/1000)
  speed.append(vel);qmax=max(qmax,q/1000);hmax=max(hmax,math.sqrt(rho)*vel**3*1e-9)
 # Simplified closed-loop response. Inject a sudden angular error at peak loading.
 out=[];peakIndex=int(np.argmax(arm))
 for wheels in (2,4,6,8):
  torque=30*wheels+1.5
  for angle0 in (.5,1,1.5,2):
   angle=0;rate=0;largest=0;peak=0;bad=False
   for j,coeff in enumerate(arm):
    if j==peakIndex:angle+=math.radians(angle0)
    # constant 2cm transverse CoP offset and 20% uncertainty in aerodynamic torque
    cmd=np.clip(-inertia*(5.5**2*angle+10.5*rate),-torque,torque)
    peak=max(peak,abs(cmd))
    rate+=dt*(cmd+1.2*coeff*math.sin(angle)+.02*force[j])/inertia
    angle+=dt*rate
    largest=max(largest,abs(angle))
    if largest>math.radians(10):bad=True;break
   out.append([route,wheels,angle0,com,inertia,max(arm),qmax,max(force),hmax,peak,math.degrees(largest),int(not bad)])
 return out
def verify(route,band):
 global mass
 a=next(r for r in raw if r[0]==route and r[1]=='Jool')
 rec=next(r for r in rows('compare.csv') if r['route']==route and float(r['band'])==band)
 seq=rows(route+'-%.2f.csv'%band)
 epoch=float(a[2])
 xi,vi=np.array(a[8:14],float).reshape((2,3))
 U=np.cross(xi,vi);U/=norm(U)
 e=vi@vi-2*gm/norm(xi)
 rp=R+float(rec['pe']);vt=math.sqrt(rp*(rp*e+2*gm))/norm(xi)
 vin=np.cross(U,xi/norm(xi))*vt-xi/norm(xi)*math.sqrt(vi@vi-vt*vt)
 inbound=prop(np.r_[xi,vin],gm,float(a[3])-epoch+500)
 entry=brentq(lambda t:norm(inbound(t)[:3])-edge,0,float(a[3])-epoch)
 t=np.linspace(0,entry,48001)
 pos=inbound(t)[:3]
 gap=min(np.min(norm(pos-state(b,t+epoch,gm)[:3],axis=0))/bodies[b][3] for b in names)
 assert gap>1.1
 initial=inbound(entry);maxerr=0
 for i,row in enumerate(seq):
  mass=48130*math.exp(-float(row['spent'])/ve)
  sol=solve_ivp(motion,(0,4000),initial,events=done,method='DOP853',dense_output=True,rtol=1e-10,atol=1e-8,max_step=1.8)
  assert sol.status==1
  x,v=sol.y[:,-1].reshape((2,3))
  pole=np.cross(x,v)
  ev=np.cross(v,pole)/gm-x/norm(x)
  ra=(1+norm(ev))/(2/norm(x)-v@v/gm)
  err=ra-R-float(row['ap']);maxerr=max(maxerr,abs(err))
  if i==0:
   print(route,'min moon SOI',round(gap,3),'first ap diff',round(err,1))
   moments.extend(stability(sol))
  assert abs(err)<600 and ra>R+250000
  if i+1==len(seq):break
  # Each apoapsis is re-targeted to the next requested osculating periapsis.
  rp=R+float(seq[i+1]['aimPe'])
  a=(rp+ra)/2;ee=1-rp/a
  h0=math.sqrt(gm*rp*ra/a)
  c=(h0*h0/(gm*edge)-1)/ee;s=-math.sqrt(1-c*c)
  X=ev/norm(ev);Y=np.cross(pole/norm(pole),X)
  initial=np.r_[edge*(c*X+s*Y),gm/h0*((ee+c)*Y-s*X)]
 print(route,'passes',len(seq),'max ap diff m',round(maxerr,2))
moments=[]
for route in ['direct','passive']:verify(route,.3)
with (folder/'moments.csv').open('w',newline='') as f:
 cw=csv.writer(f);cw.writerow('route wheels kick_deg com_y I slope_kNm_rad q_kPa F_kN heat peak_cmd peak_deg held'.split());cw.writerows(moments)
for r in moments:print(r[0],r[1],r[2],round(r[-2],3),r[-1])
