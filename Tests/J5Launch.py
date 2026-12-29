"""QL-J5A dedicated pitch law replay with QL-J5 flight-fit drag perturbed for folded shield."""
from pathlib import Path
from scipy.integrate import solve_ivp
from math import sin,cos,exp,atan2,hypot,radians,sqrt,pi,log
import numpy as np,csv
base=Path(__file__).resolve().parents[1]
folder=base/'Records/J5A'
r0=600000;mu=3.5316e12;w=2*pi/21549.42518309
H=[0,1241,2440,3597,4715,5794,6837,7843,8815,10786,12101,13417,16678,21143,26978,33594,42082,49312,56670,62301,70000]
P=[101.325,84.029,69.681,57.78,47.909,39.721,32.932,27.301,22.632,15.368,11.873,9.173,4.842,2.05,.6906,.2202,.05768,.01754,.004592,.001497,0]
def profile(drag,lag):
 def step(start,duration,y,F,isp,sea,event=None):
  def rhs(t,z):
   r,u,v,m,pitch,dv=z
   vr=v-r*w
   h=r-r0
   speed=hypot(u,vr)
   T=np.interp(h,[0,8815,16050,25729,37879,41129,57440,68798,70000],[288.15,216.65,216.65,228.65,270.65,270.65,214.65,186.95,186.95])
   pressure=np.interp(h,H,P)
   target=90 if speed<65 else max(0,90*exp(-(speed-65)/740)-.004*speed)
   rate=max(-.5,min(.5,(radians(target)-pitch)/lag))
   a=F*(1+(sea/isp-1)*pressure/101.325)/m
   q=pressure*speed**2/(2*287.05*T)
   mach=speed/sqrt(1.4*287.05*T)
   alpha=pitch-atan2(u,vr)
   d=q*drag*(7.833*(1+.7*exp(-((mach-1.05)/.34)**2))+6.61*max(0,min(1,(mach-.95)*2)))/m/max(1,speed)
   l=q*18.727*sin(alpha)*cos(alpha)/m/max(1,speed)
   return u,a*sin(pitch)-u*d+v*v/r-mu/r**2+l*vr,a*cos(pitch)-vr*d-u*v/r-l*u,-F/(9.80665*isp),rate,a
  res=solve_ivp(rhs,(start,start+duration),y,events=event,rtol=1e-8,atol=1e-7,max_step=.5)
  if event and res.status!=1:raise RuntimeError('did not reach cutoff')
  return res.t[-1],res.y[:,-1]
 def ap(t,z):
  r,u,v=z[:3];a=1/(2/r-(u*u+v*v)/mu)
  return a*(1+sqrt(max(0,1-(v*r)**2/(mu*a))))-r0-90200
 ap.terminal=True
 y=[r0+120,0,(r0+120)*w,302.325,pi/2,0]
 t,y=step(0,(302.325-143.80)*315*9.80665/4000,y,4000,315,295)
 y[3]=108.29
 t,y=step(t,1.35,y,0,1,1)
 t,y=step(t,48*310*9.80665/1500,y,1500,310,285,ap)
 def outer(t,z):return z[0]-r0-70200
 outer.terminal=True
 if y[0]<r0+70200:t,y=step(t,350,y,0,1,1,outer)
 r,u,v,m,_,dv=y
 a=1/(2/r-(u*u+v*v)/mu);e=sqrt(1-(r*v)**2/(mu*a));ra=a*(1+e)
 close=sqrt(mu/ra)-r*v/ra;ve=310*9.80665
 mean=atan2(r*u/sqrt(mu*a),1-r/a)-r*u/sqrt(mu*a)
 lead=(ve*m/1500)*(1-exp(-close/ve)*(1+close/ve))/(close/ve)
 margin=(pi-mean)*sqrt(a**3/mu)-lead
 fuel=m*exp(-close/ve)-60.29
 return drag,lag,ra-r0,close,margin,fuel,dv+close
data=[profile(d,l) for d in [.8,1,1.2,1.4,1.6] for l in [.3,.6,1.0,1.3]]
with (folder/'ascent.csv').open('w',newline='') as f:
 cw=csv.writer(f);cw.writerow('dragScale lag Ap close margin fuel2 dV'.split());cw.writerows(data)
for row in data:print(' '.join(str(round(v,2)) for v in row))
assert all(75000<r[2]<110000 and r[4]>9 and r[5]>.1 for r in data)
