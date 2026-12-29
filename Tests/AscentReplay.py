"""Fit a drag area from the first 105 seconds of the last complete recorded launch.
Validation uses the remaining climb of the same historical flight, never starts KSP."""
from pathlib import Path
import re,math,numpy as np
from scipy.optimize import least_squares
from scipy.integrate import solve_ivp
base=Path(__file__).resolve().parents[1]
raw=(base/'Records'/'Jool'/'Flight.log').read_text(encoding='utf-8-sig').splitlines()
lines=[a for a in raw if a.startswith('[QLA]')]
i=max(i for i,a in enumerate(lines) if 'step=0 ' in a)
pat=r'\[QLA\] ([\d.]+) step=(\d+) h=([\d.]+) ap=([-\d.]+) speed=([\d.]+) pitch=([-\d.]+).* m=([\d.]+)'
data=np.array([m.groups() for l in lines[i:] if (m:=re.match(pat,l))],float)
data=data[data[:,1]<5]
t0=data[0,0];data[:,0]-=t0
R=600000.;mu=3.5316e12;w=2*np.pi/21549.42518309
H=[0,1241,2440,3597,4715,5794,6837,7843,8815,10786,12101,13417,16678,21143,26978,33594,42082,49312,56670,62301,70000]
P=[101.325,84.029,69.681,57.78,47.909,39.721,32.932,27.301,22.632,15.368,11.873,9.173,4.842,2.05,.6906,.2202,.05768,.01754,.004592,.001497,0]
def segment(y,t,stop,mass,force,isp,sea,cd):
    flow=force/(9.80665*isp)
    def f(z,state):
        r,u,v=state
        h=r-R
        T=np.interp(h,[0,8815,16050,25729,37879,41129,57440,68798,70000],[288.15,216.65,216.65,228.65,270.65,270.65,214.65,186.95,186.95])
        p=np.interp(h,H,P)
        speed=math.hypot(u,v-r*w)
        pitch=math.radians(np.interp(z,data[:,0],data[:,5]))
        m=mass-flow*(z-t)
        a=force*(1+(sea/isp-1)*p/101.325)/m
        q=p*speed**2/(2*287.05*T)
        mach=speed/math.sqrt(1.4*287.05*T)
        incidence=pitch-math.atan2(u,v-w*r)
        d=q*(cd[0]*(1+.7*math.exp(-((mach-1.05)/.34)**2))+cd[1]*max(0,min(1,(mach-.95)*2)))/m/max(1,speed)
        l=q*cd[2]*math.sin(incidence)*math.cos(incidence)/m/max(1,speed)
        return u,a*math.sin(pitch)-u*d+v*v/r-mu/r**2+l*(v-w*r),a*math.cos(pitch)-(v-w*r)*d-u*v/r-l*u
    return solve_ivp(f,(t,stop),y,method='DOP853',rtol=2e-8,atol=1e-6,max_step=.6,dense_output=True).sol
def evaluate(area,last=75):
    r=R+data[0,2];y=[r,0,w*r]
    end1=(302.325-143.7802)*315*9.80665/4000
    start2=279724187.301-t0+.02
    end2=start2+(108.29-84.2411)*310*9.80665/1500
    predicted=[]
    for t,end,mass,force,isp,sea in [(0,end1,302.325,4000,315,295),(end1,start2,143.78,0,1,1),(start2,end2,108.29,1500,310,285),(end2,220,84.24,0,1,1)]:
        if t>=last:break
        sol=segment(y,t,min(last,end),mass,force,isp,sea,area)
        ts=data[(data[:,0]>=t)&(data[:,0]<min(last,end)),0]
        if len(ts):
            r,u,v=sol(ts)
            predicted.extend(zip(r-R,np.hypot(u,v-w*r)))
        y=sol(end) if end<=last else y
    return np.array(predicted)-data[:len(predicted),:][:,[2,4]]
area=least_squares(lambda x:(evaluate(x,105)/[20,1]).ravel(),[8.,6.,8.],bounds=(0,80),diff_step=.001).x
res=evaluate(area,210)
print('fit on first 105s, area/extra supersonic area/lift slope',area)
for a,b in ((0,105),(105,122),(122,175),(175,210)):
    mask=(data[:,0]>=a)&(data[:,0]<b)
    err=res[mask[:len(res)]]
    print('t',a,b,'n',len(err),'rms altitude m, speed m/s',np.sqrt(np.mean(err**2,axis=0)),'max',abs(err).max(axis=0))
assert np.max(abs(res[:,1]))<100 and np.max(abs(res[:,0]))<6000
