"""Identify a local yaw model from the archived QL-01 pulse, without modifying KSP."""
import csv, math
from pathlib import Path
import numpy as np
from scipy.optimize import least_squares

root = Path(__file__).resolve().parents[1]
with (root / 'Records/QL-01.csv').open(encoding='utf-8-sig') as f:
    rows = list(csv.DictReader(f))
obs = [r for r in rows if 304.36 <= float(r['time_s']) <= 310.61]
beta = np.array([float(x['beta_deg']) for x in obs])
cmd = np.array([float(x['right_deg'])-float(x['left_deg']) for x in obs])
def replay(p):
    gain,damp,lag,rest,delay = p
    x = old = -.05
    rate = yaw = left = right = 0.
    dt = .02
    values = []
    for k in range((len(beta)-1)*26+1):
        rate += dt/(.08+dt)*((x-old)/dt-rate)
        old = x
        start = .52-delay
        pulse = max(0,min((k+1)*dt,start+.65)-max(k*dt,start))/dt
        u = x+.72*rate+2.2*pulse
        setting = math.copysign(min(8.,3*math.sqrt(21/27*abs(u))),u) if abs(u)>=.055 else 0.
        if k%26==0:
            values.append((x,setting))
        left += (max(0,-setting)-left)*dt/(lag+dt)
        right += (max(0,setting)-right)*dt/(lag+dt)
        yaw += dt*(gain*(right*right-left*left)-damp*yaw+rest*(x+.05))
        x -= dt*yaw
    return np.array(values).T

def loss(p):
    a,b = replay(p)
    return np.r_[a[:6]-beta[:6],.08*(b[:6]-cmd[:6])]

solutions = [least_squares(loss,[.4,.35,.15,.1,t],bounds=([.05,0,.01,-.5,.12],[2,3,.45,1,.51])) for t in [.23,.31,.39]]
p=min(solutions,key=lambda x:x.cost).x
a,b=replay(p)
print('yaw gain damping lag restoring pulse advance',p)
print('beta fit RMSE',np.mean((beta[:6]-a[:6])**2)**.5,'recovery RMSE',np.mean((beta[6:]-a[6:])**2)**.5)
print('observed / simulation / observed command / model')
for r in zip(beta,a,cmd,b):
    print('%6.3f %6.3f %6.3f %6.3f'%r)
assert len(obs)>=10 and np.max(abs(beta-a))<.35

