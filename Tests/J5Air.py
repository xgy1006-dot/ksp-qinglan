"""Build an independent stock QL-J5A craft and numerical fixtures from this install."""
from LaunchCraft import *
import struct,math,hashlib
from scipy.interpolate import CubicHermiteSpline
import numpy as np
folder=base/'Records'/'J5A'
folder.mkdir(exist_ok=True)
source=(base/'Jool'/'QL-J5.craft').read_text(encoding='utf-8-sig')
header=source.partition('\nPART\n')[0]
header=header.replace('QL-J5','QL-J5A').replace('3571547200','3690020000').replace('52,','57,').replace('QingLan Jool Explorer','Jool aerocapture / nose first / inflate in vacuum only / keep shield attached')
old=tree(source)['PART']
def label(p):return one(p,'part').rsplit('_',1)[0]
names=[label(old[i]) if i is not None else 'InflatableHeatShield' for i in [0,None,1,1,3,4,5,6,7,7,7,7,7,7,7,*range(8,18)]]
ids=[n+'_'+str(4133800100-i) for i,n in enumerate(names)]
parents=[-1,0,0,0,0]+list(range(4,len(names)-1))
def node(i,s):
 d=defs[names[i]]
 return float(one(d,'node_stack_'+s).split(',')[1])
def v(x,y):return f'{x:.9g},{y:.9g},0'
pos=[]; parts=[]
for i,j in enumerate([0,2,1,1,3,4,5,6,7,7,7,7,7,7,7,*range(8,18)]):
 p=old[j];d=defs[names[i]];par=parents[i];rev=i==1
 x=0;rot='0,0,0,1'
 if i==0:y=56
 elif rev:
  y=pos[0][1]+node(0,'top')+node(i,'bottom')
  rot='1,0,0,0'
 elif i in [2,3]:
  sign=1 if i==2 else -1
  x=sign*(1.25-node(i,'bottom'));y=56
  rot=f'0,0,{-sign*.707106781186548},0.707106781186548'
 else:y=pos[par][1]+node(par,'bottom')-node(i,'top')
 pos.append((x,y))
 data={k:t[0] for k,t in p.items() if k not in ['link','attN'] and type(t[0])==str}
 data.update(part=ids[i],persistentId=str(3690020001+i),pos=v(x,y),rot=rot,attRot0=rot,attPos0=v(x,y if i==0 else y-pos[par][1]))
 if i==1:data.update(istg='-1',autostrutMode='Root')
 lines=['PART','{']+[' '+k+' = '+z for k,z in data.items()]
 def att(s,k):return f' attN = {s},{ids[k]}_0|{node(i,s):.9g}|0'
 if i in [2,3]:lines.append(' srfN = srfAttach,'+ids[0])
 elif i:lines.append(att('bottom' if rev else 'top',par))
 for k,a in enumerate(parents):
  if a==i:
   lines.append(' link = '+ids[k])
   if k not in [2,3]:lines.append(att('top' if k==1 else 'bottom',k))
 if i==6:
  for n,maxval in [('LiquidFuel',720),('Oxidizer',880)]:
   lines+=[' RESOURCE',' {','  name = '+n,'  amount = '+str(round(maxval*(8-2.58)/8,6)),'  maxAmount = '+str(maxval),'  flowState = True','  isTweakable = True','  hideFlow = False',' }']
 if i==1:
  for n in ['ModuleDecouple','ModuleJettison']:lines+=[' MODULE',' {','  name = '+n,'  stagingEnabled = False',' }']
 parts+=lines+[' EVENTS',' {',' }',' ACTIONS',' {',' }',' PARTDATA',' {',' }','}']
path=base/'Jool'/'QL-J5A.craft'
path.write_text(header+'\n'+'\n'.join(parts)+'\n',encoding='utf-8')
st=parse(path)
assert len(st)==25 and [p[2] for p in st]==parents and len(set(ids))==25
assert [p[4] for p in st if p[4]>=0]==list(range(5))
assert abs(sum(p[6] for p in st)-302.325)<.001 and abs(sum(p[6] for p in st[:16])-48.13)<.001
assert abs(sum(p[7]+p[8] for p in st[:16])-37.42)<.001
assert all(math.dist(pos[k],(0,float(one(old[k-7],'pos').split(',')[1])-3))<.0001 for k in range(15,25))
with (folder/'stack.csv').open('w',newline='') as f:
 w=csv.writer(f);w.writerow('name id parent part stage action mass fuel ox thrust isp sea x z y'.split())
 for k,p in enumerate(st):w.writerow(p+[pos[k][1]])
print('Mass checks passed, 37.42 t propellant / 10.71 t dry / 48.13 t parking')
db=tree((root/'PartDatabase.cfg').read_text(encoding='utf-8-sig'))
def cube(n):
 c=one(defs[n],'DRAG_CUBE',{}) or next(one(z,'DRAG_CUBE',{}) for z in db['PART'] if one(z,'url').split('/')[-1].replace('_','.')==n)
 choices=c['cube'];s=next((z for z in choices if z.startswith('Clean,')),choices[0])
 return np.array(s.split(',')[1:19],float).reshape(6,3)[:,:2]
cubes=np.stack([cube(n) for n in names[:16]])
# +Y,-Y with reverse shield. RTGs are rotated +/-90 about Z.
cubes[1]=cubes[1,[0,1,3,2,5,4]]
cubes[2]=cubes[2,[2,3,1,0,4,5]]
cubes[3]=cubes[3,[3,2,0,1,4,5]]
for i,k in zip([1,0,*range(4,15)],[0,*range(4,16)]):
 overlap=min(cubes[i,3,0],cubes[k,2,0])
 cubes[i,3,0]-=overlap;cubes[k,2,0]-=overlap
np.savetxt(folder/'faces.csv',cubes.reshape(16,12),delimiter=',',fmt='%.9g')
cfg=tree((root/'Physics.cfg').read_text(encoding='utf-8-sig'))
# Read only numerical Hermite knots from the local planet data. Match marker and verify layout.
with (root/'KSP_x64_Data'/'sharedassets9.assets').open('rb') as f:
 import mmap
 with mmap.mmap(f.fileno(),0,access=mmap.ACCESS_READ) as a:
  ix=a.find(struct.pack('<ff',123450.,22.260000228881836))
  assert ix>0
  b=a[ix-1064:ix+150]
def spline(i):
 n=struct.unpack_from('<i',b,i)[0];assert 1<=n<=10
 x,y,l,r=np.array([struct.unpack_from('<4f',b,i+4+28*j) for j in range(n)]).T
 assert np.allclose(l[1:-1],r[1:-1])
 l[0]=r[0]
 return CubicHermiteSpline(x,y,l)
lat=np.arange(0.,91.)
np.savetxt(folder/'latitude.csv',np.array([lat,spline(348)(lat),spline(484)(lat)]).T,delimiter=',',fmt='%.10g')
molar,gamma=struct.unpack_from('<dd',b,88)
assert abs(molar-.0022)<1e-6 and abs(gamma-1.43)<1e-5
h=np.arange(0,200001,100.)
press=spline(976)(h);press[-1]=0.;temp=spline(128)(h);sun=spline(724)(h)
assert min(press)>-1e-7 and temp[-1]==350
press=np.maximum(press,0)
np.savetxt(folder/'air.csv',np.array([h,press,temp,sun]).T,delimiter=',',fmt='%.12g')
# Use the very same KSP curves for standalone replay and the in-game profile.
def values(seq):return ','.join(str(float(x)) for x in seq)
code=['// Numerical stock profile generated by Tests/J5Air.py. Faces are in vehicle coordinates.','namespace QingLan.Transfers { internal static partial class J5Drag {']
for key in ['TIP','TAIL','SURFACE','MULTIPLIER','PSEUDOREYNOLDS','CD','CD_POWER']:
 rows=one(cfg,'DRAG_'+key)['key']
 code+=['static readonly double[] '+key+'={'+values(' '.join(rows).split())+'};']
code+=['internal const double Factor='+str(num(cfg,'dragMultiplier')*num(cfg,'dragCubeMultiplier'))+',Gas='+str(8.31446/molar)+',Gamma='+str(gamma)+';']
code+=['static readonly double[] Faces={'+values(cubes.flatten())+'};','} }']
(base/'Source'/'Profiles'/'J5AirData.cs').write_text('\n'.join(code)+'\n',encoding='utf-8-sig')
print('shield front area, raw Cd',cubes[1,2], 'density at 170km base',press[1700]*1000*molar/(8.31446*temp[1700]))
