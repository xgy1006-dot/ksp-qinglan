"""Generate QL-01 from the local SPH airframe. The source stays read-only."""
from pathlib import Path
import re
root=Path(__file__).resolve().parents[2]
base=root/'saves/001/Ships/SPH/飞翼布局测试.craft'
header,*p=base.read_text(encoding='utf-8-sig').split('\nPART\n')
def field(s,key):
    return re.search(r'(?m)^\s*'+key+r' = (.*)$',s)[1]
def setf(s,key,value):
    s,n=re.subn('(?m)^(\\s*'+key+' = ).*$',lambda m:m[1]+str(value),s,count=1)
    assert n,key
    return s
def name(i):
    return field(p[i],'part')
def vec(x):return ','.join(f'{v:.8g}' for v in x)
def pos(i):return [float(v) for v in field(p[i],'pos').split(',')]
assert len(p)==33 and name(22).startswith('airlinerCtrlSrf_')
for key,value in [('ship','QL-01'),('description','青岚 01 | 无尾飞翼 · 双侧开裂式阻力舵 | F8 飞控'),('size','18.8,4.2,8.1'),('persistentId','3804248201'),('vesselType','Plane')]:
    header=setf(header,key,value)
# The forward wing, engine pods, undercarriage and tip wings retain their build geometry.
keep=[*range(14),16,17,22,23,24,25,26,27,28]
def link(parent,child):
    p[parent]=p[parent].replace('\n\tEVENTS\n','\n\tlink = '+name(child)+'\n\tEVENTS\n',1)
for i in keep:
    for j in set(range(33))-set(keep):
        p[i]=p[i].replace('\n\tlink = '+name(j)+'\n','\n')
for k,sign in enumerate([-1,1]):
    i=16+k
    elev=27+k
    link(3+k,i)
    xyz=[sign*.70,10,-2.18]
    old=pos(i)
    for key,value in [('pos',vec(xyz)),('srfN','srfAttach,'+name(3+k)+',COL,0|0|0,1|0|0,0|0|0'),('attPos','0,0,0'),('attPos0','-0.08930345,'+str(-1.44518947)+',0'),('attRot','0,0,0,1'),('attRot0','0,0,0,1'),('rot',field(p[3+k],'rot'))]:
        p[i]=setf(p[i],key,value)
    p[elev]=setf(p[elev],'pos',vec([a+b-c for a,b,c in zip(pos(elev),xyz,old)]))
    p[elev]=setf(p[elev],'ignoreYaw','True')
    # A shallow gap between the two leaves measured along the local wing normal.
    top=22+k
    centre=pos(top)
    for key in ['ignorePitch','ignoreRoll','ignoreYaw']: p[top]=setf(p[top],key,'True')
    p[top]=setf(p[top],'deployAngle',0)
    p[top]=re.sub(r'(?m)^\tsym = .*\n','',p[top])
    for layer in (1,-1):
        leaf=top if layer==1 else 33+k
        if layer==-1:
            p.append(setf(setf(p[top],'part','airlinerCtrlSrf_'+str(4171660110+k)),'persistentId',3822330710+k))
            keep.append(leaf)
            link(12+k,leaf)
        delta=.061*layer
        p[leaf]=setf(p[leaf],'pos',vec([centre[0]-sign*.259*delta,centre[1]+.966*delta,centre[2]]))
        p[leaf]=setf(p[leaf],'attPos',vec([0,0,delta if not k else -delta]))
        p[leaf]=setf(p[leaf],'deployInvert','False' if layer==1 else 'True')
p[26]=setf(p[26],"pos","0,9.20,0.892170966")
p[26]=setf(p[26],"attPos","0,0,0.18001347")
p[26]=setf(setf(p[26],"autoFriction","False"),"frictionMultiplier",0.05)
for i in (24,25):
    p[i]=setf(p[i],"steeringEnabled","False")
    p[i]=setf(p[i],"pos",vec([pos(i)[0],9.47,-2.441875]))
    p[i]=setf(p[i],"attPos",vec([-.081082 if i==24 else .081082,0,0]))
for i in [12,13,22,23,33,34]:
    x,y,z=pos(i)
    p[i]=setf(p[i],"pos",vec([x,y,z+1.23]))
for i in [12,13]:
    p[i]=setf(p[i],"attPos",vec([-.04349129 if i==12 else .04349129,.9797936,.01590204]))
p[26]=setf(p[26],"autoSpringDamper","False")
p[26]=setf(p[26],"springTweakable",2)
p[26]=setf(p[26],"damperTweakable",1.5)
for k,sign in enumerate([-1,1]):
    i=15-k
    keep.append(i)
    p[i]=re.sub(r'(?m)^\tlink = .*\n','',p[i])
    link(0,i)
    for key,value in [('pos',vec([sign*.59,10,.4])),('attPos','0,0,0'),('attPos0',vec([sign*.59,.4,0])),('rot',field(p[3+k],'rot')),('attRot','0,0,0,1'),('attRot0',field(p[3+k],'attRot0')),('srfN','srfAttach,'+name(0)+',COL,0|0|0,1|0|0,0|0|0')]:
        p[i]=setf(p[i],key,value)
# Flatten the 15 degree tip dihedral so sideslip creates less rolling moment.
import math
def rot_z(q,a):
    x,y,z,w=[float(t) for t in q.split(',')]
    c,s=math.cos(a/2),math.sin(a/2)
    return vec([c*x-s*y,c*y+s*x,c*z+s*w,c*w-s*z])
for k,sign in enumerate([-1,1]):
    a=-sign*math.pi/12
    cx,cy,_=pos(12+k)
    for j in [12+k,22+k,33+k]:
        x,y,z=pos(j)
        p[j]=setf(p[j],'pos',vec([cx+(x-cx)*math.cos(a)-(y-cy)*math.sin(a),cy+(x-cx)*math.sin(a)+(y-cy)*math.cos(a),z]))
        p[j]=setf(p[j],'rot',rot_z(field(p[j],'rot'),a))
    p[12+k]=setf(p[12+k],'attRot','0,0,0,1')
    p[12+k]=setf(p[12+k],'attRot0','0,0.70710678,0,-0.70710678')
names=[name(i) for i in keep]
edges=[x for i in keep for x in re.findall(r'(?m)^\tlink = (.*)$',p[i])]
assert sorted(names[1:])==sorted(edges) and len(set(names))==len(names)
assert len(set(field(p[i],'persistentId') for i in keep))==len(names)
for i in keep:
    for x in re.findall(r'(?m)^\tsym = (.*)$',p[i]):assert x in names
    if 'srfN = ' in p[i]: assert field(p[i],'srfN').split(',')[1] in names
out=root/'QingLan/Build/QL-01.craft'
out.write_text(header+''.join('\nPART\n'+p[i] for i in keep)+'\n',encoding='utf-8')
print(out,len(names),'parts')





