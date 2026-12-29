"""Generate stock QL-J5B service module with removable, inverted landing craft."""
from pathlib import Path
from math import sin,cos,pi
import re
here=Path(__file__).resolve().parents[1]/"Jool"
base=(here/"QL-J5A.craft").read_text(encoding="utf-8-sig")
parent="probeStackLarge_4133800100"
def q(axis,a):
    return tuple(sin(a/2) if i==axis else 0 for i in range(3))+(cos(a/2),)
def mul(a,b):
    x,y,z,w=a
    i,j,k,h=b
    return w*i+x*h+y*k-z*j,w*j+y*h+z*i-x*k,w*k+z*h+x*j-y*i,w*h-x*i-y*j-z*k
def fmt(v):return ','.join(f"{a:.10g}" if abs(a)>1e-9 else '0' for a in v)
I=q(0,0); flip=q(0,pi)
nodes=[]
def add(name,h,parentIndex=None,local=(0,0,0),rot=I,extra=""):
    index=len(nodes)
    name+=f"_{4143200100+index}"
    if parentIndex is None:
        prev=nodes[-1] if nodes else dict(y=56,r=I,name=parent)
        inv=index>0
        y=prev['y']+.19
        # Top of the first collar mates to inverted top. All later pieces attach by their tops.
        if index==1:y=prev['y']+prev['h'][0]+h[0]
        if index>1:y=prev['y']-prev['h'][1]+h[0]
        x=z=0
        r=flip if inv else I
        rel=flip if index==1 else I
        own='bottom' if index==0 else 'top'
        link=f"attN = {own},{prev['name']}_0|{h[1 if index==0 else 0]}|0"
        if index>0:
            side='top' if index==1 else 'bottom'
            prev["links"]+=[f"link = {name}",f"attN = {side},{name}_0|{prev['h'][0 if index==1 else 1]}|0"]
    else:
        prev=nodes[parentIndex]
        x,y,z=local
        y=prev["y"]-y
        z=-z
        r=mul(flip,rot);rel=rot
        link=f"srfN = srfAttach,{prev['name']}"
        prev["links"].append(f"link = {name}")
    kv=dict(part=name,partName='Part',persistentId=3798001000+index,pos=fmt((x,y,z)),attPos='0,0,0',
        attPos0=fmt(local if parentIndex!=None else (0,(y-prev['y'])*(1 if index<=1 else -1),0)),
        rot=fmt(r),attRot=fmt(I),attRot0=fmt(rel),mir='1,1,1',symMethod='Radial',autostrutMode='Off',
        rigidAttachment=True,istg=-1,resPri=0,dstg=0,sidx=-1,sqor=-1,sepI=-1,attm=0,modCost=0,modMass=0,modSize='0,0,0')
    nodes.append(dict(name=name,y=y,r=r,h=h,links=[link],fields=kv,extra=extra))
    return index
port="""MODULE
{
 name = ModuleDockingNode
 stagingEnabled = False
 crossfeed = False
}"""
add('dockingPort2',(.2828832,0),extra=port)
add('dockingPort2',(.2828832,0),extra=port)
add('probeStackSmall',(.10,-.10))
add('batteryBank',(.1108553,-.1108553))
add('advSasModule',(.1990267,-.1990267))
rcs=add('RCSFuelTank',(.2853027,-.2853027),extra="""RESOURCE
{
 name = MonoPropellant
 amount = 32
 maxAmount = 120
 flowState = True
 isTweakable = True
 hideFlow = False
}""")
tank=add('fuelTank',(.981725,-.9125))
add('liquidEngine3.v2',(0,-.83),extra="""MODULE
{
 name = ModuleEngines
 stagingEnabled = False
}""")
for i in range(4):
    a=pi*i/2
    add('landingLeg1-2',None,tank,(.816*sin(a),-.735,.816*cos(a)),mul(q(1,a),q(0,-35*pi/180)))
    a+=pi/4
    add('RCSBlock.v2',None,tank,(.707*cos(a),.28,-.707*sin(a)),q(1,a))
for sign in [1,-1]:
    add('rtg',None,rcs,(sign*.94,0,0),q(2,-sign*pi/2))
def emit(n):
    lines=[f'{k} = {v}' for k,v in n['fields'].items()]+n['links']+n['extra'].splitlines()
    for k in ('EVENTS','ACTIONS','PARTDATA'):lines.extend([k,'{','}'])
    return 'PART\n{\n'+'\n'.join(' '+s for s in lines)+'\n}\n'
base=base.replace('QL-J5A','QL-J5B').replace('InflatableHeatShield_4133800099',nodes[0]['name'])
base=re.sub('description = .*','description = Vall modular orbiter / isolate both ports / lander engine manual only / no aerocapture',base)
base=base.replace('size = 3.75,57,3.75','size = 3.75,62,3.75')
base=base[:base.index('PART\n{\n part = dockingPort2')]+''.join(map(emit,nodes))+base[base.index('PART\n{\n part = rtg_4133800098'):]
base=re.sub(r'369002(\d{4})',r'379800\1',base)
(here/'QL-J5B.craft').write_text(base,encoding="utf-8")
# Vacuum test article without launch stages. No orbit or resource cheats during the mission.
unit=base[:base.index("PART\n{\n part = Decoupler.2")]
unit=re.sub(r"^ (link|attN) = .*Decoupler.2.*\n","",unit,flags=re.M)
unit=re.sub(r'^ pos = (.*?),(.*?),(.*?)$',lambda m:f' pos = {m[1]},{float(m[2])-39:.8f},{m[3]}',unit,flags=re.M)
unit=unit.replace('0,56,0','0,17,0').replace('3.75,62,3.75','3.75,24,3.75')
(here/'QL-J5B-Orbit.craft').write_text(unit.replace('ship = QL-J5B','ship = QL-J5B-Orbit'),encoding="utf-8")

