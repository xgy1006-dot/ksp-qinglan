"""Read KSP craft and local stock part definitions without changing saves.
Write anonymous numerical launch-tree fixtures for the C# preflight checks."""
from pathlib import Path
import re,csv
base=Path(__file__).resolve().parents[1]
root=base.parent
out=base/'Records'/'Ascent'
def tree(text):
    # ConfigNode subset: preserve duplicate fields and nested modules.
    stack=[{}];key=None
    for line in text.splitlines():
        s=line.partition('//')[0].strip()
        if not s:continue
        if s=='{':
            entry={}
            stack[-1].setdefault(key,[]).append(entry)
            stack.append(entry)
        elif s=='}':
            if len(stack)>1:stack.pop()
        elif '=' in s:
            k,v=s.split('=',1)
            stack[-1].setdefault(k.strip(),[]).append(v.strip())
        else:key=s
    return stack[0]
def one(obj,key,default=''):
    return obj.get(key,[default])[0]
def num(obj,key,default=0):
    return float(one(obj,key,default))
defs={}
for pack in ['Squad','SquadExpansion']:
    for file in (root/'GameData'/pack).rglob('*.cfg'):
        if 'Parts' not in file.parts:continue
        for d in tree(file.read_text(encoding='utf-8-sig',errors='replace')).get('PART',[]):
            name=one(d,'name').replace('_','.')
            if name:defs[name]=d
density={'LiquidFuel':.005,'Oxidizer':.005,'SolidFuel':.0075,'MonoPropellant':.004,
         'ElectricCharge':0,'Ablator':.001,'XenonGas':.0001,'Ore':.01,'IntakeAir':.005}
def parse(path):
    nodes=tree(path.read_text(encoding='utf-8-sig'))['PART']
    ids={one(p,'part'):i for i,p in enumerate(nodes)}
    parents={ids[k]:i for i,p in enumerate(nodes) for k in p.get('link',[]) if k in ids}
    result=[]
    for i,p in enumerate(nodes):
        name=one(p,'part').rsplit('_',1)[0]
        d=defs[name]
        wet=num(d,'mass')+num(p,'modMass')
        fuel={}
        for r in p.get('RESOURCE',d.get('RESOURCE',[])):
            key=one(r,'name')
            mass=num(r,'amount')*density[key]
            wet+=mass
            if one(r,'flowState','True')!='False':fuel[key]=mass
        mods={one(m,'name'):m for m in p.get('MODULE',[])}
        action='None';f=isp=sl=0
        for m in d.get('MODULE',[]):
            k=one(m,'name')
            module=mods.get(k,{})
            if one(module,'stagingEnabled','True')=='False':continue
            if k in ('ModuleEnginesFX','ModuleEngines'):
                props={one(z,'name') for z in m.get('PROPELLANT',[])}
                action='Motor' if props=={'Oxidizer','LiquidFuel'} else 'Other'
                f=num(m,'maxThrust')*num(module,'thrustPercentage',100)/100
                curve={float(u.split()[0]):float(u.split()[1]) for u in one(m,'atmosphereCurve',{}).get('key',[])}
                isp=curve.get(0,0);sl=curve.get(1,0)
            if k=='ModuleDecouple':action='Separator' if one(m,'isOmniDecoupler')=='true' else 'Decouple'
            if k=='ModuleProceduralFairing':action='Fairing'
            if k in ('ModuleAnchoredDecoupler','ModuleParachute','LaunchClamp'):action='Other'
            if k=='ModuleCommand' and action=='None':action='Control'
        x,_,z=map(float,one(p,'pos').split(','))
        result.append([path.stem,i,parents.get(i,-1),name,int(num(p,'istg',-1)),action,wet,fuel.get('LiquidFuel',0),fuel.get('Oxidizer',0),f,isp,sl,x,z])
    print(path.stem,len(result),round(sum(a[6] for a in result),4),'t',[(a[3],a[4],a[5]) for a in result if a[5]!='None'][:12])
    return result
if __name__=='__main__':
    wanted={'发电模块运载火箭','抓取火箭','通信卫星火箭','新运载火箭','货运火箭','无人登minis火箭','星系探索飞船','多人运载火箭'}
    files=[base/'Jool'/'QL-J5.craft']+sorted(p for p in (root/'saves').glob('*/Ships/VAB/*.craft') if p.stem in wanted)
    with (out/'parts.csv').open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.writer(f)
        w.writerow(['craft','id','parent','part','stage','action','wet','fuel','oxidizer','thrust','isp','sea','x','z'])
        for file in files:
            try:w.writerows(parse(file))
            except KeyError as e:print('missing',file.stem,e)
