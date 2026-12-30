"""Independent consistency checks on the default matrix, plus the comparison figure."""
from pathlib import Path
import csv
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch
from matplotlib import font_manager

here=Path(__file__).resolve().parent
out=here.parents[1]/"Records/AeroCapture/General"
def read(name,base=out):
    return pd.read_csv(base/(name+".csv"))
d=read('matrix')
m=d[d['rank']=='minimum'].set_index('case')
a=read('passes')
parts=read('components')
vehicles=read('vehicles',here).set_index("vehicle")
bodies=read('bodies',here).set_index('body')
lim=read("missions",here).set_index('type')
spec=read("parts",here)
fine=read('fine')
reject=read('reject')
assert len(m)==len(vehicles)*len(bodies)*len(lim)==m.index.nunique()
assert set(m[m.nCap==0].index)<=set(reject['case'])
assert m.loc[m.nCap==0,'dv'].isna().all()
key=['case','rank','test','n']
assert not parts.duplicated(key+['id']).any()
checks=parts.groupby(key).agg(maximum=('ratio','max'),size=('id','size'))
a=a.join(checks,on=key)
assert np.allclose(a.stressHeat,a.maximum)
air={}
for body in bodies.index:
    with open(here/(body+'.csv'),encoding="utf-8-sig") as f:
        h=next(csv.reader(f))
    air[body]=tuple(map(float,h[1:]))
groups=a.groupby(['case','rank'])
maxfuel=maxorbit=0
for _,row in d[d.nCap>0].iterrows():
    name=row['case']
    u=groups.get_group((name,row['rank']))
    mu,r,top,_,soi=air[row.body]
    b=bodies.loc[row.body]
    v=vehicles.loc[row.vehicle]
    z=lim.loc[row.initial]
    config=spec[spec.vehicle==row.vehicle]
    dry=(config['count']*config.kgEach).sum()/1000
    assert (u['size']==config['count'].sum()).all()
    assert np.allclose(u.energyOut,-mu/(2*r+u.exitPe+u.exitAp),atol=.001,rtol=1e-9)
    assert (u.energyIn>u.energyOut).all()
    assert (u.minHeight>=.15*top).all() and (u.exitPe>=.12*top).all()
    goal=top+b.targetAboveAir_m
    assert (u.exitAp>=goal+1000).all() and (u.exitAp+r<min(soi,b.outerRadius_m)).all()
    assert u.n.max()==row.nCap<=z.maxPasses and u.test.nunique()==11
    assert u.qKPa.max()<=z.q_kPa and u.g.max()<=z.g and u.speed.max()<=z.maxSpeed
    assert u.air.max()<=z.maxPassSec and u.airTotal.max()<=z.totalAirSec
    assert np.isclose(u[['stressHeat','nominalHeat','throughTrimHeat']].max().max(),row.heatWorst)
    assert row.heatWorst<=z.heatRatio
    assert np.allclose(u.groupby("test").air.cumsum(),u.airTotal)
    assert np.allclose((u.coast+u.air).groupby(u.test).cumsum(),u.elapsed)
    end=u.groupby('test').tail(1)
    assert end.whyContinue.isna().all() and (end.closeTime>=end.elapsed).all()
    assert (end.closeTime<=z.missionSec).all() and (end.closeDV<=z.maxDv).all()
    assert np.allclose(end.vacuum-end.closeDV,end.planSaving)
    assert np.isclose(end.planSaving.min(),row.saveMin) and (end.planSaving>=end.vacuum*z.minSavingFraction).all()
    err=(v.wet_t*np.exp(-end.closeDV/(v.isp_s*9.80665))-dry-end.leftT).abs().max()
    maxfuel=max(err,maxfuel)
    assert err<1e-7 and end.leftT.min()>=0
    maxorbit=max(maxorbit,(end.finalPe-goal).abs().max(),(end.finalAp-goal-z.targetApAbovePe_m).abs().max())
    assert maxorbit<900
    best=m.loc[name]
    if row['rank']!='minimum':
        assert row.nCap==best.nCap+1
        assert (row.risk<=best.risk-.005 and row.heatWorst<=best.heatWorst+.00001)==(row['rank']=='extra')
assert len(fine)==11*len(d[(d.nCap>0)&(d['rank']!='noGain')])
assert fine.success.all(),fine[~fine.success]
print(f"PASS {len(m)} cases, {(m.nCap>0).sum()} candidates, {(d['rank']=='extra').sum()} improved, {(d['rank']=='noGain').sum()} non-improving")
print(f"PASS {len(a)} passes, {len(parts)} part records, mass error {maxfuel:.3g} t, goal error {maxorbit:.3f} m")
print(f"PASS {len(fine)} fine replays; max changes in heat ratio={fine.deltaHeat.abs().max():.6g}, dV={fine.deltaDV.abs().max():.6g} m/s, exit Ap={fine.maxApDiff.max():.4f} m")
font=next((x for x in ['Microsoft YaHei','SimHei','Noto Sans CJK SC'] if x in {f.name for f in font_manager.fontManager.ttflist}),None)
if not font: print("SKIP plot: Chinese font unavailable");raise SystemExit
plt.rcParams.update({'font.family':font,'axes.unicode_minus':False})
fig,ax=plt.subplots(figsize=(12,8.6),facecolor='#f6f7f9')
fig.subplots_adjust(0,0,1,1)
ax.set(xlim=(0,12),ylim=(0,12.1));ax.axis('off')
def label(x,y,text,fs=11,color='#183246',ha='center',bold=False):
    ax.text(x,y,text,fontsize=fs,ha=ha,va='center',weight='bold' if bold else 'normal',color=color)
label(.5,11.55,'大气减速  /  各工况需要预留几圈？',19,ha='left',bold=True)
label(.5,11,'左数为最少圈数上限，箭头后为余量改善的备选。下行是最坏温限占比，横线表示未找到合格方案。',11,ha='left')
for j,name in enumerate(vehicles.index):
    label(2.9+j*1.55,10.37,name,11,bold=True)
for i,typ in enumerate(['bound','arrival']):
    y=9.8-i*4.8
    label(.56,y+.43,['束缚轨道','双曲到达'][i],11,'#006d72',ha='left',bold=True)
    for k,body in enumerate(bodies.index):
        yy=y-.82*k-.14
        label(.58,yy,body,12,ha='left')
        for j,name in enumerate(vehicles.index):
            x=2.9+j*1.55
            line=m.loc[f'{body}-{name}-{typ}']
            base=line.nCap
            fill='#e6eaee' if not base else '#ffdcb6' if line.heatWorst>=.73 else '#c0ebe2'
            ax.add_patch(FancyBboxPatch((x-.71,yy-.35),1.42,.7,boxstyle='round,pad=0.016,rounding_size=.06',fc=fill,ec='none'))
            if not base:label(x,yy,'—',11,'#708495');continue
            first=str(base)+(' → '+str(base+1) if line.alternative=='improved' else '')
            label(x,yy+.12,first+(' *' if line['mode']=='pre' else ''),12,bold=True)
            label(x,yy-.16,f'{line.heatWorst:.1%}',9)
label(.52,.52,'* 需先动力预捕获     橙色距 78% 筛选线不足 5 个百分点     仅限本组任务预算与离散扰动，未经实飞认证',10,ha='left')
fig.savefig(out/'comparison.png',dpi=135)
