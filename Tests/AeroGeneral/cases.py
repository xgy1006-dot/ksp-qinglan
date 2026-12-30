"""Summarise both cost envelopes. Run after run.ps1 and run.ps1 -Parity."""
from pathlib import Path
import pandas as pd
out=Path(__file__).resolve().parents[2]/'Records/AeroCapture/General'
def minimum(folder):
    return pd.read_csv(folder/'matrix.csv').query("rank=='minimum'").set_index('case')
d=minimum(out)
base=minimum(out/'Parity')
f=pd.read_csv(out/'reject.csv')
assert len(d)==len(base)==60
assert (base.loc[d.nCap>0,'nCap']>0).all()
assert base.loc[base.nCap>0,'saveMin'].min()>=0
print('Parity:',base.groupby(['mode','nCap']).size().to_dict())
print('Additional:',list(base.index[(base.nCap>0)&(d.nCap==0)]))
action={'thermal':'隔热或降低来速','Escape':'加大预制动','exit-orbit':'核对出气轨道边界',
        'BeyondSOI':'先动力捕获','q':'减小动压','fuel':'增加可用推进剂',
        'dv-budget':'改用动力或调整任务节省量'}
errors={'thermal':'超温','Escape':'未捕获','exit-orbit':'出气轨道','BeyondSOI':'超 SOI','q':'动压',
        'dv-budget':'Δv 预算','fuel':'缺燃料'}
mode={'bound':'束缚','direct':'直接','pre':'预捕获'}
def label(r):
    return mode[r['mode']]+str(r.nCap) if r.nCap else '—'
with open(out/'Cases.md','w',encoding='utf8') as w:
    def write(t):print(t,file=w)
    write('# 60 组判定与任务预算对照\n')
    write('主任务要求束缚轨道至少省 45%，到达至少省 15%。平价对照只要求不多耗 Δv。两列数字均为 11 条扰动轨迹需要的最少预留圈数。成本为标称，节省取最坏值，时间为最大总入气秒数。')
    write('拒绝栏列各路径在搜索中遇到的淘汰原因，建议只指出复查方向。热结果均未经游戏认证。逐圈数据见 [passes.csv](passes.csv)，淘汰样本见 [reject.csv](reject.csv)。\n')
    write('|案例|主任务|保守|平价|最坏温限|成本 m/s|至少节省 m/s|入气 s|判定补充|')
    write('|---|---|---|---|---:|---:|---:|---:|---|')
    for name,r in d.iterrows():
        cost=base.loc[name]
        if r.nCap:
            alt=str(r.nCap+1) if r.alternative=='improved' else '—'
            note={'cap':'达圈数上限','no-risk-gain':'多一圈无显著改善','no-feasible-extra':'未找到合格的多一圈方案','improved':'多一圈改善余量'}[r.alternative]
            write(f'|{name}|{label(r)}|{alt}|{label(cost)}|{r.heatWorst:.2%}|{r.dv:.2f}|{r.saveMin:.2f}|{r.airWorst:.1f}|{note}|')
        else:
            reasons=f[f['case']==name]
            note='，'.join(mode[typ]+'遇到'+'、'.join(errors.get(t,t) for t in sorted(set(g.reason))) for typ,g in reasons.groupby('mode'))
            nextstep='可按平价重算' if cost.nCap else '、'.join(action[t] for t in ['thermal','fuel','BeyondSOI','dv-budget','Escape'] if t in set(reasons.reason))
            write(f'|{name}|—|—|{label(cost)}|—|—|—|—|{note}。{nextstep}|')
