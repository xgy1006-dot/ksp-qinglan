"""Rebuild the flight report from the isolated in-game telemetry."""
from pathlib import Path
import csv,json
root=Path(__file__).resolve().parents[1]/'Records'
with (root/'Flight160.csv').open(encoding='utf-8-sig') as file:
    data=[list(map(float,row)) for row in list(csv.reader(file))[1:]]
assert len(data)==1426 and data[-1][1]==2
for row in reversed(data):
    row[0]=round(row[0]-data[0][0],3)
def x(i):return 62+800*data[i][0]/data[-1][0]
def y(h):return 244-(h/1000-80)*2.5
def line(col,color):
    points=' '.join(f'{x(i):.2f},{y(row[col]):.2f}' for i,row in enumerate(data))
    return f'<polyline fill="none" stroke="{color}" stroke-width="2.6" points="{points}"/>'
plot=''.join(f'<path d="M62 {y(k*1000)}h800" stroke="#dae4e9"/><text x="20" y="{y(k*1000)+4}">{k}</text>' for k in range(80,161,20))
plot+=line(9,'#2160b8')+line(8,'#087663')+line(10,'#c26413')
for i,title in enumerate(['出发','中途修正','圆化']):
    j=next(j for j,r in enumerate(data) if r[1]==i and r[5]>0)
    plot+=f'<path d="M{x(j)} 35v220" stroke="#82969e" stroke-dasharray="4 5"/><text text-anchor="middle" x="{x(j)}" y="22">{title}</text>'
doc="""<!doctype html><html lang="zh"><meta charset="utf-8"><meta name="viewport" content="width=device-width">
<title>青岚实飞记录 · Kerbin 160 km</title>
<style>body{font:16px/1.7 'Microsoft YaHei',sans-serif;color:#153043;background:#eef3f5;margin:0}main{max-width:920px;margin:auto;padding:3vw}small,a{color:#156c61}h1{font-size:clamp(22px,4vw,34px);margin:.25em 0}section{background:white;padding:2vw;border-radius:14px;margin:18px 0}svg,input{width:100%;accent-color:#087663}text{font-size:13px;fill:#456171}table{width:100%;border-collapse:collapse;text-align:right}td,th{padding:8px;border-bottom:1px solid #dce5eb}td:first-child,th:first-child{text-align:left}output{font-size:15px;font-variant-numeric:tabular-nums}p{margin:.6em 0}.key{font-weight:bold;font-size:1.2em;color:#087663}</style>
<main><small>青岚飞控　/　KSP 1.12.5　/　单机存档副本</small><h1>j20 中继卫星 · 160 km 圆化实飞</h1>
<p>从 82.67 × 139.99 km 的椭圆轨道出发，自动执行两次主点火和一次中途修正。起始轨道来自前两轮试烧。</p>
<section><div class="key">圆化后近地点低 3.33 m，远地点高 1.37 m</div>
<p>高度 ktUnit　 <span style="color:#2160b8">● 远地点</span>　<span style="color:#087663">● 近地点</span>　<span style="color:#c26413">● 飞船海拔</span></p>
<svg viewBox="0 0 890 270" role="img" aria-label="轨道高度随游戏时间变化">PLOT<path id="marker" stroke="#182d38" stroke-width="1.5" d="M862 34v221"/></svg>
<input id="cursor" aria-label="按游戏时间查看遥测" type="range" min="0" max="1123.238" step="0.01" value="1123.238">
<output id="readout"></output><p><small>拖动滑块查看实际采样。滑行段使用原版时间加速。快速修正时只采得一个有推力的样本。</small></p></section>
<section><h2>点火结果</h2><table><tr><th>阶段</th><th>计划 Δv<br>m/s</th><th>预计满限推时间<br>秒</th><th>实际指令时长<br>秒</th></tr>
<tr><td>升轨</td><td>39.934</td><td>41.318</td><td>41.50</td></tr>
<tr><td>修正</td><td>0.03863</td><td>0.040</td><td>0.22</td></tr>
<tr><td>圆化</td><td>56.760</td><td>58.715</td><td>58.90</td></tr></table>
<p>修正前后，同一目标时刻的预报位置误差从 26.68 m 降至 0.88 m。实际指令时长包含末段降油门。全程质量减少约 53.61 kg。</p>
<p>本次按反作用轮能抵消的偏心力矩将油门限制在约 3%。仅验证这艘飞船在 Kerbin 的一次完整升轨。跨天体实际飞行和联机表现尚未验证。</p></section>
<a href="Flight160.csv">遥测 CSV</a>　<a href="Flight160.log">执行日志</a>　<a href="../Transfer.md">操作说明</a>
</main><script>
const data=DATA, slider=document.getElementById('cursor');
function update(){let r=data.reduce((a,b)=>Math.abs(a[0]-slider.value)<Math.abs(b[0]-slider.value)?a:b);
document.getElementById('marker').setAttribute('d','M'+(62+800*r[0]/data[data.length-1][0])+' 34v221');
document.getElementById('readout').textContent='T + '+r[0].toFixed(2)+' 秒　海拔 '+r[10].toFixed(1)+' m　推力 '+r[5].toFixed(3)+' kN　质量 '+(r[3]*1000).toFixed(2)+' kg　加速 '+r[2].toFixed(1)+' 倍';}
slider.oninput=update;update();</script></html>"""
(root/'Flight160.html').write_text(doc.replace('PLOT',plot).replace('DATA',json.dumps(data,separators=(',',':'))).replace('ktUnit','km'),encoding='utf-8')
