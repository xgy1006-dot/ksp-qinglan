"""Rebuild the self-contained HTML view. Requires markdown-it-py."""
from pathlib import Path
from html import escape as esc
import re
from collections import defaultdict
from markdown_it import MarkdownIt
p=Path(__file__).resolve().parent
def read(file):
    return (p/file).read_text(encoding='utf-8-sig')
api=defaultdict(list)
for row in read('API.txt').splitlines():
    name,kind,sig=row.split('|',2)
    api[name].append((kind,sig))
count=sum(map(len,api.values()))
md=MarkdownIt("commonmark",{"html":False}).enable('table')
doc=read("Handbook.md")
bits=re.split(r'^## (\d{2})　([^\n]+)\n',doc,flags=re.M)
nav=[]
parts=[]
def section(num,title,body):
    nav.append(f'<a href="#s{num}"><i>{num}</i>{esc(title)}</a>')
    parts.append(f'<section id="s{num}"><h2><i>{num}</i>{esc(title)}</h2>{body}</section>')
for i in range(1,len(bits),3):
    num,title,body=bits[i:i+3]
    h=md.render(body)
    h=re.sub(r'<h3>([\d.]+)　(.*?)</h3>',lambda m:f'<h3 id="p{m[1].replace(".","-")}"><a href="#p{m[1].replace(".","-")}">{m[1]}</a>　{m[2]}</h3>',h)
    for path in ['ReadOnly.cs','MathCore.cs','Checks.cs']:
        h=h.replace('href="'+path+'"', 'href="#'+path.replace('.cs','')+'"')
    h=h.replace('<table>','<div class="table"><table>').replace('</table>','</table></div>')
    h=h.replace('<p><strong>','<p class="tip"><strong>')
    section(num,title,h)
kindzh={'field':'字段','property':'属性','delegate':'委托签名','method':'方法'}
a=[f'<p>从本机程序集选取 {len(api)} 个类型、{count} 条成员及委托调用签名。名称区分大小写。清单展示声明类型自己的精选成员，未展开基类成员、泛型约束和可选参数默认值。静态委托字段与其 Invoke 签名分列。</p><p><a href="API.txt">纯文本清单</a>　<a href="Extract.ps1">提取脚本</a></p>']
for t,entries in api.items():
    a.append(f'<details id="api-{t}"><summary>{t}<small>{len(entries)} 条</small></summary>')
    for k,s in entries:
        a.append(f'<div class="sig"><span>{kindzh[k]}</span><code>{esc(s)}</code></div>')
    a.append('</details>')
section('08','接口签名索引',''.join(a))
samples=[]
for fn,label in [('ReadOnly','KSP 只读示例'),('MathCore','纯数学函数'),('Checks','离线检查')]:
    samples.append(f'<details id="{fn}"><summary>{label}　{fn}.cs</summary><p><a href="{fn}.cs">源文件</a></p><pre><code>{esc(read(fn+".cs"))}</code></pre></details>')
section('09','C# 示例与检查','<p>以下是编译检查对应的代码快照。示例没有注册飞行回调，也不会写入活动载具。</p>'+''.join(samples))
template=read('view.html.in')
for marker,value in {'@@CONTENT@@':''.join(parts),'@@NAV@@':''.join(nav),'@@COUNT@@':str(count)}.items():
    template=template.replace(marker,value)
for u in re.findall('href="([^"]+)"',template):
    if u.startswith('#'): assert ('id="'+u[1:]+'"') in template,u
    elif not u.startswith('https://'): assert (p/u).exists(),u
assert '@@' not in template
(p/'index.html').write_text(template,encoding='utf-8')
print(len(parts),'chapters,',len(api),'types,',count,'entries. Local references OK.')

