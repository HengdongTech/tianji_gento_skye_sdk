"""Render this pair of trials as standalone HTML. Use print backgrounds for PDF."""
from pathlib import Path
import os,json
import numpy as np
os.chdir(Path(__file__).resolve().parent)
data=json.loads(Path('findings.json').read_text())
a,b=data['trials']
runs=data['matched']
def get(name):return np.genfromtxt(name+'.csv',delimiter=',',names=True)
x,y=map(get,['W1_tracking','W2_tracking'])
w,v1,v2=[get(r['label']+'_common') for r in runs]
assert len(w)==len(v1)==len(v2)==604
assert len(y)==1207 and b["gap_count_in_half"]==[2]*50
assert a["meta"]["reason"]=="over 20 ms stall, discarded stale command"
assert b["meta"]["reason"]=="invalid feedback or excessive following error"
page=[]
out=page.append
def section(num,tag,title,intro):
    if num>1:out('</section>')
    out(f'<section id="p{num}"><header>GENTO SKYE　 /　 MoveFlipOneNewHome　71<span>{tag}　　0{num} / 03</span></header><h1>{title}</h1><p class="intro">{intro}</p>')
def h(t):out(f'<h2>{t}</h2>')
def text(t):out(f'<p>{t}</p>')
def note(t):out(f'<aside>{t}</aside>')
def foot(t):out(f'<footer>{t}</footer>')
def table(labels,rows):
    out('<div class="over"><table><thead><tr>'+''.join('<th>'+t+'</th>' for t in labels)+'</tr></thead><tbody>')
    for row in rows:out('<tr>'+''.join(f'<td>{s}</td>' for s in row)+'</tr>')
    out('</tbody></table></div>')
def lr(vals):return ' / '.join('%.2f'%i for i in vals)
def plot(label,t,lines,xx,yy,ht=154,threshold=None,highlight=None):
    colors=['#116f89','#da602d','#7155a3']
    labels=list(lines)
    valid=(t>=xx[0])&(t<=xx[-1])
    rows=np.stack([t[valid]]+[v[valid] for v in lines.values()],axis=1)
    X=lambda z:54+(z-xx[0])*646/(xx[-1]-xx[0])
    Y=lambda z:ht-23-(z-yy[0])*(ht-37)/(yy[-1]-yy[0])
    out('<figure tabindex="0" aria-label="'+label+'"><figcaption><span>'+label+'</span>'+''.join(f'<b style="color:{c}">━ {n}</b>' for n,c in zip(labels,colors))+'</figcaption>')
    out(f'<svg viewBox="0 0 730 {ht}">')
    if highlight:out(f'<rect x="{X(highlight[0])}" y="14" width="{X(highlight[1])-X(highlight[0])}" height="{ht-37}" fill="#f9ecde"/>')
    for v in yy:out(f'<path d="M54 {Y(v)}H700" stroke="#d6e2e4"/><text x="45" y="{Y(v)+4}" text-anchor="end">{v:g}</text>')
    for v in xx:out(f'<text x="{X(v)}" y="{ht-5}" text-anchor="middle">{v:g}</text>')
    out(f'<text x="724" y="{ht-5}">s</text>')
    if threshold:
        v,msg=threshold
        out(f'<path stroke="#aa4541" stroke-width="1.4" stroke-dasharray="6,4" d="M54 {Y(v)}H700"/><text x="56" y="{Y(v)-4}" style="fill:#aa4541">{msg}</text>')
    for k,c in enumerate(colors[:len(labels)]):
        pts=' '.join(f'{X(r[0]):.2f},{Y(r[k+1]):.2f}' for r in rows)
        out(f'<polyline points="{pts}" fill="none" stroke="{c}" stroke-width="1.85" stroke-linejoin="round"/>')
    out(f'<path class="cross" stroke="#3c515a" stroke-dasharray="3,2" d="M0 14V{ht-23}"/></svg><output></output>')
    out('<script type="application/json">'+json.dumps(dict(labels=labels,rows=rows.round(6).tolist(),lo=xx[0],hi=xx[-1]),ensure_ascii=False,allow_nan=False)+'</script></figure>')
out('''<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>EP71 同轨迹真机测试｜WBC 与方案五</title>
<style>
*{box-sizing:border-box}body{margin:0;color:#163449;background:#eaf0f0;font:15px/1.6 "Noto Sans CJK SC","Microsoft YaHei",sans-serif;font-variant-numeric:tabular-nums}section{margin:18px auto;padding:34px 4%;max-width:940px;scroll-margin-top:60px;background:white}nav,header,figcaption{display:flex;justify-content:space-between;align-items:center;gap:13px}nav{position:sticky;top:0;z-index:3;background:#183949;padding:10px 12px;justify-content:center;font-size:14px}nav a{color:white;text-decoration:none}header{padding-bottom:8px;color:#166882;font-size:.89em;font-weight:700;border-bottom:2px solid #165369}h1,h2{color:#0b3448;line-height:1.35;margin:.7em 0 .32em}h1{font-size:1.8em}h2{font-size:1.2em}p{margin:.4em 0}.intro{font-size:1.065em}table{border-collapse:collapse;white-space:nowrap;width:100%;font-size:.96em}.over{overflow:auto;margin:.6em 0}td,th{padding:.32em .68em;text-align:right;border-bottom:1px solid #dae4e5}td:first-child,th:first-child{text-align:left}th{background:#e5f1f3;color:#15516a}footer{font-size:.87em;color:#506779;margin:.65em 0}aside{margin:.65em 0;padding:.65em .88em;border-left:3px solid #cf632f;background:#fff3e7}figure{position:relative;margin:.55em 0 .5em}figcaption{font-size:.9em;justify-content:flex-end;flex-wrap:wrap}figcaption span{margin-right:auto}svg{display:block;width:100%;cursor:crosshair}svg text{fill:#4b6877;font-size:12px}output{position:absolute;top:27px;background:#132e42ee;color:white;white-space:pre;pointer-events:none;font-size:12px;padding:6px 10px;border-radius:3px}.cross,output{display:none}
@media(max-width:650px){body{font-size:14px}nav{font-size:12px}section{margin:9px 0;padding:18px 12px}h1{font-size:1.48em}figcaption{font-size:.81em;gap:.55em}header{font-size:.76em}svg text{font-size:15px}}
@page{size:A4;margin:13mm 14mm}
@media print{*{print-color-adjust:exact;-webkit-print-color-adjust:exact}body{background:white;font-size:10.65pt;line-height:1.54}section{padding:0;margin:0;break-after:page;max-width:none}section:last-of-type{break-after:auto}.over{overflow:visible}nav,.web,.cross,output{display:none!important}td,th{padding:.28em .5em}h1{font-size:17.5pt}figure{margin:.55em auto}}
</style><nav><a href="#p1">两次退出</a><a href="#p2">左臂跟踪</a><a href="#p3">与方案五对比</a></nav>''')
section(1,'现场日志','两次 1 倍速都提前停止，原因不同','首次控制循环停顿超时，第二次触发关节跟踪保护。最长记录覆盖正式轨迹的 <b>38.9%</b>，两次都未到双手靠近段。现有记录不能评价整段回放或抓取表现。')
table(['同一条 15.600 秒录制','第一次　_wkk5mr8','第二次　gzkszmz8'],[
 ['最后发布时刻 / 录制时长占比',*[f"{r['last_sent']:.3f} s　/　{r['pct']:.1f}%" for r in [a,b]]],
 ['正式段指令数 / 新反馈数',*[f"{r['n']} / {r['obs']['n']}" for r in [a,b]]],
 ['正式段平均发布频率',*[f"{r['cmd']['hz']:.2f} Hz" for r in [a,b]]],
 ['已发布间隔最大值',*[f"{r['cmd']['gap']['max']:.3f} ms" for r in [a,b]]],
 ['正式段单步均值 / 最大值',*[f"{r['step_ms']['mean']:.3f} / {r['step_ms']['max']:.3f} ms" for r in [a,b]]],
 ['全程等待前漏拍 / 等待结束迟到','0 / 6','3 / 5'],
 ['首层 / 次层 QP 失败 / 自碰撞停车','0 / 0 / 0','0 / 0 / 0'],
 ['退出码 / 末目标时间','1 / −1','1 / −1']])
h('第一次　20.517 ms 的停顿导致指令被丢弃')
text('控制器在等待结束时检查与上次等待结束之间的间隔。超过 20 ms 就丢弃待发指令并退出。只有已发送的拍才写进 CSV，所以文件中最大间隔 14.308 ms 与摘要中 20.517 ms 可以同时成立。未保存的那拍无法区分计算、调度或发布阻塞各占多少。')
h('第二次　长间隔集中在早段，跟踪保护在后面触发')
plot('正式段 · ms',y['sent_s'],{'相邻发布间隔':y['gap_ms'],'单步计算':y['step_ms']},[0,1,2,3,4,5,6.1],[0,5,10,15],157,highlight=(1.55,1.75))
text('第二次在 1.58–1.70 s 左右集中出现 3 次等待前漏拍。随后 1.71 s 附近，指令正解对滤后目标的左手位置差一度达 3.78 mm。最后一次 ≥10 ms 的发布间隔结束于 2.088 s，距第二次退出约 4 s。')
note('<b>值得复查的重复现象</b>　两次都在正式开始约 1.6 s 附近出现时序异常。现有两次记录不足以把它归因于某个关节姿态、碰撞计算或操作系统。建议单独记录反馈读取、求解、等待和每路发布耗时。')
foot('两份轨迹与方案五原录制 SHA-256 一致。原始 469 帧，1 倍速，10 Hz 低通，身体 / 手部模型阈值 20 / 5 mm，夹爪无指令，头部保持。以正式播放首拍的 time_s 为零，进度按最后发布时刻估计，不代表已执行的几何路程。')
section(2,'故障定位','最可能超限的是左臂第 3 关节','左 J3 已记录的最大检查差为 <b>9.801°</b>，低于运行限值 10°。下一拍若仍读到最后一帧反馈，差值将达到 <b>10.121°</b>。触发拍缺失，不能把推算值当作传感器实测值。')
plot('第二次 · 左 J3 角度 / °',y['time_s'],{'上一拍指令':y['prev_L3_deg'],'本拍反馈':y['feedback_L3_deg']},[5.6,5.7,5.8,5.9,6,6.06],[-60,-50,-40,-30,-20],141)
plot('第二次 · 绝对跟踪差 / °',y['time_s'],{'左 J3':y['guard_L3_deg'],'左 J5':y['guard_L5_deg'],'左 J4':y['guard_L4_deg']},[5.6,5.7,5.8,5.9,6,6.06],[0,2,4,6,8,10,12],134,(10,'10° 运行限值'))
h('最后三拍如何判断')
table(['循环时刻','上一条已发','本拍反馈','实际检查差','本拍新发'],[
 [f"{r['time_s']:.5f} s",*[f"{r[k]:.3f}°" for k in ['prev_L3_deg','feedback_L3_deg','guard_L3_deg','cmd_L3_deg']]] for r in y[-3:]])
text('最后约半秒内，反馈连续 50 次都是每两拍更新一次，最后一行刚读到新反馈。若下一拍继续使用 −44.357°，与新发的 −54.478° 相差 10.121°。若已经读到更新的反馈，差值就可能不同。')
text('末 200 ms 左 J3 指令平均变动 74.9°/s，反馈仅 49.2°/s，检查差从 4.71° 升至 9.63°。同期最慢求解 1.44 ms、最大发布间隔 7.03 ms。左 J5、左 J4 已记录检查差峰值分别为 8.82°、7.39°，升降最大 8.45 mm。')
note('<b>先补故障记录，再决定是否调参。</b> 在检查抛出异常前保存关节名、上一条已发指令、反馈值、反馈时间戳与年龄。保留现有关节和停顿保护。若核实是跟踪受限，再对比降低速度或局部减速对这一段的影响。')
text('第二次正式段共 1,207 拍。指令正解与滤波目标相比，有 23 拍至少一手的位置差超过 1 mm 或姿态差超过 0.5°，集中在 1.69–1.74 s、5.94–5.98 s 及最后 3 拍。这是离线评分标准，与关节停机阈值分开统计。')
foot('判断依据为 loop.cpp 第 52–59、83–89、112–115 行。缺失、过期和非有限反馈在 ros_transport.cpp 第 112–136 行有独立报错。本次 CSV 到上一条成功发送为止。项目目录中未找到这两次同期额外的 ROS bag。')
section(3,'同轨迹对照','WBC 发布间隔更均匀，左右手表现不同','只比较第二次 WBC 与方案五两次完整记录共有的 <b>0.02–6.05 s</b>。对齐后每 10 ms 取一点，共 604 个时间点。方案五按第一条正式关节指令对齐，WBC 按第一拍正式目标开始计时。')
h('沿原录制时间线，双手走到哪里了')
plot('左手相对原录制的位置差 · mm',w['time_s'],{'WBC':w['ref_fb_L_mm'],'方案五 A':v1['ref_fb_L_mm'],'方案五 B':v2['ref_fb_L_mm']},[0,1,2,3,4,5,6.05],[0,25,50,75,100],145,highlight=(5.6,6.05))
rows=[]
for name,k,u,stat in [('对原录制 · 平均 mm','reference_feedback','mm','mean'),('对原录制 · 峰值 mm','reference_feedback','mm','max'),('对原录制 · 平均姿态 °','reference_feedback','deg','mean'),('对已发指令 · 平均 mm','command_feedback','mm','mean')]:
    rows.append([name,*[lr(r[k][u][stat]) for r in runs]])
rows+=[['发布间隔 P99 · ms',*[f"{r['cadence']['gap']['p99']:.2f}" for r in runs]],
       ['发布间隔 ≥10 ms 占比',*[f"{r['cadence']['pct10']:.2f}%" for r in runs]],
       ['左 J2 / J3 的跟踪差峰值 °',*[lr(r['joint_max'][4:6]) for r in runs]],
       ['左 J3 / J5 指令活动范围 °',*[lr([r['joint_span'][i] for i in [5,7]]) for r in runs]]]
table(['TCP 指标按左 / 右排列','WBC 第二次','方案五 A','方案五 B'],rows)
h('为什么 WBC 对指令跟得更近，对原始左手却更远')
text('WBC 反馈相对已发指令的平均位置差较小，但原录制到发布指令本身有约 57 ms 的等效时移，含 30 Hz 目标更新、插值、滤波和发布。左手从原录制到反馈的拟合时移约 211 ms，方案五约 162 / 168 ms。事后移位后，三组左手位置 RMS 都约 12 mm。时移只用于解释曲线，不代表网络延迟。')
text('方案五在同一段末尾也出现约 10° 的左 J2、J3 跟踪差。旧版发布层做增量限幅，没有采用这版 WBC 相同的逐拍保护。两次能跑完不代表它消除了跟踪滞后。WBC 减少了 J5 行程，同时让 J3 和升降承担了更多运动。')
note('<b>对下一步的意义</b>　如果关注动作完成率，历史方案五为 2/2，本次 WBC 为 0/2。如果关注沿途精度，需按左右手和动作阶段分别判断。WBC 的 6.06 s 之后完全没有本次实测，尤其不能据此评价约 9.5 s 的双手靠近动作。')
foot('TCP 由反馈关节经同一 URDF 正解，未使用外部测量。表中关节差按统一时刻插值计算，和第 2 页的逐拍保护差不同。WBC 按首次读到新反馈的时刻取样，发布按 sent_s，方案五采用 ROS 消息时间戳。头部和夹爪策略也有区别。')
out(r'''</section><script>
for(const f of document.querySelectorAll('figure')){
 const {labels,rows,lo,hi}=JSON.parse(f.querySelector('script').textContent);
 const svg=f.querySelector('svg'),label=f.querySelector('output'),cross=f.querySelector('.cross');
 let j=0;
 function show(i){
  j=Math.max(0,Math.min(rows.length-1,i));const r=rows[j],x=54+646*(r[0]-lo)/(hi-lo);
  cross.setAttribute('transform','translate('+x+',0)');cross.style.display='block';
  label.textContent=r[0].toFixed(4)+' s\n'+labels.map((v,n)=>v+'   '+r[n+1].toFixed(3)).join('\n');
  label.style.left=x>365?'7%':'auto';label.style.right=x>365?'auto':'3%';label.style.display='block';
 }
 function hide(){cross.style.display=label.style.display='none'}
 svg.addEventListener('pointermove',e=>{
  const rect=svg.getBoundingClientRect(),t=lo+((e.clientX-rect.left)*730/rect.width-54)/646*(hi-lo);
  let a=0,b=rows.length-1;
  while(a<b){const m=(a+b)>>1;if(rows[m][0]<t)a=m+1;else b=m}
  show(a&&t-rows[a-1][0]<rows[a][0]-t?a-1:a)
 });
 svg.addEventListener('pointerleave',hide);f.addEventListener('blur',hide);
 f.addEventListener('keydown',e=>{if(e.key==='ArrowLeft'||e.key==='ArrowRight'){e.preventDefault();show(j+(e.key==='ArrowRight'?1:-1))}if(e.key==='Escape')hide()});
}
</script></html>''')
Path('report.html').write_text(''.join(page))
