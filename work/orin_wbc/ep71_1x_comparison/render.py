"""Build a standalone HTML report from the archived EP71 analysis. No remote resources."""
import json, html, numpy as np
from pathlib import Path
from os import chdir
chdir(Path(__file__).resolve().parent)
def load(p):return json.loads(Path(p).read_text())
w,a,b=load("metrics.json")
pair=load("paired/paired.json")
k=load("paired/keyframes.json")
assert pair["source"]["sha256"]==k["input_sha256"] and w['meta']['samples']=='3223'
assert w['meta']['reason']=='completed' and w['meta']['exit']=='2'
def csv(p):return np.genfromtxt(p,names=True,delimiter=',')
log=csv('tracking.csv')
obs=csv('WBC.csv')
right=csv('right.csv')
cmd=csv('paired/paired.csv')
clip=csv('clip_b.csv')
htmls=[]
def add(t):htmls.append(t)
def page(n,tag,title,intro):
    if n>1:add('</section>')
    add(f'<section id="p{n}"><header><span>GENTO SKYE　 /　 EP71　 ·　 1×</span><b>{tag}　 /　 0{n}</b></header><h1>{title}</h1><p class="lead">{intro}</p>')
def table(header,rows):
    add('<div class="tbl"><table><thead><tr>'+''.join(f'<th>{v}</th>' for v in header)+'</tr></thead><tbody>')
    for row in rows:add('<tr>'+''.join(f'<td>{v}</td>' for v in row)+'</tr>')
    add('</tbody></table></div>')
def note(s):add('<div class="note">'+s+'</div>')
def text(s):add('<p>'+s+'</p>')
def small(s):add('<div class="small">'+s+'</div>')
def h(s):add('<h2>'+s+'</h2>')
def both(t,d=1):return ' / '.join(f'{v:.{d}f}' for v in t)
def line(t,series,ylims,xticks,unit,mark=None,ht=148):
    colors=['#116f88','#d3612f','#7356b2','#398456']
    labels=[u[0] for u in series]
    sel=(t>=xticks[0])&(t<=xticks[-1])
    line_data=np.stack([t[sel]]+[u[1][sel] for u in series],1)
    lo,hi=xticks[0],xticks[-1]
    x=lambda v:52+(v-lo)/(hi-lo)*650
    y=lambda v:ht-23-(v-ylims[0])/(ylims[-1]-ylims[0])*(ht-36)
    add('<figure tabindex="0" aria-label="'+html.escape('、'.join(labels))+'"><figcaption><span>'+unit+'</span>'+''.join(f'<b style="color:{col}">━ {l}</b>' for col,l in zip(colors,labels))+'</figcaption>')
    add(f'<svg role="img" viewBox="0 0 730 {ht}">')
    for v in ylims:
        add(f'<path d="M52 {y(v)}H702" stroke="#d5e2e4"/><text x="43" y="{y(v)+4}" text-anchor="end">{v:g}</text>')
    for v in xticks:
        add(f'<text x="{x(v)}" y="{ht-4}" text-anchor="middle">{v:g}</text>')
    add(f'<text x="720" y="{ht-4}">s</text>')
    if mark:
        p,lab=mark
        add(f'<path stroke="#917552" stroke-dasharray="4,3" d="M{x(p)} 12V{ht-22}"/><text x="{x(p)+6}" y="10">{lab}</text>')
    for j,c in enumerate(colors[:len(labels)]):
        pts=' '.join(f'{x(a[0]):.2f},{y(a[j+1]):.2f}' for a in line_data if np.isfinite(a[j+1]))
        add(f'<polyline fill="none" stroke="{c}" stroke-width="1.8" stroke-linejoin="round" points="{pts}"/>')
    add(f'<path class="cursor" stroke="#203b50" stroke-dasharray="3,2" d="M0 11V{ht-22}"/></svg><output></output>')
    data=dict(labels=labels,lo=lo,hi=hi,data=np.round(line_data,5).tolist())
    add('<script type="application/json">'+json.dumps(data,ensure_ascii=False,allow_nan=False)+'</script></figure>')
add('''<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>EP71 全速真机复盘｜WBC-QP 与方案五</title>
<style>
*{box-sizing:border-box}body{margin:0 auto;color:#183447;background:#eaf0f1;font:15px/1.55 "Noto Sans CJK SC","Microsoft Yahei",sans-serif;font-variant-numeric:tabular-nums}section{margin:20px auto;max-width:960px;background:white;padding:32px 5% 36px;scroll-margin-top:51px}header,nav,figcaption,.cards{display:flex;align-items:center;justify-content:space-between;gap:12px}header{border-bottom:2px solid #125368;letter-spacing:.08em;font-size:.86em;color:#126780;padding-bottom:8px;font-weight:600}nav{position:sticky;top:0;z-index:3;background:#153747;color:white;font-size:14px;padding:10px 16px;justify-content:center;flex-wrap:wrap}nav a{color:white;text-decoration:none}nav a:hover{text-decoration:underline}h1,h2{line-height:1.34;color:#0d364b}h1{font-size:1.83em;margin:.62em 0 .32em}h2{font-size:1.17em;margin:.9em 0 .28em}p{margin:.36em 0}.lead{font-size:1.06em}.cards{margin:1em 0;gap:6px}.cards div{border-top:2px solid #288499;padding:.35em .7em;background:#edf6f6;flex:1;white-space:nowrap}.cards b{font-size:1.55em;display:block}.tbl{overflow-x:auto;margin:.45em 0}table{border-collapse:collapse;width:100%;font-size:.95em;white-space:nowrap}th,td{border-bottom:1px solid #d9e3e5;padding:.34em .55em;text-align:right}th{background:#e8f1f3}td:first-child,th:first-child{text-align:left}figure{position:relative;outline-color:#116f88;margin:.6em 0 .35em}figcaption{justify-content:flex-end;font-size:.91em;gap:1.15em;flex-wrap:wrap}figcaption span{margin-right:auto;color:#536874}svg{display:block;width:100%;cursor:crosshair;overflow:visible}svg text{fill:#48616e;font-size:11.5px}.note{background:#fff4e9;border-left:3px solid #cd632e;padding:.58em .8em;margin:.72em 0}.small{margin:.58em 0 .24em;font-size:.87em;color:#506874;line-height:1.56}output{display:none;color:white;background:#113c4eee;border-radius:3px;position:absolute;top:30px;padding:6px 10px;font-size:12px;pointer-events:none;white-space:pre}.cursor{display:none}a{color:#146e86}code{font-size:.95em}b{font-weight:650}
@media(max-width:710px){body{font-size:14px}nav{font-size:12px;gap:9px}section{margin:10px 0;padding:18px 12px}h1{font-size:1.55em}.cards{flex-wrap:wrap}.cards div{flex-basis:46%}figcaption{font-size:.81em;gap:.4em}header{font-size:.75em}svg text{font-size:16px}}
@page{size:A4;margin:12mm 14mm} @media print{*{print-color-adjust:exact;-webkit-print-color-adjust:exact}body{background:white;font-size:10.95pt;line-height:1.53}section{margin:0;padding:0;max-width:none;break-after:page}section:last-of-type{break-after:auto}nav,output,.cursor,.web{display:none!important}.tbl{overflow:visible}header{font-size:9pt}h1{font-size:18pt}h2{margin-top:.8em}th,td{padding:.28em .48em}figure{margin:.45em auto}a{text-decoration:none;color:inherit}svg{width:100%}}
</style><nav><a href="#p1">真机结果</a><a href="#p2">同目标求解</a><a href="#p3">旧版实测</a><a href="#p4">误差与滞后</a><a href="#p5">时序与建议</a></nav>''')
page(1,'真机结果','WBC 跑完了全程，右手在快速移动时落后','本次 1 倍速运行到达末目标并完成收尾。两层 QP 均未失败，自碰撞保护未触发停车，也没有放宽加速度约束。<b>退出码 2 表示实时性未达标。</b>')
add('<div class="cards"><div>正式播放<b>11.769 s</b></div><div>平均发布频率<b>199.26 Hz</b></div><div>最长发布间隔<b>14.01 ms</b></div><div>漏拍计数<b>2</b></div></div>')
h('01　真机与原始录制在同一时刻相差多少')
line(obs['time_s'],[('左手',obs['raw_fb_L_mm']),('右手',obs['raw_fb_R_mm'])],[0,40,80,120,160],[0,2,4,6,8,10,12],'反馈与原始录制的位置差 · mm',(6.727,'右手峰值 153.8 mm'),171)
small('图中横轴从正式动作首拍开始。按首次看到的不同反馈时间戳统计，去重后共 1,168 个样本。<span class="web">网页中可移动指针或使用左右键查看数值。</span>')
h('02　看清参考轨迹、算法目标与反馈之间的差距')
table(['比较对象 · 左 / 右','位置均值 mm','位置 P95 mm','位置最大 mm','姿态最大 °'],
      [(name,both(w[key]['mm']['mean'],d),both(w[key]['mm']['p95'],d),both(w[key]['mm']['max'],d),both(w[key]['deg']['max'],d))
       for key,name,d in [('filter_cmd','指令正解 vs 滤后目标',4),('filter_fb','反馈 vs 滤后目标',1),('cmd_fb','反馈 vs 已发指令',1),('raw_fb','反馈 vs 原始录制',1)]])
small('前两行按控制循环的 2,346 拍统计，目标为同拍滤后值。后两行用去重反馈，分别按发送时刻和录制时间插值。位置取三维欧氏距，姿态取相对旋转角。四行不能相加。')
note('<b>为什么这次能跑完？</b> 当前版按上一拍指令检查关节跟踪。升降最大差 4.78 mm，旋转关节最大差 6.75°（右臂 J2），都在运行阈值 20 mm / 10° 内。回算旧 TCP 条件，约 1.04 s 就会首次越界。换了判断标准，动态偏差仍然存在。')
h('03　收尾达标与沿途精度是两个问题')
text('发出末目标后又记录约 1.00 s。最后一拍左右手相对录制末姿的偏差为 <b>5.64 / 3.73 mm、0.79 / 0.62°</b>。两手相对起点最大位移约 40.8 / 57.6 cm。正式段两手间距相对原始录制的偏差 P95 为 41.8 mm，最大 55.1 mm，双手配合时要单列这个指标。')
small('Orin · trial._q14jw69 · MoveParcelNew_20261027_2100 / 000071 · 从 states 索引 497 取 1,167 帧，录制时长 11.7548 s。10 Hz 滤波、自碰撞开启，夹爪无指令。TCP 由关节反馈正解，未用外部测量，无法评价抓取成功率。')
page(2,'同一轨迹 · 运动学对照','两套算法都跟得上，WBC 的手臂转得更少','把本次已滤波的双手目标逐拍交给方案五，保留这次 WBC 发布指令。两边用同一个模型复算，<b>共 2,346 个目标，两边都符合 1 mm 和 0.5° 的误差要求。</b>')
h('01　同目标、同一初始种子、同一标称 5 ms 步长')
table(['指标','WBC 发布指令','方案五离线解','读法'],[
('双手较大位置误差峰值','0.00333 mm','0.00682 mm','同目标均足够小'),
('双手较大姿态误差峰值','0.00774°','0.00167°','方案五更小'),
('14 轴累计绝对转角','1,301.65°','1,480.73°','WBC 少 12.1%'),
('手臂最大单步','0.341°','0.428°','WBC 小 20.4%'),
('手臂加速度 P99','675 °/s²','1,071 °/s²','WBC 低 37.0%'),
('超过模型手臂加速度的拍','0 / 2,344','94 / 2,344','右臂涉及 90 拍'),
('升降总行程','196.4 mm','189.9 mm','WBC 多 6.5 mm'),
('腰俯仰 / 偏航总行程','72.3° / 53.8°','89.3° / 51.0°','俯仰减少，偏航增加')])
small('关节加速度按标称 5 ms 二阶差分，每拍取手臂 14 轴最大绝对值。J1、J2 上限 450°/s²，其余为 900°/s²。这里衡量指令平滑度，未实测机械加速度。累计转角不能直接换算为能耗。')
h('02　手在同一个位置，肘部和腰部可以完全不同')
line(cmd['elapsed_s'],[('WBC',np.degrees(cmd['wbc_cmd_q12'])),('方案五',np.degrees(cmd['scheme5_q12']))],[20,50,80,110],[0,2,4,6,8,10,12],'右臂第 3 关节 · °',(7.211,'相差 49.31°'),136)
text('7.21 s 时，右臂 J3 分别约 59.08° 和 108.39°。WBC 最深俯仰约 −31.01°，方案五约 −41.95°。WBC 升降加速度 P99 为 513 mm/s²，方案五为 318 mm/s²。腰俯仰与偏航加速度 P99 分别为 232 / 180、118 / 82 °/s²。手臂更平滑，躯干有些动作更急。')
h('03　差异来自约束放在哪里')
text('<b>方案五</b> 先用 SDK 求躯干，平滑并限制躯干步幅后，再跟踪肘平面解双臂。<b>WBC</b> 联合求解升降、腰和双臂的 17 维速度，先满足双手任务和运动约束，再在不改变首层任务速度的方向上调姿、抑制关节速度变化。')
small('方案五使用 22701ff 的 Scheme5(reach=None)，无 570 mm 扩展，保留 602.2 mm 可达预检和 200 ms SDK 超时，未加 WBC 碰撞约束。以首拍指令作种子，重选肘平面后最大初值差 0.012°。旧实机使用关键帧求解和 15 ms SDK 超时。')
page(3,'真机历史 · 两次旧记录','同叫 EP71，实际是两条不同的动作','WBC 使用 <b>MoveParcelNew</b>，旧方案五使用 <b>MoveFlipOneNewHome</b>。旧 ROS bag 内有两遍 1 倍速完整动作。统一模型和误差算法后，仍应分别评价各自的执行情况。')
h('01　同一统计口径下的真机反馈')
runs=[w,a,b]
table(['指标 · 左 / 右','WBC 本次','方案五第一遍','方案五第二遍'],[
    ['正式段时长 s',*[f"{v['cmd']['dur']:.3f}" for v in runs]],
    ['去重反馈数',*[f"{v['obs']['n']:,}" for v in runs]],
    ['指令速度 P95 mm/s',*[both(v['speed']['p95'],0) for v in runs]],
    ['反馈 vs 原录制均值 mm',*[both(v['raw_fb']['mm']['mean']) for v in runs]],
    ['反馈 vs 原录制峰值 mm',*[both(v['raw_fb']['mm']['max']) for v in runs]],
    ['反馈 vs 指令均值 mm',*[both(v['cmd_fb']['mm']['mean']) for v in runs]],
    ['反馈 vs 指令姿态均值 °',*[both(v['cmd_fb']['deg']['mean'],2) for v in runs]],
    ['拟合指令至反馈时移 ms',*[both(v['cmd_fit']['ms'],0) for v in runs]]])
small('速度取手部指令位置 50 ms 中心差分，边界缩窗。WBC 右手速度 P95 更高，不能按不同任务的均值或峰值给算法排精度名次。方案五依首个正式命令对齐源时间，故与旧报告的起点选取和统计值略有差异。')
h('02　方案五求解成功，为什么腕部姿态还会偏？')
s=(clip['ref_s']>=4.5)&(clip['ref_s']<=8.5)
line(clip['ref_s'][s],[('逆解关键帧',clip['ik_J5L_deg'][s]),('实际下发',clip['published_J5L_deg'][s])],[-80,-40,0,40,80],[4.5,5,5.5,6,6.5,7,7.5,8,8.5],'旧方案五第二遍 · 左臂 J5 / °',(6.7,'帧 201'),137)
text('保存的 469 帧逆解均成功，但左臂单帧最大变化 7.60°，发布层每帧最多走 0.05 rad（约 2.86°）。第 201 帧（从 0 计）左臂 J5 的解为 −55.46°，下发为 −26.11°，相差 <b>29.35°</b>。同关键帧左手指令与解相差 15.94 mm、28.85°。')
text('逐轴重建 7 步插值与限步后，第二遍全部 3,277 条双臂指令与 bag 一致到浮点精度，第一遍最大差 0.00123°。两遍各有 451 个间隔至少一轴达到限步值。旧版的问题能在发给伺服前出现。')
note('<b>换成本次轨迹做离线核对。</b> 将同一批滤后目标重采样为 354 个 30 Hz 关键帧，用方案五求解并按旧方法插值。最大臂步 2.74°，此次没有限步。重采样回原 2,346 拍后，位置误差 P95 为 0.268 mm，峰值 2.016 mm，右手 6 拍超过 1 mm。该结果只包含采样、求解和插值。')
small('旧试验来源为 bag_wbrt_sdk_1_0.db3、episode_MoveFlipOneNewHome_ep71_recorded.hdf5 和 wbrt_sdk_live.npz。取每遍最后 3,277 个同步指令，剔除起始保持。用唯一的 NPZ 重建两遍，第二遍匹配最佳。')
page(4,'误差归因 · 时间与姿态','最大偏差在快速横移段，腰和手臂都在滞后','正式动作约 6.73 s，右手与同拍滤后目标相差 <b>122.03 mm</b>。附近指令速度最高约 748 mm/s。这个峰值发生时，求解器能精确跟住滤后目标。')
line(right['time_s'],[('原录制',right['ref_y_mm']),('已发指令',right['cmd_y_mm']),('真机反馈',right['observed_y_mm']),('指令后移 154 ms',right['delayed_cmd_y_mm'])],[-600,-400,-200,0,200],[5.8,6.2,6.6,7,7.4,7.8],'右手世界系 Y · mm',(6.732,'6.732 s'),165)
text('该拍右手指令与反馈的 XYZ 差约为 −29、−118、+12 mm。只把躯干换成反馈关节，右手偏 46.1 mm。只换手臂则偏 82.5 mm。两部分沿 Y 同向叠加，三维距离不能按标量相加。')
h('01　将时间偏差拆成两段')
table(['位置曲线拟合 · 左 / 右','等效时移 ms','原始 RMS mm','移位后 RMS mm'],
      [[title,both(w[key]['ms'],0),both(w[key]['unaligned'],2),both(w[key]['shifted'],2)]
       for key,title in [('filter_fit','原录制 → 滤后目标'),('raw_cmd_fit','原录制 → 已发指令'),('cmd_fit','已发指令 → 反馈'),('raw_fit','原录制 → 反馈')]])
text('30 Hz 更新时，新目标由当前插值状态逐步过渡，再经 10 Hz 低通。前两行包含采样和插值，第二行还含等待发布。完整链条约落后 0.20 / 0.21 s，不能把全部时间归给滤波或网络。')
note('<b>留出后半段检验。</b> 仅在前半段拟合指令到反馈的时移（153 / 166 ms），用于后半段，左右手 RMS 从 24.02 / 45.69 mm 降至 11.26 / 11.54 mm。说明时移能解释相当一部分偏差，事后对齐不会改善现场的同步精度。')
h('02　分关节组看，腰部滞后最明显')
table(['关节曲线等效时移 ms','升降','腰部','左臂','右臂'],[[title,*[x['ms'] for x in v['group_fit'].values()]] for title,v in zip(['WBC 本次','方案五第一遍','方案五第二遍'],runs)])
text('本次指令速度低于 50 mm/s 时，双手合并的反馈对指令平均位置差为 6.5 mm（508 个手部样本）。速度达到 400 mm/s 以上时增至 90.1 mm（97 个手部样本）。不同动作阶段的腰臂配合也会影响结果。')
small('在 0–350 ms 范围逐毫秒平移位置曲线，固定重叠样本，使各手三维均方误差最小。关节组按该组各轴的平方和拟合。WBC 以首次看到新反馈的循环时间对齐，旧 bag 使用 ROS 时间戳。结果涵盖伺服响应、采样与通信，几毫秒的差异没有足够证据归因。')
page(5,'实时性 · 后续验证','发布节拍更均匀，实时性仍未达标','WBC 正式段平均发布 199.26 Hz。全程有两拍在进入等待前已经迟到超过 5 ms，求解耗时也有两拍达到 5 ms 以上，两组重合一拍，涉及 3 个不同的控制周期。等待结束时迟到至少 5 ms 的记录全程 10 次，正式段 7 次，不能直接与漏拍数相加。')
h('01　正式段的发送间隔')
line(log['time_s'][1:],[('相邻发送间隔',log['send_gap_ms'][1:]),('求解墙钟时间',log['step_ms'][1:])],[0,5,10,15],[0,2,4,6,8,10,12],'时间 · ms',(5.538,'最慢一步 7.72 ms'),136)
table(['正式段','平均频率','间隔 P99','最大间隔','间隔 ≥10 ms'],
      [[name,f"{v['cmd']['hz']:.2f} Hz",f"{v['cmd']['gap']['p99']:.2f} ms",f"{v['cmd']['gap']['max']:.2f} ms",f"{v['cmd']['ge10']} 次 · {v['cmd']['pct10']:.2f}%"] for name,v in zip(['WBC 本次','方案五第一遍','方案五第二遍'],runs)])
small('图按每拍取反馈后、计算前的 time_s 定位。间隔统计使用 sent_s，表示四路 ROS 发布调用已返回。方案五使用命令消息头时间，30 Hz × 7 子步约为 210 Hz。计时位置不同，两者均不等于伺服收包时间。')
h('02　最长间隔、最慢求解和最大手部偏差在不同时间')
text('<b>0.220 s</b> 这一拍求解只占 0.486 ms，等待前未迟到，等待结束时已迟 9.11 ms，发布间隔达到 14.01 ms（0.2198–0.2338 s）。<b>5.538 s</b> 一步墙钟耗时 7.718 ms，线程 CPU 仅 0.528 ms。另一次等待前超时在 <b>11.612 s</b>，跟在一次 12.49 ms 的发布间隔后面。')
text('<b>6.732 s</b> 右手误差峰值前后各 0.2 s 内，最长发送间隔 8.29 ms，最慢求解 2.55 ms。单次长间隔无法解释此处的持续偏差。全程扣除启动保持的求解耗时均值 / P99 / 最大值为 0.632 / 2.071 / 7.718 ms（按 C++ 排序取值）。')
h('03　下一轮优先验证什么')
text('<b>第一，保留 WBC 的关节约束。</b> 用同一份 MoveParcelNew 71、相同起点、相同滤波目标和一致的记录时钟做配对实验。分别列出指令跟踪、实际反馈和右手高速段，保留中断记录。')
text('<b>第二，拆开记录等待、发布、接收与执行。</b> 建议记录指令序号、各路发布时间、控制器接收时间及反馈采集时间。先核实腰与双臂的时差，再评估对齐方式。仅调 QP 权重不足以验证这些假设。')
text('<b>第三，分开评价抓取和路径。</b> 观察 6.5–6.9 s 双手间距、姿态与到位时间。此次无夹爪控制，也没有测负载或外物接触，结果不能证明抓取成功或具备连续运行条件。')
text('<b>判读顺序</b>　先看是否抵达末目标，再看发布是否按时，最后看各阶段反馈。求解成功、发送及时、末端同步和任务完成应分别记录。')
small('数据与实现　alg-wbc 22701ff 加本地 C++ · loop.cpp、controller.cpp、main.cpp、solver.cpp。方案五 ik-test b71bf4c · replay_wholebody_ik_realtime.py、replay_interp_200hz.py。复核材料见 work/orin_wbc/ep71_1x_comparison/。')
add(r'''</section><script>
for (let f of document.querySelectorAll('figure')) {
 const {labels,data,lo,hi}=JSON.parse(f.querySelector('script').textContent);
 const s=f.querySelector('svg'),o=f.querySelector('output'),c=f.querySelector('.cursor');
 let i=0;
 function show(j){
   i=Math.max(0,Math.min(j,data.length-1));
   const r=data[i],x=52+650*(r[0]-lo)/(hi-lo);
   c.setAttribute('transform','translate('+x+',0)'); c.style.display='block';
   o.textContent=r[0].toFixed(3)+' s\n'+labels.map((a,k)=>a+'   '+r[k+1].toFixed(2)).join('\n');
   o.style.left=x<375?'auto':'6%';o.style.right=x<375?'4%':'auto';o.style.display='block';
 }
 s.addEventListener('pointermove',e=>{
   let rect=s.getBoundingClientRect(),q=lo+((e.clientX-rect.left)*730/rect.width-52)/650*(hi-lo);
   let l=0,h=data.length-1;
   while(l<h){let m=(l+h)>>1;if(data[m][0]<q)l=m+1;else h=m}
   show(l>0&&q-data[l-1][0]<data[l][0]-q?l-1:l);
 });
 function hide(){o.style.display=c.style.display='none'}
 s.addEventListener('pointerleave',hide);f.addEventListener('blur',hide);
 f.addEventListener('keydown',e=>{if(e.key==='ArrowRight'||e.key==='ArrowLeft'){e.preventDefault();show(i+(e.key==='ArrowRight'?1:-1))}if(e.key==='Escape')hide()})
}
</script></html>''')
Path("report.html").write_text(''.join(htmls),encoding="utf-8")
