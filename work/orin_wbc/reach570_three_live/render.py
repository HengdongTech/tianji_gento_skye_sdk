"""Generate the printable four-page summary and charts from audited log metrics."""
from pathlib import Path
import csv, json, itertools
from reportlab.pdfgen import canvas
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.pdfbase import pdfmetrics
from reportlab.lib.colors import HexColor

here=Path(__file__).resolve().parent
out=here.parents[2]/'docs'/'Reach570_Three_Live.pdf'
data=json.loads((here/'metrics.json').read_text())
gap=json.loads((here/'clearance-orin.json').read_text())
pr=json.loads((here/'projection.json').read_text())
assert pr['000049']['off']['failure']['index']==893 and gap['version']=='3.17.0'
keys=['flip71','000049','000001']
ids=['000071','000049','000001']
s=[data[k] for k in keys]
tim=[m['timing'] for m in s]
gu=[m['guard'] for m in s]
assert sum(m['n_ik'] for m in tim)==2984
assert sum(m['ticks'] for m in tim)==12390
assert sum(m['scores']['raw']['over'] for m in s)==0
assert all(gap[k][side][group]['under']==0 for k in keys for side in ['sent','feedback'] for group in ['body','hand'])
W,H=595,842
for face,path in [('CN','droid/DroidSansFallbackFull.ttf'),('R','dejavu/DejaVuSans.ttf'),('B','dejavu/DejaVuSans-Bold.ttf')]:
    pdfmetrics.registerFont(TTFont(face,'/usr/share/fonts/truetype/'+path))
doc=canvas.Canvas(str(out),pagesize=(W,H),pageCompression=1,invariant=1)
doc.setTitle('方案五 + 570 mm | 三条一倍速真机轨迹复盘')
doc.setAuthor('Gento Skye | Reach570')
navy='#112B43'; dim='#486175'; teal='#007567'; amber='#AD4714'; light='#EDF4F6'
linecolor='#CBDBE1'; blue='#21569B'; white='#FFFFFF'
def face(ch):
    return 'R' if ord(ch)<0x2e80 else 'CN'
def layout(text,size,bold):
    spans=[]
    for f,group in itertools.groupby(text,key=face):
        if f=='R' and bold: f='B'
        st=''.join(group)
        assert all(ord(c) in pdfmetrics.getFont(f).face.charWidths for c in st),st
        spans.append((st,f,pdfmetrics.stringWidth(st,f,size)))
    return spans
def txt(x,y,text,size=10,color=navy,bold=False,align='left',limit=None):
    spans=layout(str(text),size,bold)
    width=sum(a[2] for a in spans)
    if limit and width>limit: print('wide',int(width),limit,text)
    if align=='center': x-=width/2
    if align=='right': x-=width
    assert x>=5 and x+width<=W-4,(text,x,width)
    doc.setFillColor(HexColor(color))
    for st,f,w in spans:
        doc.setFont(f,size)
        if f=='CN' and bold:
            doc.setStrokeColor(HexColor(color));doc.setLineWidth(size*.022)
            obj=doc.beginText(x,H-y);obj.setFont(f,size);obj.setTextRenderMode(2);obj.textOut(st);obj.setTextRenderMode(0);doc.drawText(obj)
        else: doc.drawString(x,H-y,st)
        x+=w
def line(x,y,a,b,col=linecolor,lw=.55):
    doc.setStrokeColor(HexColor(col));doc.setLineWidth(lw);doc.line(x,H-y,a,H-b)
def rect(x,y,w,h,c):
    doc.setFillColor(HexColor(c));doc.rect(x,H-y-h,w,h,stroke=0,fill=1)
def start(n,section,title):
    rect(0,0,W,5,teal)
    txt(38,34,'GENTO SKYE     /     REACH 570',9,teal,True)
    txt(557,34,('Orin   /   1x   /   ' if n<4 else 'MuJoCo   /   2,454   /   ')+section,9,dim,False,'right')
    line(38,46,557,46)
    txt(38,86,title,23,navy,True)
    line(38,798,557,798)
    txt(38,818,'方案五 + 570 mm    /    50 Hz 在线逆解    /    200 Hz 目标下发    /    夹爪 I/O 关闭' if n<4 else '来源    /    docs/MuJoCo2454/home_points.csv    /    mujoco2454_failures/by_home',8.5,dim)
    txt(557,818,f'{n:02d}   /   04',9,navy,True,'right')
def body(top,lines,sz=10.3,leading=17):
    for i,row in enumerate(lines):txt(38,top+i*leading,row,sz,dim,limit=518)
def sub(y,title):txt(38,y,title,13,navy,True)
def table(y,rows,h=23,heads=None):
    xs=[46,315,431,548]
    if not heads: heads=['指标']+ids
    for i,row in enumerate([heads]+rows):
        yy=y+i*h
        if i==0 or i%2==0:rect(38,yy,519,h,navy if i==0 else light)
        for j,val in enumerate(row):
            txt(xs[j],yy+h*.68,str(val),9.5,white if i==0 else navy,i==0,'right' if j else 'left',110 if j else 171)
    line(38,y+(len(rows)+1)*h,557,y+(len(rows)+1)*h)
def row(title,arr,fn):return [title]+[fn(v) for v in arr]
def pair(a,n=2):return f'{a[0]:.{n}f} / {a[1]:.{n}f}'
start(1,'真机结果','三条一倍速轨迹均完成，快速段仍有滞后')
body(114,['三条真机录制均从新 Home 姿态出发，完成在线逆解和终点收敛。两类 Home 的对照见第 4 页。','按录制时间推进输入，正式段共用时 63.04 秒，较原数据多 3.41 秒。每条各测一次。'])
for x,val,label in [(38,'3 / 3','完整回放'),(205,'2,984','在线逆解成功次数'),(381,'12,390','正式段下发拍数')]:
    txt(x,181,val,24,teal,True);txt(x,201,label,10,dim)
sub(236,'真机执行结果')
table(250,[
row('录制 / 正式段 (s)',tim,lambda t:pair([t['recorded'],t['seconds']],3)),
row('在线逆解成功 / 请求',tim,lambda t:f"{t['n_ik']} / {t['n_ik']}"),
row('平均下发频率 (Hz)',tim,lambda t:f"{t['hz']:.2f}"),
row('下发间隔 P99 / 最大 (ms)',tim,lambda t:pair(t['gap_ms'][1:])),
row('下发间隔 ≥ 10 ms (拍)',tim,lambda t:str(t['gap10'])),
row('最大进度差 (ms)',tim,lambda t:f"{t['progress_ms'][2]:.1f}"),
row('终点左 / 右手位置差 (mm)',s,lambda m:pair([a[0] for a in m['final']])),
row('终点左 / 右手角度差 (°)',s,lambda m:pair([a[1] for a in m['final']]))],h=22)
body(468,['正式段含平滑收尾，不含接近与停稳。终点取最后一条关节反馈经正运动学计算的 TCP，与原录制末帧对比。'],8.9)
sub(505,'三条轨迹分别验证了什么')
def item(y,key,heading,rows,color=teal):
    txt(38,y,key,11,color,True);txt(109,y,heading,11,navy,True)
    for i,r in enumerate(rows):txt(109,y+18+i*16,r,9.9,dim,limit=447)
item(535,'000071','原方案五的对照轨迹',['不同记录口径下，原版最长间隔 34.70 / 47.26 ms，本次 16.08 ms。原录制到反馈的','最佳固定时移由约 150 ms 增至 580 ms。开关 570 mm 投影的离线解一致。'])
item(603,'000049','570 mm 投影帮助右臂通过伸展段',['关闭投影的同目标复算在录制第 17.86 秒找不到合法逆解。开启后真机跑完。','正式段第 25.02 秒，右 J7 跟踪差达 9.806°，距离程序的 10° 限值仅 0.194°。'],amber)
item(671,'000001','左臂与躯干的间距最值得关注',['正式段第 18.34 秒，按反馈复算的身体模型间距为 20.577 mm，余量 0.577 mm。','此条还出现了最长下发间隔 18.69 ms。没有证据表明两个现象有因果关系。'])
rect(38,734,519,44,light)
txt(48,751,'结论范围',9.4,teal,True)
txt(112,751,'完成回放说明控制循环走完并通过终点收敛检查。夹爪未参与，未验证抓取效果。',9.3)
txt(112,767,'三次测试不能证明长期稳定保持 200 Hz，也不能代表其他录制或负载条件。',9.3)
doc.showPage()
start(2,'轨迹与时序','分开看逆解精度、指令进度和真机反馈')
body(114,['三条原始逆解均满足 1 mm / 0.5° 的目标误差线。形成下发指令时，间距修正、平滑与局部限速', '会改变路径和时间。按相同进度比较后仍有误差，说明单靠移动时间轴无法恢复原始动作。'])
sub(165,'输入领先下发的时间')
txt(557,165,'纵轴为 ms，横轴为正式段秒数',9,dim,False,'right')
def progress_chart(top,k,label,col):
    with (here/f'{k}.csv').open() as handle: samples=list(csv.DictReader(handle))
    x0=106;w=446;h=50
    tt=[float(r['t_s']) for r in samples]; yy=[float(r['progress_gap_ms']) for r in samples]
    xy=lambda t,z:(x0+w*t/28,top+h-h*z/1000)
    for z in [0,500,1000]:
        x,y=xy(0,z);line(x,y,x+w,y);txt(x-5,y+2,str(z),7,dim,False,'right')
    txt(38,top+28,label,9.2,col,True)
    for t in range(0,29,4):
        x,y=xy(t,0);line(x,y,x,y-h,'#DCE7EA',.4)
        if k==keys[-1]:txt(x,y+13,str(t),8,dim,False,'center')
    ix=yy.index(max(yy));peak_x,peak_y=xy(tt[ix],yy[ix])
    doc.setLineWidth(1.6);doc.setStrokeColor(HexColor(col));doc.setFillColor(HexColor(col))
    q=doc.beginPath()
    for i,(t,z) in enumerate(zip(tt,yy)):
        x,y=xy(t,z)
        if not i:q.moveTo(x,H-y)
        else:q.lineTo(x,H-y)
    doc.drawPath(q);doc.circle(peak_x,H-peak_y,2.45,fill=1,stroke=0)
    txt(peak_x+(6 if ix<len(yy)*.8 else -6),peak_y-4,f'{max(yy):.1f}',8.6,col,True,'left' if ix<len(yy)*.8 else 'right')
for i,(k,l,col) in enumerate(zip(keys,ids,[blue,amber,teal])):progress_chart(191+i*72,k,l,col)
body(415,['进度差按输入与下发路径索引相减后换算。两级平滑的基础延迟约 215 ms。000049 的峰值发生在', '25.92 秒，限速器内部最大积压 731 ms。进度差不包括实体跟踪延迟。'],9.7,15)
sub(464,'求解耗时与末端轨迹误差')
table(477,[
row('求解均值 / P99 (ms)',tim,lambda t:pair(t['solve_ms'][:2])),
row('求解 > 20 ms / 等待拍数',tim,lambda t:f"{t['solve20']} / {t['waits']}"),
row('原解峰值 (mm / °)',s,lambda m:pair(m['scores']['raw']['max'],4)),
row('进度对齐后指令峰值 (mm / °)',s,lambda m:pair(m['scores']['path']['max'])),
row('原录制到反馈 RMS (mm)',s,lambda m:f"{m['compare']['ref_fb']['rms'][0]:.2f}"),
row('指令到反馈 RMS (mm)',s,lambda m:f"{m['compare']['cmd_fb']['rms'][0]:.2f}"),
row('原录制到反馈拟合时移 (ms)',s,lambda m:str(m['compare']['ref_fb']['fit']['ms'])),
row('指令到反馈拟合时移 (ms)',s,lambda m:str(m['compare']['cmd_fb']['fit']['ms']))],h=22)
body(699,['原解和进度对齐后的指令都对比 10 Hz 滤波目标。位置 RMS 对同一时刻左右手的空间误差求均方根。', '固定时移由双手位置拟合，包含采样和运动响应等影响，不能直接解释成通信耗时。'],9.3,16)
body(747,['三条的指令到反馈拟合时移集中在 140 至 150 ms。原录制到指令的时移则为 430、780、670 ms。', '若要更贴近原动作节拍，优先复核快速段限速和平滑对路径进度的影响。'],9.9,16)
doc.showPage()
start(3,'保护余量','000049 接近角差限值，000001 接近间距下限')
body(114,['逐拍检查与只统计新反馈的结果不同。程序每次发送前都比较当前反馈和上一条指令，即使读到的', '反馈时间戳没有变化。下表同时列出两种口径，并保留每条最接近保护线的关节和时刻。'])
sub(165,'逐拍跟踪差与模型最小间距')
table(178,[
row('仅新反馈的最大角差 (°)',gu,lambda m:f"{m['fresh_deg']:.3f}"),
row('逐拍最大角差 (°)',gu,lambda m:f"{m['peak']:.3f}"),
row('关节 / 正式段时刻 (s)',gu,lambda m:('左' if m['axis'][0]=='L' else '右')+m['axis'][1:]+f" / {m['t']:.3f}"),
row('角差 ≥ 9° (拍)',gu,lambda m:str(m['ge9'])),
row('身体指令 / 反馈 (mm)',keys,lambda k:pair([gap[k][a]['body']['mm'] for a in ['sent','feedback']],3)),
row('手部指令 / 反馈 (mm)',keys,lambda k:pair([gap[k][a]['hand']['mm'] for a in ['sent','feedback']],3))],h=22)
sub(365,'000049 右 J7 在相同反馈时间戳下连续推进 6 拍')
v=gu[1]['same_stamp_deg']
assert len(v)==7
def Y(z):return 500-(z-7.5)*42
for yy in [8,9,10]:
    line(69,Y(yy),546,Y(yy),amber if yy==10 else '#E6EDF1',.65)
    txt(60,Y(yy)+3,f'{yy}°',8,dim,False,'right')
xx=[92+71*i for i in range(7)]
for i,(x,val) in enumerate(zip(xx,v)):
    color=amber if i<6 else teal
    if i:line(xx[i-1],Y(v[i-1]),x,Y(val),color,1.7)
    doc.setFillColor(HexColor(color));doc.circle(x,H-Y(val),3,fill=1,stroke=0)
    txt(x-(23 if i==5 else 0),Y(val)+(23 if i==5 else 17 if i==6 else -12),f'{val:.3f}',9.2,color,True,'center')
    txt(x,516,['首次读取','复用 1','复用 2','复用 3','复用 4','复用 5','新反馈'][i],8.7,dim,False,'center')
txt(546,388,'程序保护线 10°',8.5,amber,False,'right')
body(544,['同一时间戳从首次读到最后一次复用跨 24.91 ms，下一条反馈时间戳推进了 31.99 ms。峰值前后', '各 50 ms 内最长下发间隔为 5.98 ms。从记录可确认反馈没有及时更新，无法据此定位网络或硬件故障。'],9.6,16)
sub(595,'如何解释两条关键记录')
body(619,['000049 在录制 17.30 至 19.06 秒的 89 个关键帧使用了投影修正。以日志目标离线复算，关闭投影后，', '录制第 17.86 秒两轮右臂候选的 J2 均低于 -96.5° 软件下限。开启投影的真机原解同帧为 -95.606°。', '000001 在正式段第 18.34 秒，反馈模型中左臂 L5 与 torso2 的间距为 20.577 mm。身体和手部', '程序检查线分别为 20 mm 和 5 mm。建议先查快速段反馈更新与关节跟踪，再评估时间补偿。'],9.6,16)
rect(38,700,519,77,light)
txt(49,720,'数据与边界',9.5,teal,True)
for i,st in enumerate(['000071 为 MoveFlipOneNewHome 的 action，另两条为 MoveFlipParcelHandToHand 1045 批的 states。',
                      '真机日志后缀依次为 ezENY2XX、8OLLJbpu、gCZb7Itv。间距由 Orin 部署的 MuJoCo 3.17.0 模型复算。',
                      '模型间距不能替代实物测距或外部障碍检测。关闭投影的结果来自离线对照。本报告未新增真机动作。']):
    txt(49,737+14*i,st,8.6,dim,limit=497)
doc.showPage()
start(4,'起点分组','新、旧 Home 的动作起点和失败分布')
body(114,['按首条动作对应的实测关节分组。新 Home 的升降高约 120 mm，左右臂 J1、J3 方向也发生变化。', '表中关节角为组内中位数，描述录制起点。现场复位以实际设备配置为准。'],10,16)
for x,group,height,arms,bend,count,col in [
        (38,'旧 Home','540 mm','-66.42°  /  +66.39°','+64.92°  /  -64.84°','31 个数据集  ·  1,746 条',blue),
        (306,'新 Home','660 mm','+89.83°  /  -89.87°','-67.49°  /  +67.69°','9 个数据集  ·  708 条',teal)]:
    rect(x,151,251,113,light)
    rect(x,151,251,3,col)
    txt(x+12,177,group,12,col,True)
    txt(x+238,177,height,15,col,True,'right')
    txt(x+12,198,count,9.6,dim)
    for y,title,value in [(221,'左 / 右 J1',arms),(245,'左 / 右 J3',bend)]:
        txt(x+12,y,title,9.4,dim)
        txt(x+238,y,value,10,navy,True,'right')
sub(292,'离线回归失败条数')
with (here.parent/'mujoco2454_failures/by_home/summary.csv').open(encoding='utf-8-sig') as f:
    groups={r['home']:r for r in csv.DictReader(f)}
def group_row(label,key):
    a,b=(int(groups[g][key]) for g in ('old','new'))
    return [label,f'{a:,}',f'{b:,}',f'{a+b:,}']
table(306,[group_row(title,key) for title,key in [
    ('录制数','recordings'),('方案一 WBC-QP 跟踪超限','qp_failed'),('原方案五跟踪超限','v5_failed'),
    ('方案二原解跟踪超限','r570_failed'),('任一原解跟踪超限','raw_failed'),
    ('方案二 1x 模拟下发中断','publish_interrupted'),('两类同时发生','both'),
    ('合并去重后的失败录制','failed_unique')]],h=22,heads=['指标','旧 Home','新 Home','合计'])
body(527,['原解按 200 Hz 评分，任一手位置误差超过 1 mm 或姿态误差超过 0.5° 即计该条超限。', '模拟下发采用 50 Hz 逆解和 200 Hz 插值，模拟反馈跟随上一拍指令。两类失败取并集。'],9.4,15)
sub(578,'下一步怎样选样本')
body(603,['旧 Home 先看 148 条因逆解不可用而中断的录制，以及三种原解都超限的 6 条。', '新 Home 的 708 条方案二原解全部达标，模拟下发仍有 160 条中断，其中 113 条为局部限速积压。', '两组任务和录制条件不同，失败率差异不能单独归因于起点。本次三条真机测试仅覆盖新 Home。'],9.8,18)
rect(38,672,519,105,light)
txt(50,693,'为什么与原 702 条、补测 1,752 条不同',10.7,teal,True)
for i,st in enumerate(['原 702 条严格匹配新 Home。补测中另有 6 条姿态属于新 Home，但实际起点偏离参考值。', '这 6 条中的 5 条进入失败集。新 Home 的失败录制共 316 + 5 = 321 条，旧 Home 为 521 条。', '000049 与 000001 来自原 702 条。Flip71 为另外的 action 录制，未计入 2,454 条。']):
    txt(50,715+20*i,st,9.5,dim,limit=493)
doc.showPage()
doc.save()
print(out)
