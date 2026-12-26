"""Build a self-contained viewer from matched scores and measured Home groups."""
import argparse
import csv
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
METHODS = ("qp", "v5", "r570")
METRICS = ("failed_steps", "overlap_steps", "acc_steps", "first_s", "max_mm", "max_deg",
           "min_body_mm", "min_hand_mm", "max_acc_ratio", "max_arm_step_deg")
PUBLISH = ("reason", "requested", "accepted", "matched", "over", "max_mm", "max_deg",
           "max_path_delay_ms", "input_matched", "input_over", "input_max_mm", "input_max_deg",
           "remaining_grid_steps")


def read_homes(path):
    homes = {}
    with path.open(encoding="utf-8-sig", newline="") as stream:
        for row in csv.DictReader(stream):
            name, home = row["file"], row["home"]
            if not name or name in homes or home not in ("old", "new"):
                raise ValueError(f"Invalid or repeated Home group: {name} {home}")
            fields = ("lift_mm", "left_j1_deg", "right_j1_deg", "left_j3_deg", "right_j3_deg")
            pose = [float(row[k]) for k in fields]
            if row["new_home_match"] not in ("0", "1") or not all(map(math.isfinite, pose)):
                raise ValueError(f"Invalid measured Home pose: {name}")
            matched = row["new_home_match"] == "1"
            if matched and home != "new":
                raise ValueError(f"Strict New Home match outside New Home group: {name}")
            identity = (row["cohort"], int(row["source_start_frame"]), row["data_sha256"])
            homes[name] = identity, dict(home=home, pose=pose, newMatch=matched)
    return homes


def encode(pairs, homes):
    """Keep one file identifier per episode and only the fields shown by the viewer."""
    records, seen = [], set()
    for scores, pub in pairs:
        path = pub["file"]
        if path in seen or pub["ok"] != (pub["reason"] == "completed"):
            raise ValueError(f"Duplicate trajectory or inconsistent outcome: {path}")
        seen.add(path)
        if pub["cohort"] not in ("原702", "新增1752"):
            raise ValueError(f"Unknown cohort: {pub['cohort']}")
        if path not in homes:
            raise ValueError(f"Missing Home assignment: {path}")
        identity, details = homes[path]
        if identity != (pub["cohort"], pub["start"], pub["digest"]):
            raise ValueError(f"Home assignment refers to a different input: {path}")
        row = dict(file=path, dataset=pub["dataset"], cohort=pub["cohort"],
                   start=pub["start"], steps=pub["steps"], **details)
        for m in METHODS:
            score = scores[m]
            if score["method"] != m or any(score[k] != pub[k] for k in
                                          ("file", "dataset", "cohort", "start", "steps")):
                raise ValueError(f"Unmatched inputs: {path} {m}")
            row[m] = {k: score[k] for k in METRICS}
        row["pub"] = {k: pub[k] for k in PUBLISH}
        records.append(row)
    if not records:
        raise ValueError("No matched episodes")
    if seen != homes.keys():
        raise ValueError("Home groups and scores cover different trajectories")
    data = json.dumps(records, ensure_ascii=False, separators=(",", ":"), allow_nan=False)
    return data.replace("<", r"\u003c")


PAGE = r"""<!doctype html>
<html lang="zh-CN">
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Gento · MuJoCo 轨迹对照</title>
<style>
:root{--ink:#152e3c;--muted:#526975;--rule:#dce6e8;--good:#067664;--low:#a63823;--mint:#def4ed}
*{box-sizing:border-box}
body{margin:0;background:#f1f5f6;color:var(--ink);font:14px/1.6 system-ui,"Microsoft YaHei",sans-serif;font-variant-numeric:tabular-nums}
main{width:min(1440px,96%);margin:24px auto 50px}
header,.bar,.tabs,.two,.headline{display:flex;align-items:center;justify-content:space-between;gap:12px;flex-wrap:wrap}
h1,h2,p{margin:0}h1{font-size:25px;letter-spacing:.02em}h2{font-size:17px}
p,.muted,small{color:var(--muted)}small{font-size:12px}b,strong{font-weight:650}
section,.bar{background:white;border:1px solid var(--rule);border-radius:14px;margin-top:14px;padding:16px}
button,select,input{font:inherit;color:inherit;border:1px solid #bfced3;border-radius:7px;padding:7px 11px;background:#fff;min-width:0;max-width:100%}
button,select,summary{cursor:pointer}button:hover:not(:disabled){border-color:var(--good);background:#eef9f5}button:disabled{opacity:.5;cursor:default}
button:focus-visible,select:focus-visible,input:focus-visible,summary:focus-visible{outline:3px solid #4092bc;outline-offset:2px}
.tabs{background:#e0e9ed;padding:4px;border-radius:10px;gap:2px}
.tabs button{background:transparent;border-color:transparent;padding:6px 13px}
.tabs [aria-pressed=true],.tabs [aria-pressed=true]:hover:not(:disabled){background:#14394a;color:#fff}
.home-grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(180px,100%),1fr));gap:8px;margin:10px 0}
.home-grid button{text-align:left;line-height:1.55;padding:9px 13px}
.home-grid button[aria-pressed=true]{background:#eaf6f3;border-color:var(--good);box-shadow:inset 0 0 0 1px var(--good)}
.home-grid small{display:block}
.home-grid b{font-size:16px}
#failset{margin-left:auto;flex:0 1 235px;min-width:min(210px,100%)}
.bar{gap:10px;padding:12px;align-items:end}
label{display:grid;gap:3px;color:var(--muted);font-size:12px;flex:1;min-width:125px}
label.wide{flex:2;min-width:215px}
label input,label select{width:100%;font-size:14px;color:var(--ink);height:38px}
.two{align-items:stretch;display:grid;grid-template-columns:minmax(0,2fr) minmax(295px,1fr)}
.two section{min-width:0}
.headline{margin-bottom:10px}
.scroll{overflow:auto}
table{width:100%;border-collapse:collapse;text-align:right;white-space:nowrap}
td,th{padding:9px 8px;border-bottom:1px solid var(--rule)}
th{font-size:12px;font-weight:600;color:#465f6d;background:#f3f7f8}
td:first-child,th:first-child{text-align:left}
tfoot td{border:0}
tfoot,thead{font-size:12px}
#summary td{padding:11px 8px}
.track{display:block;background:#e0eeec;border-radius:3px;overflow:hidden;margin-top:3px}
.track i{display:block;height:5px;background:#088674}
.cnt{color:var(--good);font-size:24px;line-height:1.3}
.good{color:var(--good)}.bad{color:var(--low);font-weight:600}
#causes{display:flex;gap:5px;flex-wrap:wrap;margin-top:9px}
#causes button{padding:3px 7px;border-color:#ead7cc;color:#8f371d;background:#fdf6f2;font-size:12px}
#causes button:hover{border-color:#a63823}
#list{min-width:965px}
#list td,#list th{padding:6px 8px}
#list tbody tr:not(.detail):hover,#list tbody tr.selected{background:#eaf6f3}
#list thead th:not(:first-child){text-align:center}
#list thead tr:nth-child(2) th{text-align:right}
#list tbody tr:not(.detail) td:nth-child(3n+3),#list .split{border-left:1px solid var(--rule)}
#list tbody td:last-child{text-align:center}
.ep{display:block;text-align:left;background:none;border-color:transparent;font-size:13px;padding:2px 4px}
.ep b{font-size:14px}.ep small{margin-left:9px}
.detail td{padding:0!important}
.detail div{background:#f6fafb;padding:12px 18px;white-space:normal;overflow-wrap:anywhere}
.detail p{margin:5px 0}
.detail th,.detail td{padding:5px 9px!important;text-align:right!important}
.detail td:first-child,.detail th:first-child{text-align:left!important}
.detail td:last-child{text-align:right!important}
.footer{margin-top:14px}.footer button{padding:5px 12px}
details{margin:15px 4px;color:var(--muted)}summary{font-weight:600}li{margin:3px 0}
#empty{padding:20px;text-align:center}
@media(max-width:1020px){.two{grid-template-columns:1fr;gap:0}}
@media(max-width:600px){main{margin:12px auto}h1{font-size:21px}section,.bar{padding:10px}.tabs button{padding:5px 8px}label.wide{min-width:100%}.bar{gap:6px}}
</style>
<main>
<header><div><h1>Gento · MuJoCo 轨迹对照</h1>
<p>离线运动学回放与模拟下发，未测真机动态跟踪、接触或抓取。</p></div>
<nav id="cohorts" class="tabs" aria-label="回归批次"></nav></header>
<noscript>请在启用 JavaScript 的浏览器中打开本地 HTML 文件。</noscript>
<section>
<div class="headline"><div><h2>按 Home 点查看失败轨迹</h2>
<p>下方数字按当前回归批次统计。任一原解跟踪超限或方案二模拟下发中断，计一次失败。</p></div>
<label id="failset">失败范围<select id="failure"></select></label></div>
<div id="homes" class="home-grid" role="group" aria-label="Home 点"></div>
<p>按起点升降和双臂 J1、J3 方向分组。旧 Home 约 540 mm，新 Home 约 660 mm。<span id="definition"></span></p>
</section>
<div class="bar">
<label class="wide">数据集<select id="dataset"></select></label>
<label class="wide">轨迹检索<input type="search" id="search" placeholder="任务名、文件路径或编号 71"></label>
<label>原解方案<select id="method"><option value="">任一方案</option><option value="qp">方案一</option><option value="v5">原方案五</option><option value="r570">方案二</option></select></label>
<label>原解筛选<select id="issue"><option value="">所有结果</option><option value="failed_steps">跟踪超限</option><option value="overlap_steps">模型负间距</option><option value="acc_steps">轴加速度超限</option><option value="pass">跟踪达标</option></select></label>
<label>方案二 1× 模拟下发<select id="reason"></select></label>
<button id="clear">清空筛选</button>
</div>
<div class="two">
<section>
<div class="headline"><h2>原解对比 · 200 Hz</h2><span id="selected" class="muted" aria-live="polite"></span></div>
<div class="scroll"><table><thead><tr><th>方案</th><th>跟踪达标轨迹</th><th>超限步</th><th>负间距轨迹</th><th>加速度超限轨迹</th></tr></thead><tbody id="summary"></tbody></table></div>
<p style="margin-top:10px">原速、10 Hz 滤波。任一手位置误差 &gt; 1 mm 或姿态误差 &gt; 0.5° 计超限一步。全程零超限步即跟踪达标。另两项单独统计。</p>
</section>
<section>
<div class="headline"><h2>方案二 · 1× 模拟下发</h2><small>50 Hz 逆解 · 200 Hz 指令</small></div>
<div id="publication"></div>
<div id="causes"></div>
</section>
</div>
<section>
<div class="headline"><div><h2>逐条对照</h2><p>点击轨迹展开详情。跟踪、负间距、加速度三列均为步数，0 表示未出现。</p></div>
<select id="sort" aria-label="排序"><option value="">按文件名</option><option value="failed_steps">跟踪超限步多的在前</option><option value="overlap_steps">负间距步多的在前</option><option value="acc_steps">加速度超限步多的在前</option><option value="steps">长轨迹在前</option></select></div>
<div class="scroll">
<table id="list"><thead><tr><th rowspan="2">数据集 / 轨迹</th><th rowspan="2">控制步</th>
<th colspan="3" class="split">方案一 · WBC-QP 开避碰</th><th colspan="3" class="split">原方案五</th><th colspan="3" class="split">方案二 · 570 mm 原解</th><th rowspan="2" class="split">方案二 1× 下发</th></tr>
<tr id="subhead"></tr></thead><tbody id="body"></tbody></table>
</div>
<p id="empty" hidden>没有符合条件的轨迹，请更改筛选条件。</p>
<div class="footer headline"><span id="range"></span><div><button id="prev">上一页</button> <span id="pages"></span> <button id="next">下一页</button></div></div>
</section>
<details><summary>如何读这些数据</summary><ul>
<li>各方案使用同一录制文件，从最接近首条动作时间戳的实测帧开始。回归批次标记测试顺序，Home 点按录制姿态分组，明细见 home_points.csv。两组任务、采样率和初始姿态均有差异，不能把失败率差异单独归因于 Home。</li>
<li>原批次的严格筛选同时要求与实测新 Home 的升降差 ≤3 mm、腰臂各轴角差 ≤2°、双手 TCP 位置差均 ≤12 mm 且角度差均 ≤2.5°。这些阈值只用于筛选数据。</li>
<li>负间距表示模型几何体重叠。加速度按各轴绝对值与该轴上限比较。两项均按控制步去重，独立于跟踪达标判定。</li>
<li>原解基于相同的 200 Hz 滤波目标。方案二另以 50 Hz 求解并模拟 200 Hz 插值和受限下发，使用虚拟时钟。完成只代表模拟流程走到终点。下发误差按路径进度或输入时间在已覆盖的关键帧比较。进度对齐后全程达标还要求所有关键帧均能对齐并无跟踪超限。</li>
<li>方案二 1× 为离线扩展。50 Hz 最后一个关键帧之后可能剩余 5–15 ms，工作区新版启动器要求末帧严格对齐。三方案的 200 Hz 原解均测至末帧。</li>
<li>选择原解方案会限定原解筛选和排序的范围。选“任一方案”时，满足所选条件的任一方案均会使该轨迹入选，按三者最大步数排序。汇总始终并列显示同一批选中轨迹的全部方案。</li>
</ul></details>
</main>
<script id="records" type="application/json">__DATA__</script>
<script>
'use strict';
const $ = id => document.getElementById(id);
const rows = JSON.parse($('records').textContent);
const methods = ['qp','v5','r570'];
const labels = {qp:'方案一 · WBC-QP',v5:'原方案五',r570:'方案二 · 570 mm'};
const homes = {all:'全部起点',old:'旧 Home',new:'新 Home'};
const rawFail = x => methods.some(k=>x[k].failed_steps>0);
const interrupted = x => x.pub.reason!=='completed';
const failed = x => rawFail(x)||interrupted(x);
const selections = {
  '':['全部轨迹',()=>true],
  any:['全部失败轨迹',failed],
  raw:['仅原解超限',x=>rawFail(x)&&!interrupted(x)],
  pub:['仅模拟下发中断',x=>!rawFail(x)&&interrupted(x)],
  both:['原解超限且下发中断',x=>rawFail(x)&&interrupted(x)],
  common:['三方案原解均超限',x=>methods.every(k=>x[k].failed_steps>0)]
};
const causes = new Map(Object.entries({
  'completed':'完成','IK failure':'逆解失败','SDK timeout':'SDK 超时',
  'IK failure or SDK timeout':'逆解失败或 SDK 超时',
  'speed or acceleration limit':'速度或加速度超限',
  'full-speed interpolation backlog':'插值积压','unsafe stopping path':'制动路径不满足要求',
  'planned self-clearance too small':'指令模型间距不足','no arm clearance direction':'未找到手臂避让方向',
  'excessive clearance correction':'间距修正量过大','raw IK outside tolerance':'原始逆解超限',
  'position or coupled wrist limit':'关节位置或腕部耦合限制',
  'return to the recording Home before starting':'接近起点偏差过大','filter did not settle':'滤波未收敛'
}));
const reason = r => causes.get(r) || r;
const esc = s => String(s).replace(/[&<>"']/g, c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'})[c]);
const fmt = n => n.toLocaleString('zh-CN');
const pct = (n,total) => total ? (n*100/total).toFixed(2)+'%' : '—';
const fixed = (n,d=3) => n==='' || n==null ? '—' : n.toFixed(d);
const ratio = (a,b) => fmt(a)+' / '+fmt(b);
const counter = n => '<td class="'+(n?'bad':'muted')+'">'+fmt(n)+'</td>';
const status = p => '<span class="'+(p.reason==='completed'?'good':'bad')+'" title="'+esc(p.reason)+'">'+esc(reason(p.reason))+'</span>';
const size=30;
let cohort='all', home='all', page=0, filtered=[];
function scope(k){return k==='all'?rows:rows.filter(r=>r.cohort===k)}
function groupFor(key){
  const group=scope(cohort);
  return key==='all'?group:group.filter(x=>x.home===key);
}
function selectHome(key){
  home=key;
  for(const b of $('homes').children) b.setAttribute('aria-pressed',String(b.value===key));
  const group=groupFor(key);
  const current=$('failure').value;
  $('failure').replaceChildren();
  for(const [id,[label,test]] of Object.entries(selections))
    $('failure').add(new Option(label+' · '+fmt(group.filter(test).length),id));
  $('failure').value=current;
  refresh();
}
function buildScope(k){
  cohort=k;
  $('cohorts').replaceChildren();
  for(const [key,name] of [['all','全部批次'],['原702','原批次'],['新增1752','增补批次']]){
    const b=document.createElement('button');
    b.textContent=name+' '+fmt(scope(key).length);
    b.setAttribute('aria-pressed',String(k===key));
    b.onclick=()=>buildScope(key);
    $('cohorts').append(b);
  }
  const group=scope(k);
  const extra=group.filter(x=>x.home==='new'&&!x.newMatch).length;
  $('definition').textContent=extra?'其中 '+extra+' 条新 Home 录制超出原批次严格筛选范围，已在明细中标注。':'';
  $('homes').replaceChildren();
  for(const [key,text] of Object.entries(homes)){
    const subset=groupFor(key);
    if(!subset.length) continue;
    const count=subset.filter(failed).length;
    const b=document.createElement('button');
    b.value=key;
    b.innerHTML='<b>'+text+' · '+fmt(subset.length)+' 条</b><small>失败 '+fmt(count)+' 条 · '+pct(count,subset.length)+'</small>';
    b.onclick=()=>selectHome(key);
    $('homes').append(b);
  }
  const datasets=[...new Set(group.map(r=>r.dataset))].sort();
  $('dataset').replaceChildren(new Option('全部数据集 · '+datasets.length,''));
  for(const s of datasets) $('dataset').add(new Option(s,s));
  $('reason').replaceChildren(new Option('所有状态',''),new Option('完成','completed'),new Option('全部中断','!'));
  for(const s of [...new Set(group.map(r=>r.pub.reason))].sort())
    if(s!=='completed') $('reason').add(new Option(reason(s),s));
  reset();
}
function reset(){
  for(const id of ['failure','dataset','search','method','issue','reason','sort']) $(id).value='';
  selectHome('all');
}
function refresh(){
  const [dataset,q,m,f,r,sort]=['dataset','search','method','issue','reason','sort'].map(id=>$(id).value.trim().toLowerCase());
  const chosen=m?[m]:methods;
  const match=x=>!f || (f==='pass'?x.failed_steps===0:x[f]>0);
  const activity=x=>sort==='steps'?x.steps:Math.max(...chosen.map(k=>x[k][sort]));
  const query=q.split(/\s+/);
  const failureMatch=selections[$('failure').value][1];
  filtered=groupFor(home).filter(x=>{
    const outcome=x.pub.reason.toLowerCase();
    return failureMatch(x) && (!dataset || x.dataset.toLowerCase()===dataset) && chosen.some(k=>match(x[k]))
      && (!r || (r==='!'?outcome!=='completed':outcome===r))
      && query.every(token=>/^\d{1,6}$/.test(token) ? x.file.endsWith('_'+token.padStart(6,'0')+'.hdf5') : x.file.toLowerCase().includes(token));
  });
  if(sort) filtered.sort((a,b)=>activity(b)-activity(a));
  const n=filtered.length;
  $('selected').textContent=homes[home]+' · '+fmt(n)+' 条 · 每方案 '+fmt(filtered.reduce((s,x)=>s+x.steps,0))+' 步';
  $('summary').innerHTML=methods.map(k=>{
    const a=filtered.map(r=>r[k]);
    const pass=a.filter(s=>!s.failed_steps).length;
    const bar=n?'<span class="track"><i style="width:'+pct(pass,n)+'"></i></span>':'';
    return '<tr><td>'+labels[k]+'</td><td><b>'+fmt(pass)+'</b> · '+pct(pass,n)+bar+'</td>'+
      counter(a.reduce((v,s)=>v+s.failed_steps,0))+counter(a.filter(s=>s.overlap_steps).length)+
      counter(a.filter(s=>s.acc_steps).length)+'</tr>';
  }).join('');
  const complete=filtered.filter(r=>r.pub.reason==='completed');
  const ok=complete.length;
  const clean=complete.filter(r=>!r.pub.over && r.pub.matched===r.pub.requested).length;
  $('publication').innerHTML='<b class="cnt">'+ratio(ok,n)+'</b> 条完成 · '+pct(ok,n)+
    '<span class="track"><i style="width:'+(n?pct(ok,n):'0%')+'"></i></span>'+
    '<p>其中 '+fmt(clean)+' 条按路径进度对齐后全程达标。中断 '+fmt(n-ok)+' 条。</p>';
  const counts=new Map();
  for(const {pub:p} of filtered) if(p.reason!=='completed') counts.set(p.reason,1+(counts.get(p.reason)||0));
  $('causes').replaceChildren();
  for(const [cause,amount] of [...counts].sort((a,b)=>b[1]-a[1])){
    const b=document.createElement('button');
    b.textContent=reason(cause)+' '+fmt(amount);
    b.title='筛选或取消筛选 · '+cause;
    b.onclick=()=>{$('reason').value=$('reason').value===cause?'':cause;refresh()};
    $('causes').append(b);
  }
  page=0;
  draw();
}
function detail(r){
  const p=r.pub;
  const [lift,l1,r1,l3,r3]=r.pose.map(x=>fixed(x,2));
  const match=r.home==='new'?(r.newMatch?'符合原批次严格筛选条件':'超出原批次严格筛选范围'):'';
  const rows=methods.map(k=>{
    const s=r[k];
    return '<tr><td>'+labels[k]+'</td><td>'+fixed(s.first_s)+'</td><td>'+fixed(s.max_mm,4)+' / '+fixed(s.max_deg,4)+
      '</td><td>'+fixed(s.min_body_mm)+' / '+fixed(s.min_hand_mm)+'</td><td>'+fixed(s.max_acc_ratio,4)+
      '</td><td>'+fixed(s.max_arm_step_deg)+'</td></tr>';
  }).join('');
  const stats=(k,label)=>p[k+'matched'] ? label+'超限 '+ratio(p[k+'over'],p[k+'matched'])+' 帧，峰值 '+
    fixed(p[k+'max_mm'])+' mm / '+fixed(p[k+'max_deg'])+'°' : label+'暂无覆盖帧';
  return '<td colspan="12"><div><b>'+esc(r.file)+'</b> · '+homes[r.home]+' · 对齐起始帧 '+r.start+'（从 0 计）'+
    '<p>升降 '+lift+' mm · 左 / 右 J1 '+l1+'° / '+r1+'° · 左 / 右 J3 '+l3+'° / '+r3+'°'+(match?' · '+match:'')+'</p>'+
    '<table><thead><tr><th>原解</th><th>首次跟踪超限 s</th><th>跟踪峰值 mm / °</th><th>身体 / 手最小间距 mm</th><th>加速度峰值 / 上限</th><th>最大臂单步 °</th></tr></thead><tbody>'+
    rows+'</tbody></table><p>方案二 1× 模拟下发 · '+status(p)+' · '+esc(p.reason)+' · 接收 '+ratio(p.accepted,p.requested)+
    ' 个逆解目标 · 最大路径滞后 '+fixed(p.max_path_delay_ms,1)+' ms · 末个 50 Hz 目标后剩余 '+(5*p.remaining_grid_steps)+' ms</p><p>'+stats('','路径对齐后')+'。'+stats('input_','按输入时间')+'。</p></div></td>';
}
function draw(){
  const start=page*size;
  const part=filtered.slice(start,start+size);
  $('body').replaceChildren();
  for(const x of part){
    const tr=document.createElement('tr');
    const id=x.file.split('/').pop().replace(/^raw_episode_/,'').replace(/\.hdf5$/,'');
    tr.innerHTML='<td><button class="ep" aria-expanded="false" title="'+esc(x.file)+'"><b>＋ '+esc(id)+'</b><small>'+
      homes[x.home]+' · '+x.cohort+(x.home==='new'&&!x.newMatch?' · 超出筛选范围':'')+
      '</small><br>'+esc(x.dataset)+'</button></td><td>'+fmt(x.steps)+'</td>'+
      methods.map(m=>counter(x[m].failed_steps)+counter(x[m].overlap_steps)+counter(x[m].acc_steps)).join('')+
      '<td>'+status(x.pub)+'</td>';
    const b=tr.querySelector('button');
    b.onclick=()=>{
      const open=tr.classList.toggle('selected');
      b.setAttribute('aria-expanded',String(open));
      b.querySelector('b').textContent=(open?'− ':'＋ ')+id;
      if(open){
        const more=document.createElement('tr');
        more.className='detail';
        more.innerHTML=detail(x);
        tr.after(more);
      }else tr.nextElementSibling.remove();
    };
    $('body').append(tr);
  }
  const n=filtered.length;
  $('empty').hidden=!!n;
  $('range').textContent=n?'第 '+fmt(start+1)+'–'+fmt(start+part.length)+' 条，共 '+fmt(n)+' 条':'无匹配';
  $('pages').textContent=ratio(n?page+1:0,Math.ceil(n/size))+' 页';
  $('prev').disabled=page===0;
  $('next').disabled=start+size>=n;
}
$('subhead').innerHTML='<th class="split">跟踪</th><th>负间距</th><th>加速度</th>'.repeat(3);
for(const id of ['failure','method','issue','dataset','sort','reason']) $(id).onchange=refresh;
$('search').oninput=refresh;
$('clear').onclick=reset;
for(const [name,delta] of [['prev',-1],['next',1]]) $(name).onclick=()=>{
  page+=delta;draw();$('list').scrollIntoView({block:'start'});
};
buildScope('all');
</script>
</html>
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, default=ROOT / "sim/out/all_motion/results.json")
    parser.add_argument("--homes", type=Path, default=ROOT / "docs/MuJoCo2454/home_points.csv")
    parser.add_argument("--output", type=Path, default=ROOT / "docs/MuJoCo2454/index.html")
    args = parser.parse_args()
    pairs = json.loads(args.input.read_text(encoding="utf-8"))["pairs"]
    page = PAGE.replace("__DATA__", encode(pairs, read_homes(args.homes)))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(page, encoding="utf-8")
    print(args.output, len(page.encode()), "bytes")


if __name__ == "__main__":
    main()
