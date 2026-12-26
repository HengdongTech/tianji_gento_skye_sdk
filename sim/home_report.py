"""Collect Home-screened V5 results, verifying full coverage before export."""
import csv
import json
from collections import Counter
from pathlib import Path
from home_screen import OUT

DOCS = Path(__file__).resolve().parents[1]/'docs'
screen = {r['file']:r for r in json.loads((OUT/'screen.json').read_text())}
assert len(screen)==len((OUT/'starts.jsonl').read_text().splitlines())
records = []
for kind in ['aligned','raw']:
    jobs = {f for f,r in screen.items() if r.get(kind+'_lift_mm',999)<=3 and r[kind+'_angle_deg']<=2}
    rows = [json.loads(p.read_text()) for p in sorted((OUT/kind).glob('*.json'))]
    assert len(rows)==len(jobs) and {r['file'] for r in rows}==jobs,(kind,len(jobs),len(rows))
    for r in rows:
        info=screen[r['file']]
        assert r['kind']==kind and r['start']==(0 if kind=='raw' else info['action_idx'])
        assert r['start']+r['frames']==info['n']
        assert r['fail']==sum(b-a+1 for a,b,_,_ in r['intervals'])
        r['match']=info[kind+'_match']
        records.append(r)


def table(name, header, data):
    with (DOCS/name).open('w',encoding='utf-8-sig',newline='') as f:
        writer=csv.writer(f)
        writer.writerow(header)
        writer.writerows(data)


fields = ['lift_mm','angle_deg','mm','deg','match']
table('IK_Home_screen.csv',['file','n','action_idx','offset_ms','preroll_s']+
      [k+'_'+c for k in ('raw','aligned') for c in fields]+['error'],
      ([name]+[r.get(c,'') for c in ['n','action_idx','offset_ms','preroll_s']+
       [k+'_'+c for k in ('raw','aligned') for c in fields]+['error']] for name,r in screen.items()))
header = ['起点','HDF5 文件','符合 Home','原始起始帧','升降差 mm','腰臂最大角差 °','最大 TCP 差 mm',
          '最大 TCP 角差 °','帧数','时长 s','失败帧','退回成功帧','躯干缺解','躯干超时','最大臂单步 °',
          '原始解超速区间数','最大采样间隔 ms','原始 IK P95 mm','伺服 P95 mm','加延迟 P95 mm',
          '失败区间（原始帧号，含两端）','失败区间（相对起点秒）']
def fmt(r):
    k = r['kind']
    return (['动作对齐' if k=='aligned' else '原始首帧', r['file'], '是' if r['match'] else '否',r['start']]
            +[round(screen[r['file']][k+'_'+field],5) for field in fields[:-1]]
            +[r[c] for c in ['frames','seconds','fail','held','missing','timeouts','step','over_speed_intervals','gap_ms']]
            +[r[c]['worst_hand_p95_mm'] for c in ['raw','servo','delayed']]
            +[' | '.join(f'{a}–{b}' for a,b,_,_ in r['intervals']),
              ' | '.join(f'{a:.4f}–{b:.4f}' for _,_,a,b in r['intervals'])])

records.sort(key=lambda r:(not r['match'],r['kind'],-r['fail'],r['file']))
table('IK_Home_results.csv',header,map(fmt,records))
table('IK_Home_failures.csv',header,[fmt(r) for r in records if r['match'] and r['fail']])
for k in ('aligned','raw'):
    z=[r for r in records if r['kind']==k and r['match']]
    print(k,len(z),Counter(r['file'].split('/')[0] for r in z))
    print({key:sum(r[key] for r in z) for key in ('frames','fail','held','missing','timeouts','b1','b2','h5','over_speed_intervals')})
    for c in ('raw','servo','delayed'):
        print(c,sum(r[c]['worst_hand_p95_mm'] for r in z)/len(z))
    print('over6',sum(r['step']>6 for r in z),'max',max(r['step'] for r in z))
    print('failures',[(r['file'],r['fail'],r['frames']) for r in z if r['fail']])
print('extra',[(r['file'],r['fail']) for r in records if not r['match']])
