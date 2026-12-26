"""Check the saved full trajectories, count joint and TCP events, and export matched rows."""
import argparse
import collections
import csv
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from evaluate import key, historical, ROOT, OUT, BASE, HISTORY
import numpy as np
from robot import Robot

DOC=ROOT/'docs/MuJoCo2454'
LIMIT=Robot().acc
METHODS={'qp':'方案一 WBC-QP 开避碰','v5':'原方案五','r570':'方案二 570 mm 原解'}
OLD='原702'
NEW='新增1752'
ALL='全量2454'


def read(row):
    stem=key(row)
    n=len(np.arange(0,row['seconds'],.005))
    base=dict(cohort=OLD if row['old'] else NEW,dataset=row['file'].split('/')[0],
              file=row['file'],start=row['start'],steps=n)
    pub=json.loads((OUT/'stream_results'/(stem+'.json')).read_text())
    assert pub['digest']==row['sha256'] and pub['requested']==(n+3)//4
    assert pub['ok']==(pub['reason']=='completed')
    if pub['ok']:
        # The launcher settles on joint position. The smoothed path index can
        # still trail the last input index during an end hold.
        assert pub['requested']==pub['accepted']==pub['input_matched']
        assert 0<pub['matched']<=pub['requested'] and pub['max_acc_ratio']<=1.000001
    with np.load(OUT/'r50'/(stem+'.npz')) as z:
        assert z['digest'].item()==row['sha256']
        issue=pub['ik_failure_index']
        if issue is not None:
            cause=z['counts'][issue]
            if pub['reason']=='IK failure or SDK timeout':
                assert pub['accepted']==issue
                pub['reason']='SDK timeout' if cause[1] else 'IK failure'
    pub=dict(base,**pub)
    results={}
    intervals=[]
    with np.load(OUT/'metrics'/(stem+'.npz')) as z:
        assert z['digest'].item()==row['sha256']
        for m in METHODS:
            y=z[m]
            v=z[m+'_qd']
            assert y.shape==(n,10) and v.shape==(n,17)
            assert np.isfinite(y).all() and np.isfinite(v).all()
            assert np.all(y[:,:8]>=0)
            pos=y[:,[0,2]].max(1)
            deg=y[:,[1,3]].max(1)
            bad=(pos>1)|(deg>.5)
            acc=abs(np.diff(v,axis=0,prepend=np.zeros((1,17))))/.005
            over=(acc>LIMIT*(1+1e-6)).any(1)
            overlap=(y[:,8:]<0).any(1)
            margin=(y[:,8:]<[.02,.005]).any(1)
            counts=z[m+'_counts']
            if m=='qp':
                assert counts.shape==(n,5) and (np.diff(counts,axis=0)>=0).all()
                c1,c2,active,stop,relax=counts[-1].tolist()
            else:
                c1,c2=counts.tolist()
                active=stop=relax=''
            item=dict(base,method=m,failed_steps=int(bad.sum()),
                      first_s=float(bad.argmax()*.005) if bad.any() else '',
                      max_mm=float(pos.max()),max_deg=float(deg.max()),
                      pos_peak_s=float(pos.argmax()*.005),rot_peak_s=float(deg.argmax()*.005),
                      max_raw_mm=float(y[:,[4,6]].max()),max_raw_deg=float(y[:,[5,7]].max()),
                      min_body_mm=float(y[:,8].min()*1000),min_hand_mm=float(y[:,9].min()*1000),
                      overlap_steps=int(overlap.sum()),below_20_5_steps=int(margin.sum()),
                      acc_steps=int(over.sum()),max_acc_ratio=float((acc/LIMIT).max()),
                      max_arm_step_deg=float(np.degrees(abs(v[:,3:]).max()*.005)),
                      level1_or_ik=c1,level2_or_timeout=c2,collision_active=active,stop=stop,
                      relaxed=relax,sha256=row['sha256'])
            results[m]=item
            if row['old']:
                old=historical()[row['file']][HISTORY[m][1] if m!='qp' else 'wbc-qp']
                if m!='qp':
                    assert [item[k] for k in ('failed_steps','acc_steps','overlap_steps')]==[old[k] for k in ('bad','over','overlap')],(stem,m)
                    np.testing.assert_allclose([item['max_mm'],item['max_deg'],item['min_body_mm'],item['min_hand_mm']],
                                               [old[k] for k in ('mm','deg','body','hand')],rtol=0,atol=1e-7)
            for a,b in np.flatnonzero(np.diff(np.r_[0,bad,0])).reshape(-1,2):
                intervals.append(dict(file=row['file'],method=m,first_step=int(a),last_step=int(b-1),
                    start_s=a*.005,end_s=(b-1)*.005,steps=int(b-a),max_mm=float(pos[a:b].max()),
                    max_deg=float(deg[a:b].max()),overlap_steps=int(overlap[a:b].sum()),
                    acc_steps=int(over[a:b].sum())))
    return results,pub,intervals


def aggregate(rs):
    groups=collections.defaultdict(list)
    for results,pub in rs:
        for cohort in (ALL,pub['cohort']):
            for dataset in ('*',pub['dataset']):
                groups[cohort,dataset].append((results,pub))
    totals=[]
    for (cohort,dataset),lst in groups.items():
        for m in METHODS:
            rows=[r[m] for r,p in lst]
            total=dict(cohort=cohort,dataset=dataset,method=m,episodes=len(rows),
                       steps=sum(r['steps'] for r in rows))
            for k,field in [('failed','failed_steps'),('overlap','overlap_steps'),
                            ('acc','acc_steps'),('below_20_5','below_20_5_steps')]:
                total[k+'_episodes']=sum(bool(r[field]) for r in rows)
                total[field]=sum(r[field] for r in rows)
            total['passed']=len(rows)-total['failed_episodes']
            total['all_three_clear']=sum(not(r['failed_steps'] or r['acc_steps'] or r['overlap_steps']) for r in rows)
            for field in ('max_mm','max_deg','max_raw_mm','max_raw_deg','max_arm_step_deg','max_acc_ratio'):
                total[field]=max(r[field] for r in rows)
            for field in ('min_hand_mm','min_body_mm'):
                total[field]=min(r[field] for r in rows)
            for field in ('level1_or_ik','level2_or_timeout','collision_active','stop','relaxed'):
                total[field]=sum(r[field] for r in rows) if rows[0][field]!='' else ''
            totals.append(total)
    return totals


def csvout(name,rows):
    with (DOC/name).open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator='\n')
        w.writeheader()
        for r in rows:
            w.writerow({k:round(v,9) if isinstance(v,float) else v for k,v in r.items()})


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--partial',action='store_true')
    p.add_argument('--workers',type=int,default=4)
    args=p.parse_args()
    rows=json.loads((OUT/'manifest.json').read_text())
    assert len(rows)==len({r['file'] for r in rows})==len({r['sha256'] for r in rows})==2454
    if args.partial:
        rows=[r for r in rows if (OUT/'stream_results'/(key(r)+'.json')).exists()]
    else:
        for folder,ext in [('metrics','npz'),('targets','npz'),('r50','npz'),('stream_results','json')]:
            assert {p.stem for p in (OUT/folder).glob('*.'+ext)}=={key(r) for r in rows},folder
    with ProcessPoolExecutor(args.workers) as pool:
        result=list(pool.map(read,rows,chunksize=5))
    pairs=[(r,p) for r,p,_ in result]
    totals=aggregate(pairs)
    for t in totals:
        if t['dataset']=='*':
            print(t['cohort'],t['method'],[t[k] for k in ['episodes','steps','passed','failed_steps','overlap_episodes','acc_episodes','all_three_clear','level2_or_timeout']])
    print('stream',collections.Counter(p['reason'] for r,p in pairs))
    if args.partial:
        return
    assert all(t['steps']==12183189 for t in totals if t['cohort']==ALL and t['dataset']=='*')
    items=[r[m] for r,p in pairs for m in METHODS]
    intervals=[i for r,p,ints in result for i in ints]
    assert sum(x['steps'] for x in intervals)==sum(x['failed_steps'] for x in items)
    DOC.mkdir(exist_ok=True)
    csvout('episodes.csv',items)
    csvout('intervals.csv',intervals)
    csvout('publisher.csv',[p for r,p in pairs])
    csvout('summary.csv',totals)
    (OUT/'results.json').write_text(json.dumps(dict(pairs=pairs,totals=totals),ensure_ascii=False,allow_nan=False))
    print('all checks passed',len(items),'episode scores',len(intervals),'intervals',len(pairs),'1x runs')


if __name__=='__main__':
    main()
