"""Check all per-tick errors against the author's metric and export paired results."""
import csv
import json
import sys
from collections import Counter
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'sim/out/apex/home702'
DOCS=ROOT/'docs'
MODES={'wbc-qp':'WBC 开避碰','scheme5':'方案五','default':'WBC 默认关避碰'}
REFS={'wbc-qp':'wbc-qp_f10','scheme5':'scheme5_f10','default':'wbc-qp_diag'}
rows=json.loads((OUT/'manifest.json').read_text())
assert len(rows)==len(set(r['file'] for r in rows))==len(set(r['sha256'] for r in rows))==702


def stem(row):
    return row['file'].replace('/','__').removesuffix('.hdf5')


def inspect(row):
    results={}
    for mode in MODES:
        base=OUT/mode/stem(row)
        result=json.loads(base.with_suffix('.json').read_text())
        assert result['sha256']==row['sha256'] and result['episode']==stem(row)
        with np.load(base.with_suffix('.npz')) as f:
            t=f['t']
            e=f['errors']
            q=f['q']
            clear=f['clearance']
            total=f['errors_total']
        assert np.array_equal(t,np.arange(0,row['seconds'],.005))
        assert len(t)==result['frames']==result['segments'] and result['filter_cutoff_hz']==10
        assert e.shape==total.shape==(len(t),2,2) and q.shape==(len(t),17)
        assert all(np.isfinite(x).all() for x in [e,q,clear,total]) and e.min()>=0
        assert np.allclose(e.max((0,1)),[result['position_error_mm']['max'],result['rotation_error_deg']['max']],rtol=0,atol=1e-10)
        over=e>np.array([1.,.5])
        bad=over.any(axis=(1,2))
        assert int(bad.sum())==result['failed_frames']
        assert int((clear[:,1]<0).sum())==result['hand_below_0']
        assert int((clear[:,0]<0).sum())==result['body_below_0']
        if row['file']=='MoveFlipParcelHandToHand_20261103_1045/raw_episode_000049.hdf5':
            assert int(bad.sum())=={'wbc-qp':47,'scheme5':167,'default':0}[mode]
            old=OUT.parent/'wbc49/author'/('regression_'+REFS[mode])/'wbc49__aligned.npz'
            if old.exists():
                with np.load(old) as prev:
                    assert np.array_equal((prev['errors']>[1,.5]).any((1,2)),bad)
        intervals=[]
        for i,j in np.flatnonzero(np.diff(np.r_[0,bad,0])).reshape(-1,2):
            peak=e[i:j].max(axis=0)
            intervals.append([int(i),int(j-1),*[float(x) for x in peak.ravel()]])
        assert sum(j-i+1 for i,j,*_ in intervals)==int(bad.sum())
        pos,rot=over.any(1).T
        results[mode]=dict(bad=int(bad.sum()),left=int(over[:,0].any(1).sum()),
             right=int(over[:,1].any(1).sum()),position=int(pos.sum()),rotation=int(rot.sum()),
             onlyPos=int((pos&~rot).sum()),onlyRot=int((rot&~pos).sum()),both=int((pos&rot).sum()),
             peaks=e.max(0).ravel().tolist(),intervals=intervals,
             mm=float(e[:,:,0].max()),deg=float(e[:,:,1].max()),
             totalmm=result['position_error_total_mm']['max'],totaldeg=result['rotation_error_total_deg']['max'],
             step=result['arm_step_change_max_deg'],acc=result['steps_over_acceleration'],
             hand=result['hand_clearance_min_mm'],body=result['body_clearance_min_mm'],
             overlap=int((clear<0).any(axis=1).sum()),handOverlap=result['hand_below_0'],bodyOverlap=result['body_below_0'],
             qp1=result['level1_failures'],qp2=result['level2_failures'],relax=result['acc_relaxed'],
             active=result['col_active'],stop=result['col_stop'])
    return dict(**row,n=len(t),**results)


def export_csv(path,headers,items):
    with path.open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.writer(f)
        w.writerow(headers)
        for item in items:
            assert len(item)==len(headers)
            w.writerow(item)


def export(data):
    assert sum(r['n'] for r in data)==2394654
    data.sort(key=lambda r:(-r['wbc-qp']['bad'],-r['scheme5']['bad'],-r['default']['bad'],r['file']))
    (OUT/'paired.json').write_text(json.dumps(data))
    keys={'bad':'失败步','mm':'位置峰值 mm','deg':'姿态峰值 °','step':'臂单步峰值 °','acc':'加速度超限步',
          'hand':'手部最小间距 mm','body':'身体最小间距 mm','overlap':'模型负间距步',
          'totalmm':'对未滤波参考的位置峰值 mm','totaldeg':'对未滤波参考的姿态峰值 °',
          'left':'左手失败步','right':'右手失败步','onlyPos':'仅位置失败步','onlyRot':'仅姿态失败步','both':'位置姿态均失败步'}
    cols=['文件','原始起始帧','时长 s','控制步数']+[label+' '+field for label in MODES.values() for field in keys.values()]
    cols+=['开避碰 QP1 失败次数','开避碰 QP2 失败次数','开避碰 制动步','方案五无解计数','方案五 SDK 超时次数','默认 QP1 失败次数','默认 QP2 失败次数']
    def detail(r):
        a,b,c=[r[k] for k in MODES]
        return [r['file'],r['start'],round(r['seconds'],9),r['n']]+[r[m][k] for m in MODES for k in keys]+[a['qp1'],a['qp2'],a['stop'],b['qp1'],b['qp2'],c['qp1'],c['qp2']]
    export_csv(DOCS/'Home702_results.csv',cols,map(detail,data))
    def failures():
        for r in data:
            if not any(r[m]['bad'] for m in MODES): continue
            fields=[r['file'],r['n']]
            for m in MODES:
                q=r[m]
                times=' | '.join(f'{i/200:.3f}–{j/200:.3f}' for i,j,*_ in q['intervals'])
                fields+=[q['bad'],f"{100*q['bad']/r['n']:.4f}%",times,q['mm'],q['deg']]
            yield fields
    export_csv(DOCS/'Home702_failures.csv',['文件','控制步数']+[label+' '+title for label in MODES.values() for title in ('失败步','失败步占比','超限区间 s','最大位置误差 mm','最大姿态误差 °')],failures())
    def segments():
        for r in data:
            for m,label in MODES.items():
                for i,j,*peak in r[m]['intervals']:
                    yield [r['file'],label,i,j,f'{i/200:.3f}',f'{j/200:.3f}',j-i+1,*peak]
    export_csv(DOCS/'Home702_intervals.csv',['文件','方法','起始步','结束步','起点 s','终点 s','失败步','左位置 mm','左姿态 °','右位置 mm','右姿态 °'],segments())
    for m in MODES:
        a=[r[m] for r in data]
        assert all(x['onlyPos']+x['onlyRot']+x['both']==x['bad'] for x in a)
        print(m,'failed',sum(x['bad']>0 for x in a),'model overlaps',sum(x['overlap']>0 for x in a),'any acc',sum(x['acc']>0 for x in a))
        print('totals',{k:sum(x[k] for x in a) for k in ('bad','onlyPos','onlyRot','both','acc','handOverlap','bodyOverlap','overlap','qp1','qp2','relax','active','stop')})
        print('max',{k:max(x[k] for x in a) for k in ('mm','deg','step','totalmm','totaldeg')},'min',{k:min(x[k] for x in a) for k in ('body','hand')})
        summary=[json.loads((OUT/m/(stem(r)+'.json')).read_text()) for r in rows]
        (OUT/('regression_'+m+'_summary.json')).write_text(json.dumps(summary,indent=1))
    print('bits W/S/D',Counter(''.join(str(int(bool(r[m]['bad']))) for m in MODES) for r in data))


if __name__=='__main__':
    preview='--partial' in sys.argv
    complete=[r for r in rows if all((OUT/m/(stem(r)+'.json')).exists() for m in MODES)]
    if not preview:
        assert len(complete)==702,len(complete)
        for m in MODES:
            for ext in ['json','npz']:
                assert {f.stem for f in (OUT/m).glob('*.'+ext)}=={stem(r) for r in rows}
    with ProcessPoolExecutor(5) as pool:
        pairs=list(pool.map(inspect,complete,chunksize=5))
    print('validated',len(pairs))
    if preview:
        (OUT/'preview.json').write_text(json.dumps(pairs))
    else:
        export(pairs)
