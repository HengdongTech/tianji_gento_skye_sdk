"""Audit paired experiments, including raw duplicates and same-tick QP fallback."""
from pathlib import Path
import json,csv,sys
import numpy as np
import h5py
root=Path(__file__).resolve().parents[1]
D=root/'sim/out/apex/home702'
diag=D/'diag65'
sys.path.insert(0,str(D/'ref/wbc_alg'))
import solver
base=solver.WBC(np.zeros(17))
records=[]
for r in json.loads((D/'paired.json').read_text()):
    if not r['default']['bad']:continue
    path=Path(r['file'])
    key=path.parent.name+'__'+path.stem
    def load(m):
        return json.loads((diag/m/(key+'.json')).read_text())
    x=load('baseline')
    a=load('no_acc_box')
    half=load('half')
    dedup=load('dedup')
    with np.load(D/'default'/(key+'.npz')) as f:
        t=f['t'];e=f['errors'];v=f['qd']
    for m,z in [('baseline',x),('no_acc_box',a),('half',half),('dedup',dedup)]:
        with np.load(diag/m/(key+'.npz')) as f:
            assert np.sum((f['errors']>[1,.5]).any((1,2)))==z['failed_frames']
            if m!='half': assert np.array_equal(f['t'],t)
    bad=(e>[1,.5]).any((1,2))
    assert bad.sum()==r['default']['bad'] and x['failed_frames']==bad.sum()
    accel=abs(np.diff(v,axis=0,prepend=np.zeros((1,17))))/(.005*base.acc)
    at_acc=(accel>=1-1e-6).any(axis=1)
    at_speed=(abs(v)/base.speed>=1-1e-6).any(axis=1)
    before=np.convolve(at_acc.astype(int),np.ones(11),mode='full')[:len(t)]>0
    with h5py.File(D/'input'/path) as h:
        ns=h['states/timestamp_ns'][:].astype('int64')
        q=h['states/values'][:][:,[16,18,17,*range(7),*range(8,15)]]
        ts=(ns-ns[0])*1e-9
        delta=np.abs(np.diff(q,axis=0))
        repeat=(delta==0).all(axis=1)
        after=ts[2:][repeat[:-1]&~repeat[1:]]
    starts=np.flatnonzero(np.diff(np.r_[0,bad.astype(int)])==1)
    dupcount=sum(int(np.any((after>=t[k]-.050)&(after<=t[k]+.012))) for k in starts)
    qticks=np.zeros(len(t),int)
    for i,m,n in x['qp_ticks']:qticks[i]=n
    assert qticks.sum()==x['level2_failures']
    records.append(dict(file=str(path),n=len(t),bad=int(bad.sum()),segments=len(starts),duplicates_near_start=dupcount,
        max_mm=e[:,:,0].max(),max_deg=e[:,:,1].max(),position_only=r['default']['onlyPos'],rotation_only=r['default']['onlyRot'],both=r['default']['both'],
        acc_hit=int((bad&at_acc).sum()),acc_within_50ms=int((bad&before).sum()),speed_hit=int((bad&at_speed).sum()),
        fail1=x['level1_failures'],fail2=x['level2_failures'],fail2_same_step=int(((qticks>0)&bad).sum()),
        v5_bad=r['scheme5']['bad'],v5_acc_over=r['scheme5']['acc'],ablation_bad=a['failed_frames'],ablation_acc_over=a['steps_over_acceleration'],
        half_steps=half['frames'],half_bad=half['failed_frames'],removed=dedup['removed'],dedup_bad=dedup['failed_frames']))
    if key.startswith('MoveFlipParcelHandToHand_20261103_1045__raw_episode_000030'):
        print('030 peak joint acc ratios',np.round(accel[bad].max(0),4))
        print('030 peak times and speeds',t[e[:,:,0].max(1).argmax()],t[e[:,:,1].max(1).argmax()],np.max(abs(v[bad])/base.speed))
records.sort(key=lambda x:-x['bad'])
assert len(records)==65 and sum(r['bad'] for r in records)==598
for key in records[0]:
    if key=='file':continue
    vals=[r[key] for r in records]
    print(key,'positive',sum(x>0 for x in vals),'total',sum(vals),'max',max(vals))
print('residual',[(r['file'],r['bad'],r['dedup_bad']) for r in records if r['dedup_bad']])
print('worse',sum(r['dedup_bad']>r['bad'] for r in records))
for r in records[:2]:print(r)
with (root/'docs/Home65_diagnosis.csv').open('w',encoding='utf-8-sig',newline='') as f:
    writer=csv.writer(f)
    writer.writerow(['文件','控制步','失败步','失败段','附近有重复反馈后更新的失败段','最大位置误差 mm','最大姿态误差 °','仅位置超限','仅姿态超限','两项均超限','失败且达到加速度上限步','失败且当拍或过去50ms达到加速度上限步','失败且达到速度上限步','QP1失败次数','QP2失败次数','误差超限和QP2失败同拍数','方案五失败步','方案五加速度超限步','诊断去逐拍加速度约束失败步','诊断去约束后加速度超限步','半速总步','半速失败步','诊断跳过重复记录数','诊断跳过重复后失败步'])
    writer.writerows(r.values() for r in records)
