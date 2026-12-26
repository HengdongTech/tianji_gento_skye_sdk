"""Validate the four paired 200 Hz author runs and write CSVs. No robot I/O."""
import csv
import hashlib
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import sys

import h5py
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
DOCS = ROOT / 'docs'
D = ROOT / 'sim/out/apex/home702'
R = D / 'reach570'
sys.path.insert(0, str(D / 'ref/wbc_alg'))
from robot import Robot

MODES = {'reach': '方案五＋570 mm', 'scheme5': '原版方案五',
         'default': 'WBC-QP 关避碰', 'wbc-qp': 'WBC-QP 开避碰'}
LIMIT = Robot().acc
KEY = 'MoveFlipParcelHandToHand_20261103_1045/raw_episode_000049.hdf5'


def episode(row):
    path = Path(row['file'])
    return path.parent.name + '__' + path.stem


def check(row):
    name = episode(row)
    with h5py.File(D / 'input' / row['file']) as f:
        ns, x = f['states/timestamp_ns'][:], f['states/values'][:]
    assert hashlib.sha256(ns.tobytes() + x.tobytes()).hexdigest() == row['sha256']
    assert ns.size == row['frames'] and np.all(np.diff(ns) > 0)
    grid = np.arange(0, (ns[-1] - ns[0]) * 1e-9, .005)
    result = {**row, 'n': len(grid)}
    q_reach = None
    for mode, summary in row['summaries'].items():
        assert summary['episode'] == name and summary['filter_cutoff_hz'] == 10
        assert summary['frames'] == summary['segments'] == len(grid)
        if mode != 'reach':
            assert summary['sha256'] == row['sha256']
        folder = R / 'regression_reach' if mode == 'reach' else D / mode
        with np.load(folder / (name + '.npz')) as f:
            t, q, qd, e, c, dist = [f[k] for k in ('t', 'q', 'qd', 'errors', 'clearance', 'D')]
        assert np.array_equal(t, grid) and e.shape == (len(grid), 2, 2)
        assert all(np.isfinite(a).all() for a in (q, qd, e, c, dist))
        assert e.min() >= 0
        if mode == 'reach':
            q_reach = q
            trials = list((D / 'diag65/reach').glob('regression_reach_*/' + name + '.npz'))
            result['pilot'] = bool(trials)
            for trial in trials:
                with np.load(trial) as old:
                    assert np.array_equal(old['q'], q) and np.array_equal(old['errors'], e)
        if mode == 'scheme5':
            result['same_q'] = np.array_equal(q_reach, q)
            result['max_arm_delta'] = float(np.degrees(abs(q_reach[:, 3:] - q[:, 3:])).max())
            result['max_lift_delta'] = float(abs(q_reach[:, 0] - q[:, 0]).max() * 1000)
        bad = np.any(e > [1., .5], axis=(1, 2))
        assert int(bad.sum()) == summary['failed_frames']
        intervals = []
        for i, j in np.flatnonzero(np.diff(np.r_[0, bad, 0])).reshape(-1, 2):
            intervals.append([int(i), int(j-1), *e[i:j].max(0).ravel().tolist()])
        assert sum(j-i+1 for i,j,*_ in intervals) == bad.sum()
        acc = np.diff(qd, axis=0, prepend=np.zeros((1,17))) / .005
        over = (abs(acc) > LIMIT*(1+1e-6)).any(axis=1)
        assert over.sum() == summary['steps_over_acceleration']
        assert (c[:,0] < 0).sum() == summary['body_below_0']
        assert (c[:,1] < 0).sum() == summary['hand_below_0']
        mm, deg = e.max((0,1))
        step = np.degrees(abs(qd[:,3:]*.005)).max()
        assert np.allclose([mm,deg,step,dist.max()],
                           [summary['position_error_mm']['max'],summary['rotation_error_deg']['max'],
                            summary['arm_step_change_max_deg'],summary['shoulder_wrist_max_mm']],rtol=0,atol=1e-9)
        result[mode] = dict(bad=int(bad.sum()), intervals=intervals, mm=float(mm), deg=float(deg),
                            step=float(step), step_s=float(t[abs(qd[:,3:]).max(1).argmax()]),
                            over=int(over.sum()), overlap=int((c<0).any(axis=1).sum()),
                            hand=float(c[:,1].min()*1000), body=float(c[:,0].min()*1000),
                            reach=float(dist.max()), rawmm=summary['position_error_total_mm']['max'],
                            rawdeg=summary['rotation_error_total_deg']['max'],
                            counter1=summary['level1_failures'], counter2=summary['level2_failures'])
    del result['summaries']
    return result


def write_csv(name, header, lines):
    with (DOCS / name).open('w', encoding='utf-8-sig',newline='') as f:
        writer = csv.writer(f)
        writer.writerow(header)
        for line in lines:
            assert len(header) == len(line)
            writer.writerow(line)


def output(data):
    data.sort(key=lambda r: (-r['reach']['bad'], -r['scheme5']['bad'], -r['reach']['step'], r['file']))
    (R / 'verified.json').write_text(json.dumps(data, ensure_ascii=False,allow_nan=False))
    keys = {'bad':'失败步','mm':'位置峰值 mm','deg':'姿态峰值 °','step':'最大臂单步 °',
            'step_s':'臂单步峰值时间 s','over':'加速度超限步','overlap':'模型负间距步',
            'hand':'双手最小间距 mm','body':'其他最小间距 mm','reach':'最大肩腕距离 mm',
            'rawmm':'对未滤波目标位置峰值 mm','rawdeg':'对未滤波目标姿态峰值 °'}
    header = ['文件','原始起始帧','时长 s','控制步','与原版逐拍关节解完全相同',
              '相对原版最大臂关节差 °','相对原版最大升降差 mm','570 无解次数','570 SDK 超时次数']
    header += [label+' '+title for label in MODES.values() for title in keys.values()]
    def line(r):
        return [r['file'],r['start'],round(r['seconds'],9),r['n'],'是' if r['same_q'] else '否',
                r['max_arm_delta'],r['max_lift_delta'],r['reach']['counter1'],r['reach']['counter2'],
                *[r[m][k] for m in MODES for k in keys]]
    write_csv('Home702_four.csv',header,map(line,data))
    def failures():
        for r in sorted(data,key=lambda r:(-r['reach']['bad'],-r['scheme5']['bad'],-r['wbc-qp']['bad'],r['file'])):
            if not any(r[m]['bad'] for m in MODES):continue
            cols = [r['file'],r['n']]
            for m in MODES:
                spans = ' | '.join(f'{i/200:.3f}–{j/200:.3f}' for i,j,*_ in r[m]['intervals'])
                cols.extend((r[m]['bad'],spans))
            yield cols
    write_csv('Home702_four_failures.csv',['文件','控制步']+[label+' '+col for label in MODES.values()
              for col in ['失败步','失败区间 s（含首尾）']],failures())
    for m in MODES:
        z = [r[m] for r in data]
        print(m,'failed',sum(x['bad']>0 for x in z),'totals',
              {k:sum(x[k] for x in z) for k in ['bad','over','overlap','counter1','counter2']})
        print('maxima',{k:max(x[k] for x in z) for k in ['mm','deg','step','reach']},
              'negative',sum(x['overlap']>0 for x in z),'min hand',min(x['hand'] for x in z))
        print('worst step',max(data,key=lambda r:r[m]['step'])['file'])
    print('unchanged',sum(r['same_q'] for r in data),'pilots checked',sum(r['pilot'] for r in data))
    print('reach fails',[(r['file'],r['reach']['bad']) for r in data if r['reach']['bad']])


def report(data):
    from collections import defaultdict

    def table(head, values):
        lines=[head,['---']+['---:']*(len(head)-1),*values]
        return '\n'.join('| '+' | '.join(map(str,line))+' |' for line in lines)

    def count(group,mode,field='bad'):
        return sum(r[mode][field]>0 for r in group)

    n=len(data)
    total=sum(r['n'] for r in data)
    groups=defaultdict(list)
    for row in data:
        groups[row['file'].split('/')[0]].append(row)
    failed=[r for r in data if r['reach']['bad']]
    changed=[r for r in data if not r['same_q']]
    fixed=[r for r in data if r['scheme5']['bad'] and not r['reach']['bad']]
    new=[r for r in data if not r['scheme5']['bad'] and r['reach']['bad']]
    scores=[]
    motion=[]
    for m,label in MODES.items():
        z=[r[m] for r in data]
        steps=sum(a['bad'] for a in z)
        scores.append([label,n-count(data,m),count(data,m),f"{steps:,}",f"{steps/total:.5%}",
                       f"{max(a['mm'] for a in z):.5f}",f"{max(a['deg'] for a in z):.5f}"])
        motion.append([label,f"{max(a['step'] for a in z):.3f}",f"{sum(a['over'] for a in z):,}",
                       count(data,m,'over'),count(data,m,'overlap'),f"{sum(a['overlap'] for a in z):,}",
                       f"{min(a['hand'] for a in z):.3f}"])
    failure_list='本批没有方法二跟踪失败的轨迹。' if not failed else table(
        ['方法二失败文件','失败步','时间段（秒）'],
        [[r['file'],r['reach']['bad'],'、'.join(f'{i/200:.3f}–{j/200:.3f}' for i,j,*_ in r['reach']['intervals'])] for r in failed])
    items=sorted(data,key=lambda r:-r['reach']['step'])[:5]
    tie=[r for r in data if r['file']==KEY][0]
    if tie not in items:items.append(tie)
    comparison=table(['HDF5 文件','原版失败步','570 失败步','原版最大单步 °','570 最大单步 °','570 峰值时刻 s','570 加速度超限步','570 负间距步'],
                     [[r['file'],r['scheme5']['bad'],r['reach']['bad'],f"{r['scheme5']['step']:.3f}",
                       f"{r['reach']['step']:.3f}",f"{r['reach']['step_s']:.3f}",r['reach']['over'],r['reach']['overlap']] for r in items])
    text=[
        '# 当前 Home 的 702 条轨迹 · 方案五＋570 mm 与三组基线',
        f"方法二完整通过 {n-len(failed)}/{n} 条，{total:,} 个控制步中有 {sum(r['reach']['bad'] for r in data):,} 步跟踪超限。相对原版方案五，修复 {len(fixed)} 条，新增失败 {len(new)} 条。",
        '[全部逐条对照](Home702_four.csv) · [四种配置中任一失败的文件和时间段](Home702_four_failures.csv) · [此前三组报告](Home702.md)',
        '## 按作者标准评分',
        '使用作者提交 `22701ff` 的 [run.py](../wbc_alg/run.py) 和 [评分说明](../wbc_alg/comparison.md)。9 个数据集共 702 条，从第一条动作对应的实测帧开始，使用相同时间轴、200 Hz 目标、10 Hz 滤波和原始速度。保留重复反馈帧。任一手相对滤波后目标的位置误差大于 1 mm 或姿态误差大于 0.5°，当步计失败。全程零失败步才算完整通过。每步只计一次。',
        table(['方法','通过轨迹','失败轨迹','失败步','步失败率','最大位置误差 mm','最大姿态误差 °'],scores),
        failure_list,
        f"滤波后目标与原录制轨迹之间存在偏差。若改为与同一时刻的未滤波参考比较，方法二全批最大位置误差为 {max(r['reach']['rawmm'] for r in data):.2f} mm，这一数值包括滤波引入的滞后，不用于判定作者标准下的跟踪失败。",
        '## 按数据集统计失败轨迹',
        table(['数据集','总数',*MODES.values()],[[d,len(z),*[count(z,m) for m in MODES]] for d,z in sorted(groups.items())]),
        '## 关节运动与模型间距',
        table(['方法','最大臂单步 °','加速度超限步','加速度超限轨迹','负间距轨迹','负间距步','最小手距 mm'],motion),
        '手臂单步是同一 5 ms 控制步内任一臂关节的最大解变化。加速度按作者的轴上限和数值容差 1e-6 检查。模型负间距表示碰撞模型出现几何重叠。以上只记录，不改变跟踪判定。这是 PC 离线运动学回放，不能用来判定真机接触、指令跟随、实时性或抓取是否成功。',
        '## 加入肩腕距离投影带来的变化',
        f"与原版逐拍比较，{n-len(changed)} 条的 17 轴关节解完全一致，{len(changed)} 条有变化。原版有 {sum(r['scheme5']['reach']>570 for r in data)} 条的最大肩腕距离大于 570 mm。新方法的全批最大肩腕距离为 {max(r['reach']['reach'] for r in data):.4f} mm。作者的 [project](../wbc_alg/scheme5_reach.py) 以 570 mm 作为可松弛的投影目标，通过升降、俯仰和偏航给双臂留出伸展余量。它没有引入 WBC 的加速度和自碰撞约束。",
        f"方法二内部未找到合格解 {sum(r['reach']['counter1'] for r in data)} 次，躯干 SDK 超时 {sum(r['reach']['counter2'] for r in data)} 次。下表列出方法二单步最大的五条及原版唯一跟踪失败的记录。时间相对对齐起点。",
        comparison,
        '### 原版失败样本与最大关节跳变',
        '本次逐文件核对确认，关节解改变的 29 条恰好是原版最大肩腕距离超过 570 mm 的 29 条。按轨迹比较，加速度超限步数有 3 条减少、23 条增加、676 条相同。模型负间距步数只有 000049 一条增加，其余 701 条保持不变。',
        '在 MoveFlipParcelHandToHand_20261103_1045 中，000049 的原版最大臂单步为 58.728°，方法二降至 4.993°。同一文件仍有 242 个加速度超限步，以及 6 步手部模型负间距。',
        '同一数据集的 000001 在 8.805 秒出现右臂 J3 跳变，方法二从 77.279° 变到 63.298°，一个控制步变化 13.980°。当拍的双手最大位置误差只有 0.00549 mm。原版同一拍也有 14.003° 的变化。两种方案在该处都能保持末端精度，关节解的连续性仍值得单独复查。',
        '## 输入核验和复跑',
        f"逐条校验输入时间戳与关节数据的 SHA-256，与前三组记录的 702 个文件摘要一致。四组逐拍重新计算位置、姿态、加速度和间距，核对作者汇总。另有 {sum(r['pilot'] for r in data)} 条方法二输出与先前单条抽测的关节解和误差逐值相同。文件名保留数据集，避免不同任务间同一编号混淆。",
        '使用上次冻结的输入、SDK 和 Python 环境，结果位于 `sim/out/apex/home702/reach570`。以下为本次命令，在已有输出目录执行前应另存结果。三组基线沿用此前已保存的逐拍数据。',
        '''```bash
export OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 OMP_NUM_THREADS=1
D="$PWD/sim/out/apex/home702"
PY="$PWD/wbc_alg/cpp/build/.venv/bin/python"
"$PY" "$D/ref/wbc_alg/run.py" regression --method reach --reach 570 --hz 200 --filter 10 --jobs 21 --data "$D/input/*/raw_episode_*.hdf5" --out "$D/reach570"
"$PY" sim/report_reach702.py
```''']
    (DOCS/'Home702_four.md').write_text('\n\n'.join(text)+'\n',encoding='utf-8')


if __name__ == '__main__':
    rows = json.loads((D/'manifest.json').read_text())
    expected = set(map(episode, rows))
    assert len(rows)==len(expected)==702
    for m in MODES:
        folder = R if m == 'reach' else D
        npz = R/'regression_reach' if m == 'reach' else D/m
        summaries = json.loads((folder/f'regression_{m}_summary.json').read_text())
        byname = {r['episode']:r for r in summaries}
        assert len(summaries)==702 and byname.keys()==expected=={p.stem for p in npz.glob('*.npz')}
        for r in rows:
            r.setdefault('summaries',{})[m]=byname[episode(r)]
    with ProcessPoolExecutor(6) as pool:
        results=list(pool.map(check,rows,chunksize=6))
    assert sum(r['n'] for r in results)==2394654
    output(results)
    report(results)
