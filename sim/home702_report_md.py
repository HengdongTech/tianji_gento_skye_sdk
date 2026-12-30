"""Produce the paired Home results report from verified author outputs."""
from collections import Counter, defaultdict
from pathlib import Path
import json
import sys

root=Path(__file__).resolve().parents[1]
DOCS=root/'docs'
out=root/'sim/out/apex/home702'
preview='--partial' in sys.argv
rows=json.loads((out/('preview.json' if preview else 'paired.json')).read_text())
if not preview:
    assert len(rows)==702
methods=['wbc-qp','scheme5','default']
labels=['WBC-QP 开避碰','方案五','WBC-QP 默认关避碰']
total=sum(r['n'] for r in rows)
groups=defaultdict(list)
for r in rows:
    ds,file=r['file'].split('/')
    r['id']=file[12:18]
    groups[ds].append(r)
def count(items,m,key='bad'):
    return sum(r[m][key]>0 for r in items)
def summed(items,m,key='bad'):
    return sum(r[m][key] for r in items)
def ids(items,m):
    return '、'.join(sorted(r['id'] for r in items if r[m]['bad'])) or '无'
def percent(n,d):
    return f'{100*n/d:.4f}%'
def text_table(headers,values):
    return '\n'.join(['| '+' | '.join(headers)+' |','|:--|'+'--:|'*(len(headers)-1)]+['| '+' | '.join(map(str,row))+' |' for row in values])
def cross(m,n):
    return [sum((r[m]['bad']>0)==p and (r[n]['bad']>0)==q for r in rows) for p,q in [(1,1),(1,0),(0,1),(0,0)]]
a,b,c=methods
stats=[]
more=[]
for m,label in zip(methods,labels):
    stats.append([label,len(rows)-count(rows,m),count(rows,m),f'{summed(rows,m):,}',percent(summed(rows,m),total),
          f"{max(r[m]['mm'] for r in rows):.3f}",f"{max(r[m]['deg'] for r in rows):.3f}"])
    more.append([label,f"{max(r[m]['step'] for r in rows):.3f}",f"{summed(rows,m,'acc'):,}",count(rows,m,'acc'),
                 count(rows,m,'overlap'),count(rows,m,'handOverlap'),count(rows,m,'bodyOverlap'),f"{min(r[m]['hand'] for r in rows):.3f}",f"{min(r[m]['body'] for r in rows):.3f}"])
title=f'# 当前 Home 的 {len(rows)} 条轨迹对照'
lines=[title,
       f'同一批 {len(rows)} 条记录，{len(groups)} 个数据集，每种方法 {total:,} 个控制步。开避碰 WBC-QP 有 {count(rows,a)} 条出现跟踪超限，方案五有 {count(rows,b)} 条，默认关避碰 WBC-QP 有 {count(rows,c)} 条。',
       '[失败清单及时间](Home702_failures.csv) · [逐条结果](Home702_results.csv) · [分段及左右手峰值](Home702_intervals.csv) · [Home 筛选依据](IK_Home_MuJoCo.md)',
       '## 按作者标准统计',
       '使用作者提交 `22701ff` 的 [run.py](../wbc_alg/run.py) 和 [comparison.md](../wbc_alg/comparison.md)。以 200 Hz 将每条轨迹重采样，统一 10 Hz 输入滤波。任一手相对滤波后目标的位置误差大于 1 mm 或旋转误差大于 0.5°，该步失败。同一步只计一次。出现任何失败步，该轨迹就不算完整通过。角度、位置峰值分别取全批最大值。步失败率分母为每种方法的全部控制步。原始数据从首条动作对应的实测帧开始，保留到文件末尾。',
       text_table(['方法','完整通过','失败轨迹','失败步','步失败率','最大位置误差 mm','最大姿态误差 °'],stats),
       '各轨迹只在同一时间网格上对比。方案五使用原版 `scheme5`，没有 570 mm 长度扩展。WBC-QP 开避碰与上一轮 000049 配置一致，默认关避碰对应作者不传 `--collision` 的回归测试。仅做运动学仿真，未接入真机，未模拟驱动延迟、负载及物体接触。',
       '## 同一条轨迹的通过情况',
       text_table(['对比 A / B','都失败','只 A 失败','只 B 失败','都通过'],
           [['开避碰 / 方案五',*cross(a,b)],['关避碰 / 方案五',*cross(c,b)],['开避碰 / 关避碰',*cross(a,c)]]),
       '下表中的失败数按文件计。不同数据集可以有相同的录制编号。',
       text_table(['数据集','总数','开避碰失败','方案五失败','关避碰失败','开避碰失败步'],[
           [ds,len(g),*[count(g,m) for m in methods],f'{summed(g,a):,}'] for ds,g in sorted(groups.items())]),
       '## 对照解读',
       f"在开避碰失败的 {count(rows,a)} 条中，{cross(a,c)[1]} 条在默认关避碰时通过。该子集里有 {sum(r[a]['bad']>0 and not r[c]['bad'] and r[c]['overlap']>0 for r in rows)} 条在关避碰时出现模型负间距。两种配置仅切换自碰撞约束。此处按整条轨迹统计，不能据此断言每个超限步都源自碰撞。",
       f"开避碰 WBC-QP 跟踪失败的记录中，{sum(r[a]['bad'] and r[b]['overlap']>0 for r in rows)} 条在方案五下出现模型负间距。开避碰后出现跟踪超限、同时方案五和关避碰均能通过的有 {sum(bool(r[a]['bad'] and not r[c]['bad'] and not r[b]['bad']) for r in rows)} 条。",
       '### 重点复查样本',
       text_table(['文件','开避碰失败步','方案五失败步','默认失败步','开避碰负间距步','方案五负间距步','默认负间距步'],
                  [[r['file'],*[r[m]['bad'] for m in methods],*[r[m]['overlap'] for m in methods]] for r in sorted(rows,key=lambda r:r['file']) if r['file'] in [
                      'MoveFlipParcelHandToHand_20261103_1045/raw_episode_000048.hdf5',
                      'MoveFlipParcelHandToHand_20261103_1045/raw_episode_000049.hdf5',
                      'MoveFlipParcelHandToHand_20261103_1045/raw_episode_000051.hdf5',
                      'MoveParcelNew_20261027_2100/raw_episode_000071.hdf5',
                      'FlipMoveLeft_20261029_1520/raw_episode_000005.hdf5']]),
       '000049 在三个配置下的逐步超限标记均与上次单条实验一致。000051 另用作者的命令行入口逐一独立复跑，三种配置的时间、关节解、跟踪误差和模型间距均与批量结果完全一致。',
       '另以 [作者 README](../wbc_alg/README.md) 中的 FlipMoveLeft_20261029_1520 第 5 条做独立对照。若从原始文件第 0 帧回放，在 4,210 步中开避碰超限 101 步，关避碰超限 1 步，与作者的预期结果一致。本轮从 Home 对应的第 498 帧开始，共 3,205 步，分别超限 104 步和 2 步。完整文件对照未计入 702 条汇总。',
       '## 开避碰后失败步数最多的轨迹',
       text_table(['原始 HDF5','步数','开避碰失败步','方案五失败步','关避碰失败步','开避碰峰值 mm / °','制动步'],[
           [r['file'],r['n'],*[r[m]['bad'] for m in methods],f"{r[a]['mm']:.2f} / {r[a]['deg']:.2f}",r[a]['stop']]
           for r in sorted(rows,key=lambda x:-x[a]['bad'])[:10] if r[a]['bad']]),
       '## 关节运动和模型间距',
       text_table(['方法','最大臂单步 °','超加速度步','超加速度轨迹','负间距轨迹','双手负间距轨迹','其他负间距轨迹','最小手距 mm','最小其他间距 mm'],more),
       '双手间距和其他部件间距取作者碰撞模型中配对几何体间的最小值。负值说明模型有重叠，不能据此判定真机实际接触。两类负间距可能出现在同一条轨迹。单步、加速度、间距及制动只作记录，均不改变跟踪失败判定。',
       text_table(['方法','仅位置失败步','仅姿态失败步','两项都失败步','一级 QP 失败次数','二级 QP 失败次数','保护制动步'],[
           [label,*[summed(rows,m,key) for key in ['onlyPos','onlyRot','both']],*([summed(rows,m,key) for key in ['qp1','qp2','stop']] if m!=b else ['—']*3)] for m,label in zip(methods,labels)]),
       f"方案五内部未找到合格解 {summed(rows,b,'qp1'):,} 次，SDK 躯干求解超时 {summed(rows,b,'qp2'):,} 次。作者按实际误差判断失败，因此内部求解计数与失败步数可以不同。",
       '## 失败编号全表',
       '每组编号对应本数据集的 raw_episode 文件。以失败清单中的完整文件名为准。时间以本次动作起点为零，区间包含首末两步。']
for ds,g in sorted(groups.items()):
    lines += ['### '+ds,'\n'.join(f'- **{label}（{count(g,m)} 条）**　{ids(g,m)}' for m,label in zip(methods,labels))]
lines+=['## 复核方式',
        '本轮使用 MuJoCo 4.2.0、DAQP 0.12.1、NumPy 2.5.5 及 SciPy 1.18.1。运行时冻结作者源码、输入清单及逐条 SHA-256。审核脚本逐条检查时间网格和参考文件摘要，并从 NPZ 的左右手位置与角度误差重新计算每个失败步及连续区间。结果与作者的 failed_frames 逐条核对。原始记录的采样率不等于 200 Hz，因此这里的失败步数不可直接与旧版 76 帧 IK 无解记录相减。',
        '本机输出目录为 `sim/out/apex/home702`，原测试时 `ref` 为原版代码和模型，当前本地副本的模型已更新为 V2。下方历史复现命令仅在独立的旧版工作区执行，避免覆盖 V2 模型或混用缓存。本次测试的 `manifest.json` 列明源文件、裁剪起点和摘要。完整的作者 NPZ 和 JSON 分别位于 `scheme5`、`wbc-qp`、`default`。可在已准备好的工作区用下面的命令重建清单或复核结果。运行脚本会复用已完成的逐条结果。',
        '''```bash
PY="$PWD/wbc_alg/cpp/build/.venv/bin/python"
D="$PWD/sim/out/apex/home702"
DATA="${DATA:?请先设置 DATA 指向本地 record_data 目录}"
mkdir -p "$D"/{ref,input,scheme5,wbc-qp}
git archive 22701ff wbc_alg scripts/tcp_ik SDK/00040701/PYTHON_SDK 控制器/00040701/cfg_default_040701 | tar -xf - -C "$D/ref"
"$PY" sim/run_home702.py "$DATA"
"$PY" sim/home702_default.py
"$PY" sim/report_home702.py
"$PY" sim/home702_report_md.py
"$PY" "$D/ref/wbc_alg/run.py" compare --out "$D"
```''']
dest=out/'preview.md' if preview else DOCS/'Home702.md'
dest.write_text('\n\n'.join(lines)+'\n')
