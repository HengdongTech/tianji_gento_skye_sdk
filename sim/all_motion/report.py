"""Generate the concise Chinese handoff from the checked episode table."""
import csv
import json
from collections import Counter
from statistics import median
import numpy as np
from summarize import NEW, OLD, ALL, DOC, OUT, METHODS, historical

DATA=json.loads((OUT/'results.json').read_text())
pairs=DATA['pairs']
totals=DATA['totals']
index={(t['cohort'],t['dataset'],t['method']):t for t in totals}
groups={c:[(r,p) for r,p in pairs if c==ALL or p['cohort']==c] for c in (NEW,OLD,ALL)}
label={NEW:'新增 1,752',OLD:'原 702',ALL:'全量 2,454'}
notes=[]
add=notes.append


def count(row,field):
    return sum(bool(r[field]) for r in row)


def pct(n,total,precision=2):
    return f'{n/total*100:.{precision}f}%'


def table(header,rows):
    add('| '+' | '.join(header)+' |')
    add('|---|'+'---:|'*(len(header)-1))
    for row in rows:
        add('| '+' | '.join(map(str,row))+' |')
    add('')


def calc(group,m):
    return index[group,'*',m]


def compare(group):
    fixed=lost=both=0
    for r,p in groups[group]:
        a,b=r['v5']['failed_steps'],r['r570']['failed_steps']
        fixed+=bool(a and not b)
        lost+=bool(b and not a)
        both+=bool(a and b)
    return fixed,lost,both


def report():
    add('# Gento 三方案 MuJoCo 全量回归')
    add('')
    add('[交互筛选](index.html) · [逐条评分](episodes.csv) · [超限时间段](intervals.csv) · [方案二模拟下发](publisher.csv) · [各数据集统计](summary.csv)')
    add('')
    add('[方案二真机总报告](../Gento_Reach570_方案二移植与Orin验证_20261226.md) · [842 条失败输入](../../work/orin_wbc/mujoco2454_failures/README.md) · [6 条共同超限样本](../../work/orin_wbc/mujoco2454_failures/all_three.zip)')
    add('')
    add('40 个数据集共 2,454 个文件。先按首条动作时间对齐反馈，保留对应帧及以后的观测。本次补测 1,752 条，涉及 34 个数据集，其中 3 个也含原批次录制。补测共 9,788,535 步。合并原 702 条后，每种方法共 12,183,189 步。')
    add('')
    add('## 先按录制起点看旧 Home 和新 Home')
    add('')
    add('旧 Home 的升降中位数为 540 mm，左 / 右 J1 为 −66.42° / +66.39°，左 / 右 J3 为 +64.92° / −64.84°。新 Home 升降约高 120 mm，左 / 右 J1 变为 +89.83° / −89.87°，左 / 右 J3 变为 −67.49° / +67.69°。首动作对应的实测升降与四个关节方向在全部录制上一致。两组任务及录制条件不同，不能单独归因于 Home。')
    add('')
    group_dir=DOC.parents[1]/'work/orin_wbc/mujoco2454_failures/by_home'
    with (group_dir/'summary.csv').open(encoding='utf-8-sig') as stream:
        homes=list(csv.DictReader(stream))
    assert sum(int(r['recordings']) for r in homes)==len(pairs)
    table(['录制起点','总数','方案一超限','原五超限','方案二原解超限','任一原解超限','模拟中断','两类重叠','去重失败数','入包比例'],
          [['旧 Home' if r['home']=='old' else '新 Home',r['recordings'],r['qp_failed'],r['v5_failed'],
            r['r570_failed'],r['raw_failed'],r['publish_interrupted'],r['both'],r['failed_unique'],r['failed_pct']+'%'] for r in homes])
    add('失败样本取原解跟踪超限与模拟中断的并集。新 Home 的 708 条方案二原解均达标，模拟下发仍有 160 条中断，其中 113 条为限速积压。旧 Home 的 357 条中断中，有 179 条触发速度或加速度限制，148 条逆解不可用。三种原解共同超限的 6 条均为旧 Home。')
    add('')
    add('**批次和起点分开统计。** 下文“原 702”是严格匹配新 Home 的子集。“新增 1,752”含旧 Home 1,746 条，以及新 Home 起点偏移 6 条，其中 5 条进入失败集。故新 Home 失败数为 316 + 5，旧 Home 为 526 − 5。')
    add('')
    add('[旧 Home 下载](../../work/orin_wbc/mujoco2454_failures/by_home/old_home/README.md) · [新 Home 下载](../../work/orin_wbc/mujoco2454_failures/by_home/new_home/README.md) · [六条起点偏移](../../work/orin_wbc/mujoco2454_failures/by_home/new_home_offsets.csv) · [全部 17 轴起点](home_points.csv)')
    add('')
    fixed,lost,both=compare(NEW)
    qp=calc(NEW,'qp')
    add(f'**新增批次**中，方案二相对原方案五修复 {fixed} 条，另有 {lost} 条从达标变为超限，{both} 条两者都超限。方案一有 {qp["failed_episodes"]} 条跟踪超限，{qp["overlap_episodes"]} 条模型负间距，{qp["acc_episodes"]} 条加速度超限。')
    add('')
    add('## 1. 双手末端跟踪')
    add('')
    add('三套求解器均用 200 Hz 录制时间网格、10 Hz 输入滤波与同一 MuJoCo 模型。任一手对滤波目标的误差大于 1 mm 或 0.5°，该步计一次超限。整条轨迹所有步都在阈值内才算达标。步超限率按总步数加权。')
    add('')
    rows=[]
    for group in groups:
        for m in METHODS:
            t=calc(group,m)
            rows.append([label[group],METHODS[m],t['passed'],t['failed_episodes'],pct(t['passed'],t['episodes']),
                         f"{t['failed_steps']:,}",pct(t['failed_steps'],t['steps'],4),
                         f"{t['max_mm']:.4f}",f"{t['max_deg']:.4f}"])
    table(['批次','方法','达标','超限','达标率','超限步','步超限率','峰值 mm','峰值 °'],rows)
    add('### 为什么方案一全程达标条数较少，累计超限步却最少')
    add('')
    add('一次短暂的误差峰值和持续数秒的偏差都会使整条轨迹不达标。以下只看新增批次中各方法发生过超限的轨迹。累计超限时长由超限步数乘以 5 ms 得出，可以包含几个分开的时段。')
    add('')
    duration=[]
    for m in METHODS:
        bad=[r[m]['failed_steps'] for r,p in groups[NEW] if r[m]['failed_steps']]
        duration.append([METHODS[m],len(bad),f"{median(bad)*.005:.3f}",sum(k<=10 for k in bad),sum(k>=200 for k in bad)])
    table(['方法','超限轨迹','累计超限时长中位数 s','累计不超过 50 ms','累计至少 1 s'],duration)
    recovered=sum(not r['qp']['failed_steps'] and r['r570']['failed_steps']>0 for r,p in groups[NEW])
    other=sum(not r['r570']['failed_steps'] and r['qp']['failed_steps']>0 for r,p in groups[NEW])
    full_recovered=sum(not r['qp']['failed_steps'] and r['r570']['failed_steps']>0 for r,p in pairs)
    full_other=sum(not r['r570']['failed_steps'] and r['qp']['failed_steps']>0 for r,p in pairs)
    add(f'在新增的 1,752 条中，方案二原解超限而方案一达标的有 {recovered} 条，方案一超限而方案二达标的有 {other} 条。全量 2,454 条的对应数字为 {full_recovered} 条和 {full_other} 条。下面列出三种方法都超限的全部文件。表内数值为累计超限步数。')
    add('')
    common=[[p['file']]+[r[m]['failed_steps'] for m in METHODS] for r,p in pairs if all(r[m]['failed_steps'] for m in METHODS)]
    table(['共同超限文件','方案一','原方案五','方案二原解'],common)
    add('## 2. 加速度和模型间距')
    add('')
    add('对原始求解器输出逐步检查。负间距表示模型几何重叠。加速度按 17 轴速度差除以 5 ms，初始速度为零，沿用作者的各轴上限和 1e−6 相对容差。同一条可能同时存在多种问题。')
    add('')
    rows=[]
    for group in (NEW,ALL):
        for m in METHODS:
            t=calc(group,m)
            rows.append([label[group],METHODS[m],t['overlap_episodes'],f"{t['overlap_steps']:,}",
                         t['acc_episodes'],f"{t['acc_steps']:,}",f"{t['max_arm_step_deg']:.3f}",t['all_three_clear']])
    table(['批次','方法','负间距轨迹','负间距步','加速度超限轨迹','加速度超限步','最大臂单步 °','三项均达标'],rows)
    add('方案一在双层 QP 中处理自碰撞和加速度约束。原方案五和方案二的原始逆解没有同样的约束。方案二的 570 mm 投影会调整躯干，为双臂留出伸展余量，实际下发前还会修正间距、限速和平滑。')
    add('')
    q=calc(ALL,'qp')
    add(f"全量方案一记录了 {q['level1_or_ik']:,} 次一级求解失败、{q['level2_or_timeout']:,} 次二级回退、{q['stop']:,} 次制动计数与 {q['relaxed']:,} 次加速度约束调整。二级回退保留一级解，计数不直接等同于跟踪超限步数。")
    add('')
    add('## 3. 新版方案二的一倍速模拟下发')
    add('')
    add('采用本机 2026-12-26 21:59 的在线版代码。使用逐条录制的起点，按 5 ms 更新目标和滤波，每 20 ms 单独求一次 IK，再以 200 Hz 插值，应用 31 / 57 拍平滑、局部限速、间距修正及刹停检查。求解结果通过离线适配器逐帧交给原控制循环，遇到首次逆解失败或超时即停止传递。')
    add('')
    add('**完成**要求控制循环返回 completed 并接收全部 50 Hz 关键帧。**进度对齐**使用与指令一起平滑的路径进度对齐目标，去除主要时间偏差后再测路径形状误差。下表的误差只统计完成轨迹中进度可对齐的点。全程达标还要求所有关键帧都能对齐。')
    add('')
    rows=[]
    for c,items in groups.items():
        ok=[p for r,p in items if p['ok']]
        assert all(p['accepted']==p['requested'] for p in ok)
        rows.append([label[c],len(ok),len(items)-len(ok),pct(len(ok),len(items)),
                     sum(p['over']==0 and p['matched']==p['requested'] for p in ok),pct(sum(p['over'] for p in ok),sum(p['matched'] for p in ok)),
                     f"{max(p['max_mm'] for p in ok):.2f}",f"{max(p['max_deg'] for p in ok):.2f}"])
    table(['批次','完成','中断','完成率','对齐后全程达标','对齐后超限步占比','峰值 mm','峰值 °'],rows)
    reasons={'IK failure':'逆解未找到可用解','SDK timeout':'躯干 SDK 超时','speed or acceleration limit':'速度或加速度限制',
             'unsafe stopping path':'制动路径检查未通过','planned self-clearance too small':'指令模型间距不足',
             'no arm clearance direction':'手臂无可用间距修正方向','full-speed interpolation backlog':'局部限速后插值积压','position or coupled wrist limit':'关节位置或腕部耦合限制',
             'raw IK outside tolerance':'原始逆解超限','excessive clearance correction':'间距修正量过大',
             'return to the recording Home before starting':'接近起点偏差过大','filter did not settle':'滤波未收敛'}
    counts={c:Counter(p['reason'] for r,p in items if not p['ok']) for c,items in groups.items()}
    table(['退出原因','新增','原 702','全量'],
          [[reasons.get(k,k)]+[counts[c][k] for c in groups] for k,n in counts[ALL].most_common()])
    matched=[p for r,p in pairs if p['ok']]
    clean=[p for p in matched if p['matched']==p['requested'] and not p['over']]
    examples=[]
    for p in clean:
        path=OUT/'targets'/(p['file'].replace('/','__').removesuffix('.hdf5')+'.npz')
        with np.load(path) as data:
            xyz=data['goal'][:,:,:3,3]
        excursion=np.linalg.norm(xyz-xyz[0],axis=-1).max()*1000
        examples.append([p['file'],f'{excursion:.3f}',f"{p['max_mm']:.3f}",f"{p['max_deg']:.3f}"])
    add('下列文件在一倍速模拟中完成，且路径进度对齐后所有关键帧都达标。其中两条的滤波目标几乎静止，不能据此判断复杂动作的执行精度。')
    add('')
    table(['全程达标文件','任一手相对起点最大位移 mm','峰值 mm','峰值 °'],examples)
    partial=[p for p in matched if p['matched']<p['requested']]
    add(f"控制器按末端关节指令是否收敛判断收尾。完成组中有 {len(partial)} 条的平滑路径进度未覆盖末尾全部索引，共 {sum(p['requested']-p['matched'] for p in partial)} 个关键帧无法对齐，未做外推。")
    add('')
    add(f"完成组的最大路径进度滞后为 {max(p['max_path_delay_ms'] for p in matched):.1f} ms。按同一输入时刻直接对比，完成组峰值为 {max(p['input_max_mm'] for p in matched):.2f} mm / {max(p['input_max_deg'] for p in matched):.2f}°。退出组仅保存已执行前缀的评分，未覆盖的后续动作不参与精度统计。")
    add('')
    add('这是对一倍速算法的离线扩展测试。本次没有修改真机入口。50 Hz 取从 0 开始、每隔四个控制步的关键帧，尾部最多余 15 ms。模拟反馈直接跟随上一次指令，未加入实时调度、ROS 通信、执行器滞后、外部接触和负载。完成模拟下发与全程精度达标是两个独立指标。')
    add('')
    add('**输入长度单独核对**　批处理启动后，工作区在线入口更新了允许的文件和时长检查，滤波、IK 和下发算法保持不变。新版要求最后一个 5 ms 目标恰好落在 20 ms 关键帧上。下表只检查这一条件，不代表入口允许任意文件。另有尾帧的录制只纳入上方离线网格对照，余下的 5–15 ms 没有外推。三方案原解评分保留所有 5 ms 目标。')
    add('')
    exact=[]
    for c,items in groups.items():
        aligned=[p for r,p in items if p['remaining_grid_steps']==0]
        done=sum(p['ok'] for p in aligned)
        exact.append([label[c],len(aligned),done,pct(done,len(aligned)),len(items)-len(aligned)])
    table(['批次','末帧与 50 Hz 对齐','其中完成','完成率','存在尾帧'],exact)
    add('')
    add('## 4. 新增数据集与典型失败')
    add('')
    table(['新增数据集','条数','方案一超限','原五超限','方案二原解超限','方案二模拟中断'],[
        [ds,index[NEW,ds,'qp']['episodes']]+[index[NEW,ds,m]['failed_episodes'] for m in METHODS]+
        [sum(p['dataset']==ds and not p['ok'] for _,p in groups[NEW])]
        for ds in sorted({p['dataset'] for _,p in groups[NEW]})])
    rows=[]
    for m in METHODS:
        worst=sorted([r[m] for r,p in groups[NEW] if r[m]['failed_steps']],key=lambda x:-x['failed_steps'])[:3]
        for item in worst:
            rows.append([METHODS[m],item['file'],f"{item['first_s']:.3f}",item['failed_steps'],
                         f"{item['max_mm']:.2f}",f"{item['max_deg']:.2f}"])
    table(['超限步最多的样例','相对文件名','首次超限 s','超限步','最大 mm','最大 °'],rows)
    add('## 5. 复核说明')
    add('')
    old=historical()
    changes=[(r['qp'],old[p['file']]['wbc-qp']) for r,p in groups[OLD]]
    add(f"方案一使用 C++ Solver，全部 2,454 条重算。原 702 条中，和先前 Python 对照相比，有 {sum(bool(x['failed_steps'])!=bool(y['bad']) for x,y in changes)} 条的整条达标判断变化，{sum(x['failed_steps']!=y['bad'] for x,y in changes)} 条的超限步数变化。原方案五及方案二原解沿用相同 SDK 和作者 22701ff 的 Scheme5，原 702 条复用已校验的关节解，重新计算末端误差和间距，并复核每条轨迹的加速度与超限步数。新增 1,752 条均重新求解。方案二 1× 的 50 Hz 逆解和模拟下发全部重新运行。")
    add('')
    add('离线回归使用 MuJoCo 4.2.0 运动学及几何距离计算。按录制姿态做正解，目标位置线性插值，旋转球面插值。跟踪结果针对 10 Hz 滤波目标，另存相对于未滤波参考的误差。未连接真机。')
    add('')
    add('复核抽样中，OpenSmall_20260827_1620 第 0 条的 C++ 与 Python WBC 都有 87 个超限步，索引一致。opensmall_20260905_1415 第 55 条的原五与方案二各自和原版程序逐关节一致，分别有 581 和 0 个超限步。另以两份 Flip71 原版模拟日志校对下发层评分，这两份日志不计入 2,454 条。')
    add('')
    add('[脚本及字段定义](../../sim/all_motion/README.md) · [原 702 条四组对照](../Home702_four.md) · [原始数据筛选表](../IK_Home_screen.csv)')
    (DOC/'README.md').write_text('\n'.join(notes)+'\n')


if __name__=='__main__':
    report()
