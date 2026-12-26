"""Score only the online logs. Raw IK, sent commands and received feedback are different signals."""
from pathlib import Path
import argparse

import numpy as np
from prepare_reach570 import Robot, errors


def score(label, err):
    over = np.any(err > [1., .5], axis=(1, 2)).sum()
    mm, deg = err.max(axis=(0, 1))
    print(f'{label}，最大 {mm:.3f} mm / {deg:.3f}°，超过 1 mm 或 0.5° 共 {over}/{len(err)} 步')


def report(folder):
    info = (folder/'result.txt').read_text()
    for filename in ('sent.csv', 'ik.csv'):
        with (folder/filename).open() as f:
            if not f.readline() or not f.readline():
                print('本次未进入正式回放。')
                return
    rows = np.loadtxt(folder/'sent.csv', delimiter=',', skiprows=1, ndmin=2)
    frames = np.loadtxt(folder/'ik.csv', delimiter=',', skiprows=1, ndmin=2)
    if (rows.shape[1] not in (43, 44) or frames.shape[1] != 71 or not np.isfinite(frames).all()
            or not np.isfinite(rows).all() or np.any(frames[:, 0] != np.arange(len(frames)))):
        raise ValueError('incomplete or malformed online log')
    model = Robot()
    target = frames[:, 39:].reshape(-1, 2, 4, 4)
    raw = errors(model, frames[:, 5:22], target)
    score('在线原解对滤波目标', raw)
    active = np.flatnonzero(rows[:, 3] == 2)
    if not len(active):
        print('没有正式段指令。')
        return
    play = rows[active]
    if rows.shape[1] == 44 and ' speed=1 ' in info:
        # The path index travels through the same causal filters as the command.
        # Compare both on the source clock and at matching progress along the path.
        path = play[:, 43]
        if np.any(np.diff(path) < -1e-7):
            raise ValueError('nonmonotonic path index')
        for label, axis in [('按输入时刻，包含平滑和局部限速延迟',play[:,2]), ('按下发路径进度对齐',path)]:
            points = np.arange(len(frames))
            points = points[points <= axis[-1]+1e-7]
            if len(points):
                cmd = np.column_stack([np.interp(points,axis,row) for row in play[:,5:22].T])
                score('下发指令对滤波目标（'+label+'）',errors(model,cmd,target[:len(points)]))
        print(f'目标进度与下发进度最大差 {(play[:,2]-path).max()*.020*1000:.1f} ms，按录制时间轴计算')
    else:
        at = np.searchsorted(play[:, 2], np.arange(len(frames)))
        at = at[at+33 < len(play)]
        if len(at):
            assert np.array_equal(play[at, 2], np.arange(len(at)))
            err = errors(model, play[at+33, 5:22], target[:len(at)])
            score('下发指令对滤波目标（按平滑延迟 33 拍对齐）', err)
    if 'mode=--verify' not in info:
        print(f'计算耗时 P99 {np.percentile(frames[:, 2],99):.3f} ms，'
              f'正式段间隔 P99 {np.percentile(play[:, 1],99):.3f} ms，最大 {play[:,1].max():.3f} ms')
    if 'mode=--execute' not in info:
        print('本次使用模拟接口。')
        return
    idx = np.flatnonzero((rows[:-1, 3] == 2) & (np.diff(rows[:, 4]) > 0))
    if not len(idx):
        print('没有可比较的正式段反馈。')
        return
    issued = rows[idx, 5:22]
    measured = rows[idx+1, 22:39]
    delta = abs(issued-measured)
    print(f'实测相对前一条指令，最大升降差 {delta[:,0].max()*1000:.3f} mm，最大关节角差 '
          f'{np.degrees(delta[:,1:].max()):.3f}°')
    wanted = np.array([model.kinematics(q)[0] for q in issued])
    err = errors(model, measured, wanted).max(axis=1)
    print('实际 TCP 反馈与前一条指令之差，包含通信和伺服延迟。')
    for pct in (50, 95, 100):
        mm, deg = np.percentile(err,pct,axis=0)
        print(f'P{pct}  {mm:.3f} mm / {deg:.3f}°')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder',type=Path)
    report(parser.parse_args().folder)
