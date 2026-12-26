"""Read a finished reach570 trial. Feedback is sampled before sending each new command."""
import argparse
from pathlib import Path

import numpy as np
from prepare_reach570 import Robot, errors, FILES


def score(label, err):
    bad = np.any(err > [1., .5], axis=(1, 2)).sum()
    mm, deg = err.max(axis=(0, 1))
    print(f'{label}，峰值 {mm:.3f} mm / {deg:.3f}°，超出 1 mm 或 0.5° 的采样 {bad}/{len(err)}')


def report(folder):
    info = dict(line.split('=', 1) for line in (folder/'result.txt').read_text().splitlines())
    name = info['episode']
    with np.load(folder/(name+'.raw.npz')) as raw, np.load(folder/(name+'.planned.npz')) as plan:
        if raw['source_sha256'].item() != FILES[name][1]:
            raise ValueError('raw episode mismatch')
        score('整段原解相对滤波目标', raw['errors'])
        score('整段下发计划相对滤波目标，按原时间轴', plan['errors'])
        if int(info['samples']) == 0:
            print('没有已发送的指令记录。')
            return
        data = np.loadtxt(folder/'live.csv', delimiter=',', skiprows=1, ndmin=2)
        if data.shape != (int(info['samples']), 43) or not np.isfinite(data).all():
            raise ValueError('invalid or incomplete log')
        # Compare each distinct feedback with the preceding sent command.
        idx = np.flatnonzero((data[:-1, 3] == 2) & (np.diff(data[:, 4]) > 0))
        playback = data[data[:, 3] == 2]
        print(f"正式发送 {len(playback)}/{len(plan['q'])-1} 拍")
        if not len(idx):
            print('没有可比较的正式段反馈。')
            return
        k = data[idx, 2].astype(int)
        sent = data[idx, 5:22]
        if not np.allclose(sent, plan['q'][k], atol=1e-10, rtol=0):
            raise ValueError('sent command mismatch')
        feedback = data[idx+1, 22:39]
        diff = abs(feedback - sent)
        print(f"正式段最大发送间隔 {playback[:, 1].max():.3f} ms，"
              f"反馈相对上一条命令最大升降差 {diff[:, 0].max()*1e3:.3f} mm，"
              f"最大角度差 {np.degrees(diff[:, 1:].max()):.3f}°")
        model = Robot()
        target = np.array([model.kinematics(q)[0] for q in sent])
        err = errors(model, feedback, target)
        print('实测反馈相对上一条命令的 TCP 偏差，含通讯与伺服滞后，不参与原解评分。')
        for pct in (50, 95, 100):
            mm, deg = np.percentile(err.max(axis=1), pct, axis=0)
            print(f'P{pct}  {mm:.3f} mm / {deg:.3f}°')


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('folder', type=Path)
    report(p.parse_args().folder)
