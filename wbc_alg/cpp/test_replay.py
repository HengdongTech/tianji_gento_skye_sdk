"""Full runner differential test: independent HDF5 parsing, FK, target timing, QP and brake."""
from pathlib import Path
import argparse
import sys
import subprocess
import tempfile
from unittest.mock import patch

sys.path.append(str(Path(__file__).resolve().parents[1]))
import run_robot as py
import numpy as np


class Clock:
    ticks = 0

    def wait(self):
        self.ticks += 1

    def now(self):
        return self.ticks * py.DT


def compare(args, collision):
    clock = Clock()
    source = py.EpisodeSource(args.episode, speed=.5, seconds=args.seconds)
    x = source.states[0]
    node = py.SimulatedRobot(x)
    c = py.Controller(py.recorded_q(x), collision, cutoff=10.)
    with patch('run_robot.time.monotonic', clock.now):
        reference = py.loop(node, clock, source, c)
    if reference['reason'] != 'completed':
        raise RuntimeError(reference['reason'])
    with tempfile.TemporaryDirectory() as tmp:
        csv = Path(tmp) / 'log.csv'
        cmd = [args.exe.resolve(), args.episode, '--model', args.model, '--fixed', '--filter', '--log', csv]
        if args.seconds:
            cmd += ['--seconds', str(args.seconds)]
        if collision:
            cmd.append('--collision')
        subprocess.run(cmd, check=True)
        rows = np.loadtxt(csv, skiprows=1, delimiter=',', ndmin=2)
        # Both parsers must reject overwrite, even on a successful simulation.
        if subprocess.run(cmd, capture_output=True).returncode == 0:
            raise AssertionError("overwrote an existing log")
    expected = np.array([py.recorded_q(x) for x in reference['command']])
    tcp = np.array(reference['target'])[:, :, :3].reshape(len(expected), 24)
    actual = rows[:, 8:25]
    if expected.shape != actual.shape:
        raise AssertionError(f'command shapes {expected.shape} and {actual.shape}')
    diff = abs(actual - expected)
    print(f"collision={collision} n={len(actual)} max lift delta={diff[:,0].max():.3g} m "
          f"joint delta={diff[:,1:].max():.3g} rad target delta={abs(tcp-rows[:,-24:]).max():.3g}", flush=True)
    np.testing.assert_array_equal(rows[:, 2], reference['flags'])
    np.testing.assert_allclose(rows[:, -24:], tcp, rtol=0, atol=1e-9)
    np.testing.assert_allclose(actual, expected, rtol=0, atol=1e-6)
    np.testing.assert_allclose(rows[:, 42:44], np.tile(x[19:21], (len(rows),1)), rtol=0, atol=1e-10)
    v = np.diff(actual, axis=0)/py.DT
    if np.any(abs(v)>c.speed+1e-7) or np.any(abs(np.diff(v,axis=0))>c.acc*py.DT+1e-6):
        raise AssertionError("excessive speed/acceleration")


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--exe', type=Path, required=True)
    parser.add_argument('--model', type=Path, required=True)
    parser.add_argument('--episode', type=Path, required=True)
    parser.add_argument('--seconds', type=float)
    config = parser.parse_args()
    for enabled in (False, True):
        compare(config, enabled)
