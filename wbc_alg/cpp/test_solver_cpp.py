"""Per-tick comparison against solver.py. All inputs are synthetic or recorded, with no ROS."""
import argparse
import io
from pathlib import Path
import subprocess
import sys

sys.path.append(str(Path(__file__).resolve().parents[1]))
from run_robot import Controller, DT, EpisodeSource, recorded_q
from run import stress_targets
from solver import Params, WBC
import numpy as np
from scipy.spatial.transform import Rotation

TEST_POSE = np.r_[.54, -.3, 0., np.tile([.2, -.5, .4, -.8, .3, .2, -.3], 2)]


def disturbances(w):
    rng = np.random.default_rng(42)
    for tick in range(520):
        target, _ = w.kinematics()
        target[:, :3, 3] += rng.normal(0, .08 if tick < 120 else .3, (2, 3))
        if tick >= 120:
            R = Rotation.from_rotvec(rng.normal(0, .5, (2, 3))).as_matrix()
            target[:, :3, :3] = R @ target[:, :3, :3]
        # Large feedback errors without a feed-forward jump.
        yield target, target


def towards_chest(w):
    _, poses, _ = stress_targets('right_hand_to_chest', TEST_POSE, w, 200)
    yield from zip(poses[1:], poses[:-1])


def recorded(episode, start):
    # The reference samples the input at 30 Hz and filters it, exactly once.
    # Both solvers then integrate from their own previous joints at 200 Hz.
    controller = Controller(start, cutoff=10.)
    for i in range(int(episode.t[-1] / episode.speed / DT) + 1):
        now = i * DT
        target = episode.poll(now)
        if target is not None:
            controller.set_target(target, now)
        prev = controller.filtered
        controller.filtered = controller.filter.step(controller.interpolated(now), DT)
        yield controller.filtered, prev


def check(args, case, collision):
    if case == 'episode':
        episode = EpisodeSource(args.episode, speed=.5)
        start = recorded_q(episode.states[0])
    else:
        start = TEST_POSE
    w = WBC(start, Params(collision=collision))
    if case == 'episode':
        sequence = recorded(episode, start)
    elif case == 'chest':
        sequence = towards_chest(w)
    else:
        sequence = disturbances(w)
    inputs, reference = [], []
    for target, prev in sequence:
        inputs.append(np.r_[target.ravel(), prev.ravel()])
        v = w.step(target, prev, DT)
        reference.append(np.r_[w.q, v, w.fail1, w.fail2, w.acc_relaxed, w.col_active, w.col_stop])
    reference = np.asarray(reference)
    fixture = io.StringIO()
    print(len(inputs), int(collision), file=fixture)
    np.savetxt(fixture, start, fmt='%.17g')
    np.savetxt(fixture, inputs, fmt='%.17g')
    out = subprocess.run([str(args.exe.resolve()), str(args.model)], text=True,
                         input=fixture.getvalue(), stdout=subprocess.PIPE, check=True)
    actual = np.loadtxt(io.StringIO(out.stdout), ndmin=2)
    if actual.shape != reference.shape or not np.isfinite(actual).all():
        raise AssertionError('Unexpected length, width or non-finite native output')
    # The rank-revealing SVD bases and active-set rounding may differ. Compare
    # the physical commands, not the null-space coordinates.
    q, v = actual[:, :17], actual[:, 17:34]
    diff = abs(actual - reference)
    print(f'{case} collision={collision} n={len(q)} max |dq|={diff[:, :17].max():.3g} '
          f'max |dv|={diff[:, 17:34].max():.3g} fail1/fail2/relax/active/stop '
          f'Python={reference[-1, 34:].astype(int)} C++={actual[-1, 34:].astype(int)}', flush=True)
    np.testing.assert_allclose(q, reference[:, :17], rtol=0., atol=1e-6)
    np.testing.assert_allclose(v, reference[:, 17:34], rtol=0., atol=1e-5)
    if (np.any(abs(v) > w.speed + 1e-7)
            or np.any(abs(np.diff(v, axis=0, prepend=np.zeros((1, 17)))) > w.acc*DT + 1e-6)):
        raise AssertionError('Native motion limit exceeded')
    np.testing.assert_array_equal(actual[:, [34, 36, 37, 38]], reference[:, [34, 36, 37, 38]])
    # An infeasible second-level solve retains level one. On a near-degenerate
    # perturbation, the two SVD backends may not pick the same active set.
    changed = np.flatnonzero(np.diff(actual[:, 35]-reference[:, 35], prepend=0))
    if changed.size:
        print('  secondary-task fallback differs at zero-based ticks', changed)
        if case != 'disturbance' or changed.size > 1 or diff[:, 35].max() > 1:
            raise AssertionError('Unexpected secondary-task fallback difference')
    if case == 'chest' and collision and not (w.col_active > 0 and w.col_stop > 0):
        raise AssertionError('Expected active collision constraints and braking')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--exe', type=Path, required=True)
    parser.add_argument('--model', type=Path, required=True)
    parser.add_argument('--episode', type=Path, required=True)
    args = parser.parse_args()
    for case in ('disturbance', 'chest', 'episode'):
        for enabled in (False, True):
            check(args, case, enabled)
