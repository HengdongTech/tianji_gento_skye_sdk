"""Compare native pair IDs, geometry, derivatives and complete braking decisions."""
import argparse
from pathlib import Path
import subprocess
import sys

import numpy as np

sys.path.append(str(Path(__file__).resolve().parents[1]))
from solver import WBC, Params


def fixtures(w, count):
    q0 = w.q.copy()
    # Static pose, exact and fractional stopping-step counts, a coupled wrist
    # near its boundary, and a lift command that cannot brake in time.
    for frac in [0., .25, 1., 1.25, 5., 11.5]:
        yield q0, w.acc * w.p.brake_scale * .005 * frac
    q = q0.copy()
    q[0] = w.hi[0] - .010
    yield q, np.eye(17)[0] * .25
    for side in [0, 1]:
        q = q0.copy()
        j = 8 + 7*side
        q[j] = np.deg2rad(50)
        q[j+1] = w.wrist_limit - q[j]*w.p.wrist_ratio - .010
        v = np.zeros(17)
        v[j:j+2] = [1.8, -0.6]
        yield q, v
    rng = np.random.default_rng(832)
    for i in range(count):
        q = rng.uniform(w.lo, w.hi)
        # Include existing intersections and motion back towards legal ranges.
        v = rng.uniform(-1., 1., 17) * w.speed * (0.05, 0.3, 1.0)[i % 3]
        yield q, v


def line(*arrays):
    return " ".join("%.17g" % value for arr in arrays for value in np.ravel(arr))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--exe", type=Path, required=True)
    ap.add_argument("--model", type=Path, required=True)
    ap.add_argument("--samples", type=int, default=256)
    args = ap.parse_args()
    w = WBC(np.r_[.55, -.3, 0., np.tile([.2, -.5, .4, -.8, .3, .2, -.3], 2)],
            Params(collision=True))
    cases = [(w.p.d_act, q, v) for q, v in fixtures(w, args.samples)]
    # One broad query verifies every single ID and both hand/body classes.
    cases.append((5., w.q.copy(), np.zeros(17)))
    rows = [line(w.lo, w.hi, w.speed, w.acc, w.C, w.wrist_limit, w.p.brake_scale)]
    rows.extend(line(radius, q, v) for radius, q, v in cases)
    result = subprocess.run([str(args.exe.resolve()), str(args.model)],
                            text=True, input="\n".join(rows) + "\n", stdout=subprocess.PIPE,
                            check=True)
    outputs = iter(result.stdout.splitlines())
    accepts = n_pairs = 0
    max_error = np.zeros(2)
    for i, (radius, q, v) in enumerate(cases):
        w.q[:] = q
        ids, dist, grad = w.collision.query(q, radius)
        if radius == 5. and len(ids) != 261:
            raise AssertionError("Incomplete collision pair coverage")
        expected = w.stop_safe(v, .005, ids, dist)
        size, actual = map(int, next(outputs).split())
        if actual != expected or size != len(ids):
            raise AssertionError(f"case {i}: stop_safe {actual} != {expected} or pair count {size} != {len(ids)}")
        accepts += int(actual)
        n_pairs += size
        if not size:
            continue
        out = np.array([np.fromstring(next(outputs), sep=' ') for _ in ids])
        np.testing.assert_array_equal(out[:, 0], ids)
        np.testing.assert_array_equal(out[:, 1], w.collision.hand[ids])
        np.testing.assert_allclose(out[:, 2], dist, rtol=0, atol=1e-10)
        np.testing.assert_allclose(out[:, 3:], grad, rtol=0, atol=1e-9)
        max_error = np.maximum(max_error, [abs(out[:, 2] - dist).max(),
                                           abs(out[:, 3:] - grad).max()])
    if next(outputs, None) is not None or not (0 < accepts < len(cases)):
        raise AssertionError("Extra probe output or brake coverage missing")
    print(f"Native collision: {n_pairs} pair rows, {accepts} accepted and "
          f"{len(cases)-accepts} rejected brakes; max distance / gradient error {max_error}")


if __name__ == "__main__":
    main()
