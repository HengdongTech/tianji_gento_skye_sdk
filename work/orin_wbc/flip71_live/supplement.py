"""Recheck the third Flip trial and the two fixed-clock PC runs for the WBC summary.

Read archived data only. The optional CSV arguments come from wbc_replay --fixed.
Keep the original two-trial findings and HTML/PDF unchanged.
"""
import argparse
import json
from pathlib import Path

import numpy as np

import diagnose as analysis


def fixed_run(path, speed):
    rows = np.loadtxt(path, delimiter=",", skiprows=1)
    np.testing.assert_allclose(rows[:, 0], np.arange(len(rows)) * 0.005, atol=1e-9)
    assert np.all(rows[:, 7] == -1) and (rows[:, 2] == 8).sum() == 50
    np.testing.assert_allclose(rows[0, 8:25], analysis.rq[0], rtol=0, atol=1e-10)
    # Recorded initial pose, 50 hold ticks, three seconds of approach.
    play = rows[650:]
    t = play[:, 0] - play[0, 0]
    assert abs(t[-1] - (analysis.rt[-1] / speed + 1.0)) < 0.06
    cmd = play[:, 8:25]
    distance = np.array([analysis.sc.minimum(q) for q in cmd]) * 1000
    i = distance[:, 1].argmin()
    ids, dist, _ = analysis.sc.query(cmd[i], 0.010)
    errors, angles = analysis.err(analysis.fk(cmd), play[:, -24:].reshape(-1, 2, 3, 4))
    within = t <= analysis.rt[-1] / speed
    over = ((errors > 1) | (angles > 0.5)).any(axis=1) & within
    return dict(speed=speed, total_rows=len(rows), scored_rows=int(within.sum()),
                over=int(over.sum()), intervals=analysis.ranges(over, t),
                pos_max_mm=errors[within].max(axis=0), angle_max_deg=angles[within].max(axis=0),
                min_body_hand_mm=distance.min(axis=0), hand_min_play_s=t[i],
                pair=analysis.sc.pairs[ids[dist.argmin()]])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fixed", nargs=2, metavar=("FULL", "HALF"), type=Path)
    args = parser.parse_args()
    run = "flip71.uvpbf_ha"
    folder = analysis.OUT / "data" / run
    hashes = {
        "episode71_aligned.hdf5": "d4d01e9a4e915726618f23b022457c6694ffebabefd9e2135d4cf2b1f9fd36fb",
        "live.csv": "07530d5e2304ddde0ee43078c3c91863506aff4111291469455def7131e0174a",
        "live.csv.result.txt": "bc4743fefb57e474b22c44c600d7d0447bd4595afea677dd5034372ffbb6156d",
    }
    for filename, expected in hashes.items():
        if analysis.digest(folder / filename) != expected:
            raise ValueError(f"SHA-256 mismatch for {filename}")
    analysis.ORDER.append(run)
    analysis.SHA.append(hashes["live.csv"])
    trial, series = analysis.trial(2)
    common = analysis.compare("W3", series, 6.05)
    result = dict(sha256=hashes, trial=trial, matched=common)
    dump = lambda x: json.dumps(x, default=lambda v: v.tolist(), indent=2, allow_nan=False) + "\n"
    (analysis.OUT / "W3_findings.json").write_text(dump(result))
    print(run, trial["last_sent"], trial["guard_max"][[5, 7]], trial["if_unchanged"][[5, 7]])
    print("W3 common", common["n"], common["reference_feedback"]["mm"])
    if args.fixed:
        runs = [fixed_run(path, speed) for path, speed in zip(args.fixed, (1.0, 0.5))]
        (analysis.OUT / "fixed_flip.json").write_text(dump(runs))
        for row in runs:
            print("Fixed", row["speed"], row["over"], row["scored_rows"], row["min_body_hand_mm"])


if __name__ == "__main__":
    main()
