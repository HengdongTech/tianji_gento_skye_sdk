"""Compare the offline adapter with 1x reach_online --verify logs from the same build.

wbc_alg/cpp/build/.venv/bin/python -B sim/all_motion/check_stream.py sim/out/reach570/full.6BqOPdQA/{1,22}
"""
from pathlib import Path
import json
import subprocess
import sys
import tempfile

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "wbc_alg"))
from prepare_reach570 import Robot, errors


def check(directory):
    summary = (directory / "result.txt").read_text()
    assert "mode=--verify speed=1 reason=completed" in summary
    rows = np.loadtxt(directory / "sent.csv", delimiter=",", skiprows=1)
    frames = np.loadtxt(directory / "ik.csv", delimiter=",", skiprows=1)
    assert frames.shape[1] == 71 and rows.shape[1] == 44
    assert np.array_equal(frames[:, 0], np.arange(len(frames)))
    targets = frames[:, 39:].reshape(-1, 2, 4, 4)
    play = rows[rows[:, 3] == 2]
    with tempfile.TemporaryDirectory() as folder:
        path = Path(folder)
        blob = np.r_[rows[0, 5:22], np.c_[frames[:, 5:22], frames[:, 39:]].ravel()]
        blob.astype("<f8").tofile(path / "input")
        args = [ROOT / "sim/out/all_motion/stream", ROOT / "wbc_alg/cpp/build/models",
                path / "input", path / "out.json"]

        def run(*extra):
            subprocess.run([*args, *extra], check=True, stdout=subprocess.DEVNULL)
            return json.loads((path / "out.json").read_text())

        result = run()
        assert result["ok"] and result["sent"] == len(rows) and result["playback_ticks"] == len(play)
        assert result["accepted"] == len(frames)
        np.testing.assert_allclose(result["max_path_delay_ms"], ((play[:, 2] - play[:, 43]) * 20).max(),
                                   atol=1e-7, rtol=0)
        model = Robot()
        for prefix, axis in (("input_", play[:, 2]), ("", play[:, 43])):
            points = np.arange(len(frames))
            points = points[points <= axis[-1] + 1e-7]
            cmd = np.column_stack([np.interp(points, axis, q) for q in play[:, 5:22].T])
            err = errors(model, cmd, targets[points])
            assert result[prefix + "matched"] == len(points)
            assert result[prefix + "over"] == np.any(err > [1., .5], axis=(1, 2)).sum()
            np.testing.assert_allclose(err.max(axis=(0, 1)),
                                       [result[prefix + "max_mm"], result[prefix + "max_deg"]],
                                       atol=1e-7, rtol=0)
        for index in sorted({0, 1, 100, len(frames) - 1} & set(range(len(frames)))):
            failed = run(str(index))
            assert not failed["ok"] and failed["reason"] == "IK failure or SDK timeout"
            assert failed["matched"] <= failed["accepted"] == index
        print(directory, "OK", result["matched"], "IK targets,", result["over"], "over tolerance")


if __name__ == "__main__":
    if len(sys.argv) < 2:
        raise SystemExit("usage: check_stream.py LOG_DIR [LOG_DIR ...]")
    for log in sys.argv[1:]:
        check(Path(log))
