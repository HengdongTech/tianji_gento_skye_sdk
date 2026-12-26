"""Rebuild the EP71 handoff from recorded files only. No ROS connection."""
import csv
import hashlib
import io
from pathlib import Path
import sys
import zipfile

import h5py
import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
DATA = HERE.parent / "ep71_1x_comparison/data"
PARCEL = DATA / "trial._q14jw69"
RAW = ROOT / "work/wbc_22701ff/raw_episode_000071.hdf5"
FLIP = DATA / "episode_MoveFlipOneNewHome_ep71_recorded.hdf5"
RUNS = HERE.parent / "flip71_live"
BAG = ROOT / "Gento全身逆解真机轨迹_20261221/02_方案五/bag_wbrt_sdk_1/bag_wbrt_sdk_1_0.db3"
JOINTS = ["lift_m", "pitch_rad", "yaw_rad"] + [
    f"{side}{i}_rad" for side in "LR" for i in range(1, 8)]
sys.path.insert(0, str(ROOT / "sim"))
from bag_test import read


def table(columns, values, fmt="%.17g"):
    buf = io.StringIO()
    np.savetxt(buf, values, delimiter=",", fmt=fmt, header=",".join(columns), comments="")
    return buf.getvalue().encode()


def trajectory(t, q):
    assert q.shape == (len(t), 17) and np.isfinite(q).all() and np.all(np.diff(t) > 0)
    return table(["time_s", *JOINTS], np.column_stack((t, q)))


def wbc(folder):
    summary = (folder / "live.csv.result.txt").read_bytes()
    meta = dict(line.split("=", 1) for line in summary.decode().splitlines())
    with (folder / "live.csv").open() as f:
        rows = list(csv.DictReader(f))
    assert meta["speed"] == "1" and len(rows) == int(meta["samples"])
    t = np.array([float(r["time_s"]) for r in rows])
    sent = np.array([float(r["sent_s"]) for r in rows])
    stamps = np.array([int(r["stamp_ns"]) for r in rows], dtype=np.int64)
    assert np.all(np.diff(stamps) >= 0)
    start = np.argmin(abs(t - float(meta["playback_start_s"])))
    end = float(meta["final_target_s"])
    last = np.argmin(abs(t - end)) if end >= 0 else len(t) - 1
    assert 0 < start < last and (end >= 0) == (folder == PARCEL)
    idx = np.arange(start, last + 1)
    fresh = idx[stamps[idx] > stamps[idx - 1]]

    def joints(key, indices):
        return np.array([[float(rows[i][f"{key}{j}"]) for j in range(17)] for i in indices])

    return (sent[idx] - t[start], joints("cmd", idx),
            t[fresh] - t[start], joints("feedback", fresh)), summary


def flip_window(runs):
    """Same-time diagnostics, distinct from the controller's previous-command check."""
    grid = np.arange(585, 606) / 100
    fields = ["time_s"]
    values = [grid]
    for name in ("Flip_W2", "Flip_W3", "Flip_V5A", "Flip_V5B"):
        t, q, s, f = runs[name]
        assert max(t[0], s[0]) <= grid[0] and min(t[-1], s[-1]) >= grid[-1]
        for j in (3, 5):
            cmd = np.degrees(np.interp(grid, t, q[:, j + 2]))
            obs = np.degrees(np.interp(grid, s, f[:, j + 2]))
            fields.extend(f"{name}_L{j}_{k}_deg" for k in ("cmd", "feedback", "abs_diff"))
            values.extend((cmd, obs, abs(cmd - obs)))
    return table(fields, np.column_stack(values), fmt="%.6f")


def build():
    aligned = PARCEL / "episode71_aligned.hdf5"
    with h5py.File(RAW) as raw, h5py.File(aligned) as cut:
        assert hashlib.sha256(RAW.read_bytes()).hexdigest() == cut.attrs["source_sha256"]
        assert cut.attrs["source_start_index"] == 497
        for field in ("states/values", "states/timestamp_ns"):
            np.testing.assert_array_equal(raw[field][497:], cut[field][:])
    with h5py.File(FLIP) as src, np.load(DATA / (FLIP.stem + "_wbrt_sdk_live.npz")) as v5:
        q = src["action"][:].astype(float)[:, np.r_[16, 18, 17, 0:7, 8:15]]
        recorded = np.c_[v5["recorded_body"], v5["recorded_q"].reshape(-1, 14)]
        scale = np.r_[1000, np.full(16, 180 / np.pi)]
        np.testing.assert_allclose(q * scale, recorded, rtol=0, atol=1e-10)
        assert len(q) == 469

    chart = "docs/figures/gento-wbc-ep71-feedback.svg"
    files = {"README.md": (HERE / "README.md").read_bytes().replace(
                 ("../../../" + chart).encode(), b"feedback.svg"),
             "feedback.svg": (ROOT / chart).read_bytes(),
             "input/MoveParcelNew_raw_episode_000071.hdf5": RAW.read_bytes(),
             "input/MoveParcelNew_ep71_aligned.hdf5": aligned.read_bytes(),
             "input/" + FLIP.name: FLIP.read_bytes()}
    runs = {}
    runs["Parcel_WBC"], files["Parcel_WBC/result.txt"] = wbc(PARCEL)
    files["Parcel_WBC/live.csv"] = (PARCEL / "live.csv").read_bytes()
    for label, trial in zip(("W1", "W2", "W3"), ("_wkk5mr8", "gzkszmz8", "uvpbf_ha")):
        path = RUNS / "data" / ("flip71." + trial)
        assert (path / "episode71_aligned.hdf5").read_bytes() == FLIP.read_bytes()
        folder = "Flip_" + label
        runs[folder], files[folder + "/result.txt"] = wbc(path)
        files[folder + "/live.csv"] = (path / "live.csv").read_bytes()
        files[folder + "/tracking.csv"] = (RUNS / (label + "_tracking.csv")).read_bytes()

    # Seven published substeps per keyframe interval. Preserve the bag's clock and samples.
    n = (len(q) - 1) * 7 + 1
    for label, (t, cmd, s, obs) in zip(("Flip_V5A", "Flip_V5B"), read(BAG), strict=True):
        start = t[-n]
        assert start - t[-n - 1] > 0.03
        mask = (s >= start) & (s <= t[-1])
        runs[label] = t[-n:] - start, cmd[-n:], s[mask] - start, obs[mask]
    for name, (t, cmd, s, obs) in runs.items():
        files[name + "/command.csv"] = trajectory(t, cmd)
        files[name + "/feedback.csv"] = trajectory(s, obs)
        print(name, len(t), len(s), f"{t[-1]:.6f} s")
    files["flip_window.csv"] = flip_window(runs)
    files["SHA256SUMS"] = "".join(
        f"{hashlib.sha256(data).hexdigest()}  {name}\n" for name, data in sorted(files.items())
    ).encode()
    (HERE / "flip_window.csv").write_bytes(files["flip_window.csv"])
    with zipfile.ZipFile(HERE / "EP71_trajectories.zip", "w") as out:
        for name, data in sorted(files.items()):
            info = zipfile.ZipInfo(name, (2026, 12, 26, 0, 0, 0))
            info.external_attr = 0o100644 << 16
            out.writestr(info, data, zipfile.ZIP_DEFLATED, compresslevel=6)


if __name__ == "__main__":
    build()
