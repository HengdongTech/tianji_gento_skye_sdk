"""Freeze the 2,454 screened recordings using the original Home-702 alignment."""
import argparse
import csv
import hashlib
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from time import monotonic

import h5py
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "sim/out/all_motion"
HOME702 = ROOT / "sim/out/apex/home702"


def freeze(job):
    data, row, previous = job
    rel = row["file"]
    start = int(row["action_idx"])
    old = row["aligned_match"] == "True"
    cached = HOME702 / "input" / rel
    use_cache = previous is not None and cached.is_file()
    with h5py.File(cached if use_cache else data / rel, "r") as src:
        ns = src["states/timestamp_ns"][:].astype("int64")
        if use_cache:
            x = src["states/values"][:]
        else:
            first = int(src["actions/timestamp_ns"][0])
            if (len(ns) != int(row["n"]) or np.argmin(abs(ns - first)) != start
                    or abs(ns[start] - first) > 20_000_000):
                raise ValueError(f"Action alignment changed: {rel}")
            x = src["states/values"][start:]
            ns = ns[start:]
    if (len(ns) != int(row["n"]) - start or len(ns) < 2 or not np.all(np.diff(ns) > 0)
            or x.shape != (len(ns), 21) or not np.isfinite(x).all()):
        raise ValueError(f"Invalid time axis or joint data: {rel}")
    digest = hashlib.sha256(ns.tobytes() + x.tobytes()).hexdigest()
    item = dict(file=rel, start=start, frames=len(ns),
                seconds=float((ns[-1] - ns[0]) * 1e-9), sha256=digest)
    if previous is not None and item != previous:
        raise ValueError(f"Home-702 manifest mismatch: {rel}")

    dest = OUT / "input" / rel
    if dest.exists():
        with h5py.File(dest, "r") as existing:
            check = hashlib.sha256(existing["states/timestamp_ns"][:].tobytes()
                                   + existing["states/values"][:].tobytes()).hexdigest()
        if check != digest:
            raise ValueError(f"Existing input differs: {dest}")
    else:
        dest.parent.mkdir(parents=True, exist_ok=True)
        tmp = dest.with_suffix(".tmp")
        with h5py.File(tmp, "w") as dst:
            dst["states/timestamp_ns"] = ns
            dst["states/values"] = x
        tmp.replace(dest)
    return dict(item, old=old)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("data", type=Path, help="record_data directory")
    parser.add_argument("--workers", type=int, default=7)
    args = parser.parse_args()
    started = monotonic()
    with (ROOT / "docs/IK_Home_screen.csv").open(encoding="utf-8-sig") as f:
        screen = list(csv.DictReader(f))
    files = {r["file"] for r in screen}
    old = {r["file"] for r in screen if r["aligned_match"] == "True"}
    if (len(files) != len(screen) or len(files) != 2454 or len(old) != 702
            or any(r["error"] or r["aligned_match"] not in ("True", "False") for r in screen)):
        raise ValueError("Expected 2,454 unique recordings including 702 Home matches")
    actual = {str(p.relative_to(args.data)) for p in args.data.glob("*/*.hdf5")}
    if actual != files:
        raise ValueError(f"Source differs: {len(files - actual)} missing, {len(actual - files)} extra")
    cache = HOME702 / "manifest.json"
    previous = {}
    if cache.exists():
        previous = {r["file"]: r for r in json.loads(cache.read_text())}
        if previous.keys() != old:
            raise ValueError("Screen and Home-702 manifest differ")
    jobs = [(args.data, r, previous.get(r["file"])) for r in screen]
    rows = []
    with ProcessPoolExecutor(args.workers) as pool:
        for item in pool.map(freeze, jobs, chunksize=4):
            rows.append(item)
            if len(rows) % 200 == 0:
                print(len(rows), "inputs", round(monotonic() - started, 1), "s", flush=True)
    if len({r["sha256"] for r in rows}) != len(rows):
        raise ValueError("Duplicate trajectory data including timestamps")
    manifest = OUT / "manifest.json"
    tmp = manifest.with_suffix(".tmp")
    tmp.write_text(json.dumps(rows, indent=2) + "\n")
    tmp.replace(manifest)
    for old in (False, True):
        group = [r for r in rows if r["old"] == old]
        print("old", old, "inputs", len(group), "frames", sum(r["frames"] for r in group),
              "steps", sum(len(np.arange(0, r["seconds"], .005)) for r in group))
    print("done", round(monotonic() - started, 1), "s", flush=True)


if __name__ == "__main__":
    main()
