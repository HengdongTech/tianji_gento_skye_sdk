"""Build per-platform collision assets from the matching wbc_alg Python model."""
import argparse
from pathlib import Path
import sys

import mujoco as mj

sys.path.append(str(Path(__file__).resolve().parents[1]))
from collision import SelfCollision


def export(out):
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    collision = SelfCollision()
    if len(collision.pairs) != 261 or collision.hand.sum() != 25:
        raise ValueError("The reference collision pair set changed, check the native reader")
    # MJB is tied to the local MuJoCo version. Do not copy across platforms.
    model = out / "collision.mjb"
    mj.mj_saveModel(collision.model, str(model))
    verify = mj.MjModel.from_binary_path(str(model))
    if verify.ngeom != collision.model.ngeom:
        raise ValueError("Incomplete collision model")
    with (out / "collision_pairs.txt").open("w", encoding="ascii") as stream:
        print("skye-pairs-v1", mj.mj_version(), len(collision.pairs), file=stream)
        for (a, b, _), hand in zip(collision.pairs, collision.hand):
            print(a, b, int(hand), file=stream)
    print(f"{model}  MuJoCo {mj.__version__}  {len(collision.pairs)} pairs")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    export(parser.parse_args().out)
