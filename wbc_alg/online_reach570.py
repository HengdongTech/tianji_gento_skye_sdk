"""Request-driven IK worker. One incoming control request permits exactly one IK step."""
import os
os.environ["OPENBLAS_NUM_THREADS"] = "1"

import gc
import hashlib
from pathlib import Path
import socket
import sys
import time

import h5py
import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from prepare_reach570 import DT, FILES
from robot import Robot
from run import recorded_q
from scheme5_reach import Scheme5
from target_filter import TargetFilter


class Source:
    """Only raw joint observations and times are cached. FK is local to one source interval."""
    def __init__(self, folder, name):
        file, digest = FILES[name]
        path = Path(folder) / 'data' / file
        if hashlib.sha256(path.read_bytes()).hexdigest() != digest:
            raise ValueError('wrong HDF5 input')
        keys = ('action', 'timestamps/action_ns') if name == 'flip71' else ('states/values', 'states/timestamp_ns')
        with h5py.File(path, 'r') as f:
            self.rows, ts = (f[k][:] for k in keys)
        self.t = (ts - ts[0]) * 1e-9
        if (self.rows.shape != (len(ts), 21) or not np.isfinite(self.rows).all()
                or not np.all(np.diff(ts) > 0)):
            raise ValueError('bad recording')
        self.n = int(np.ceil(self.t[-1]/DT))
        self.robot = Robot()
        self.index = -1

    def at(self, i):
        t = i*DT
        j = int(np.searchsorted(self.t, t, side='right')-1)
        if self.index != j:
            self.pair = np.stack([self.robot.kinematics(recorded_q(x))[0] for x in self.rows[j:j+2]])
            self.rot = [Slerp(self.t[j:j+2], Rotation.from_matrix(self.pair[:, h, :3, :3])) for h in range(2)]
            self.index = j
        out = self.pair[0].copy()
        out[:, :3, 3] += (self.pair[1, :, :3, 3]-self.pair[0, :, :3, 3]) * (
            (t-self.t[j]) / (self.t[j+1]-self.t[j]))
        for h in range(2):
            out[h, :3, :3] = self.rot[h](t).as_matrix()
        return out


def serve(sock, folder, name, stride=1):
    src = Source(folder, name)
    # Require an exact endpoint on the IK grid. Never drop a partial last step.
    if stride not in (1, 4) or (src.n-1) % stride:
        raise ValueError('invalid IK stride or recording duration')
    count = 1 + (src.n-1)//stride
    sock.sendall(np.r_[count, recorded_q(src.rows[0])].astype('<f8').tobytes())
    seed = np.frombuffer(sock.recv(1024), dtype='<f8')
    if not len(seed):
        return
    if seed.shape != (17,) or not np.isfinite(seed).all():
        raise ValueError('invalid seed')
    first = src.at(0)
    filt = TargetFilter(first, 10.)
    solver = Scheme5(seed, first, reach=570.)
    prev = first
    gc.disable()
    try:
        for i in range(count):
            try:
                req = sock.recv(32)
            except ConnectionResetError:
                break  # Publisher released the channel while a result was in flight.
            if not req:
                break
            if len(req) != 4 or int.from_bytes(req, 'little') != i:
                raise RuntimeError('out-of-order request')
            start = time.monotonic_ns()
            # Keep the original 5 ms filter integration, including the last sample.
            # In 1x each request advances through four such samples before one IK.
            for j in range(max(0, (i-1)*stride+1), i*stride+1):
                filtered = filt.step(src.at(j), DT)
            solver.step(filtered, prev, stride*DT)
            prev = filtered
            if solver.fail1 or solver.fail2 or not np.isfinite(solver.q).all():
                raise RuntimeError(f'IK failure or SDK timeout at {i}')
            # Keep raw targets for independent measurement by the controller.
            elapsed = (time.monotonic_ns()-start)*1e-6
            frame = np.concatenate(([i, elapsed], solver.q, filtered.ravel()))
            try:
                sock.sendall(frame.astype('<f8', copy=False).tobytes())
            except (BrokenPipeError, ConnectionResetError):
                break
    finally:
        solver.close()


if __name__ == '__main__':
    with socket.socket(fileno=int(sys.argv[1])) as channel:
        # Only this process should own the socket, not the forked SDK worker.
        os.register_at_fork(after_in_child=channel.close)
        serve(channel, sys.argv[2], sys.argv[3], int(sys.argv[4]) if len(sys.argv) == 5 else 1)
