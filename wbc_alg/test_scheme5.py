#!/usr/bin/env python3
import csv
from pathlib import Path
import numpy as np
from scheme5_reach import Scheme5, OFFSET

base = Path(__file__).resolve().parents[2] / 'ik_replay_specified'
if not (base / 'initial.csv').exists():
    print('SKIP scheme 5: data folder absent')
else:
    with (base / 'initial.csv').open(encoding='utf-8-sig', newline='') as f:
        row = next(r for r in csv.reader(f) if r[0].startswith('ReplaceBig_20260822_1724/'))
    path = base / row[0]
    if not path.exists():
        print('SKIP scheme 5: episode absent')
    else:
        with np.load(path, allow_pickle=False) as data:
            t = data['t'][:2101]; targets = data['tcp_mm'][:2101].copy()
        targets[:, :, :3, 3] = targets[:, :, :3, 3] / 1000 + OFFSET
        for reach in (None, 570.):
            c = Scheme5(np.array(row[3:20], float), targets[0], reach)
            holds = []
            try:
                for i, target in enumerate(targets):
                    before = c.fail1
                    c.step(target, targets[max(0, i-1)], t[i]-t[i-1] if i else t[1]-t[0])
                    if c.fail1 != before: holds.append(i)
            finally:
                c.close()
            if reach is None:
                assert holds and holds[0] == 1864, holds[:10]
            else:
                assert not holds, holds[:10]
        print('All scheme 5 tests passed')
