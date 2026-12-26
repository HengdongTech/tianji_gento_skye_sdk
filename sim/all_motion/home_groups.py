"""Split the archived regression by observed Home pose. No ROS or controller I/O."""
import argparse
from collections import Counter, defaultdict
import csv
import hashlib
import io
from pathlib import Path
from zipfile import ZipFile, ZipInfo, ZIP_DEFLATED

ROOT = Path(__file__).resolve().parents[2]
DOC = ROOT / 'docs/MuJoCo2454'
DATA = ROOT / 'work/orin_wbc/mujoco2454_failures'
TARGET = DATA / 'by_home'
MEASURED = DOC / 'home_points.csv'
GROUPS = ('old', 'new')
METHODS = ('qp', 'v5', 'r570')


def read(path):
    with path.open(encoding='utf-8-sig', newline='') as f:
        return list(csv.DictReader(f))


def encode(rows):
    stream = io.StringIO()
    writer = csv.DictWriter(stream, fieldnames=list(rows[0]), lineterminator='\n')
    writer.writeheader()
    writer.writerows(rows)
    return stream.getvalue().encode('utf-8-sig')


def digest(b):
    return hashlib.sha256(b).hexdigest()


def classify(lift, left1, right1, left3, right3):
    # Data-specific cross-check. Never silently label a conflicting posture.
    if lift < 600 and left1 < 0 < right1 and right3 < 0 < left3:
        return 'old'
    if lift > 600 and right1 < 0 < left1 and left3 < 0 < right3:
        return 'new'
    raise ValueError(f'Ambiguous Home: {lift, left1, right1, left3, right3}')


def measure(base):
    """Read the first state of the exact aligned 21-channel HDF5 used for scoring."""
    import h5py
    import numpy as np
    screen = {r['file']: r for r in read(ROOT / 'docs/IK_Home_screen.csv')}
    result = []
    for p in read(DOC / 'publisher.csv'):
        name = p['file']
        r = screen[name]
        with h5py.File(base / name) as h:
            ns = h['states/timestamp_ns'][:].astype('int64')
            x = h['states/values'][:]
        assert digest(ns.tobytes() + x.tobytes()) == p['digest'], name
        assert int(p['start']) == int(r['action_idx']) and abs(float(r['offset_ms'])) <= 20
        assert x.shape == (int(r['n']) - int(p['start']), 21)
        q = x[0].astype(float)
        lift = q[16] * 1000
        angles = np.degrees(q[[*range(7), *range(8, 15), 18, 17]])
        arm = {f'{side}_j{i+1}_deg': round(float(angles[base_index+i]), 6)
               for side, base_index in [('left', 0), ('right', 7)] for i in range(7)}
        home = classify(lift, angles[0], angles[7], angles[2], angles[9])
        match = int(r['aligned_match'] == 'True')
        assert not match or home == 'new'
        result.append(dict(file=name, home=home, lift_mm=round(float(lift), 6),
                           left_j1_deg=arm.pop('left_j1_deg'), right_j1_deg=arm.pop('right_j1_deg'),
                           left_j3_deg=arm.pop('left_j3_deg'), right_j3_deg=arm.pop('right_j3_deg'),
                           new_home_match=match, cohort=p['cohort'], source_start_frame=p['start'],
                           pitch_deg=round(float(angles[14]), 6), yaw_deg=round(float(angles[15]), 6),
                           **arm, data_sha256=p['digest']))
    assert len(result) == len(screen) == 2454
    MEASURED.write_bytes(encode(result))
    print('Measured', Counter((r['home'], r['new_home_match']) for r in result))


def archive_name(home, name):
    if home == 'new':
        return 'new_home.zip'
    task = name.partition('_')[0].lower()
    if task == 'opensmall':
        return 'old_open.zip'
    if task in ('pickbig', 'picksmall'):
        return 'old_pick_sizes.zip'
    if task in ('replace', 'replacebig'):
        return 'old_replace.zip'
    return 'old_other.zip'


def add(z, name, content):
    entry = ZipInfo(name, (2026, 12, 26, 0, 0, 0))
    entry.external_attr = 0o100644 << 16
    z.writestr(entry, content, compress_type=ZIP_DEFLATED, compresslevel=7)


def generate(pack):
    points = {r['file']: r for r in read(MEASURED)}
    pub = {r['file']: r for r in read(DOC / 'publisher.csv')}
    scores = defaultdict(dict)
    intervals = defaultdict(list)
    for row in read(DOC / 'episodes.csv'):
        scores[row['file']][row['method']] = row
    for row in read(DOC / 'intervals.csv'):
        intervals[row['file']].append(row)
    saved = read(DATA / 'index.csv')
    sources = {r['file']: r for r in saved}
    assert len(points) == 2454 and points.keys() == pub.keys() == scores.keys()
    assert len(sources) == len(saved) == 842
    families = defaultdict(list)
    for name, r in points.items():
        q = (float(r[k]) for k in ('lift_mm', 'left_j1_deg', 'right_j1_deg', 'left_j3_deg', 'right_j3_deg'))
        assert r['home'] == classify(*q)
        assert r['data_sha256'] == pub[name]['digest']
        assert r['source_start_frame'] == pub[name]['start']
        assert all(scores[name][k]['sha256'] == r['data_sha256'] for k in METHODS)
        families[r['home']].append(name)
    totals = []
    written = set()
    for home in GROUPS:
        folder = TARGET / (home + '_home')
        folder.mkdir(exist_ok=True, parents=True)
        names = sorted(families[home])
        errors = {k: {f for f in names if int(scores[f][k]['failed_steps'])} for k in METHODS}
        raw = set.union(*errors.values())
        stopped = {f for f in names if pub[f]['reason'] != 'completed'}
        failures = sorted(raw | stopped)
        assert not written.intersection(failures)
        written.update(failures)
        totals.append(dict(home=home, recordings=len(names), datasets=len({f.split('/')[0] for f in names}),
                           **{k+'_failed': len(v) for k,v in errors.items()}, raw_failed=len(raw),
                           publish_interrupted=len(stopped), both=len(raw & stopped),
                           failed_unique=len(failures), failed_pct=f'{100*len(failures)/len(names):.2f}',
                           all_methods_failed=len(set.intersection(*errors.values())),
                           completed_and_path_passed=sum(pub[f]['over']=='0' and pub[f]['matched']==pub[f]['requested']
                                                         for f in set(names)-stopped)))
        index = []
        parts = defaultdict(list)
        for f in failures:
            row = sources[f].copy()
            assert row['data_sha256'] == points[f]['data_sha256']
            assert row['publish_1x'] == pub[f]['reason']
            for k in METHODS:
                assert row[k+'_failed_steps'] == scores[f][k]['failed_steps']
                assert sum(int(t['steps']) for t in intervals[f] if t['method']==k) == int(row[k+'_failed_steps'])
            source = row.pop('archive')
            item = dict(home=home, archive=archive_name(home,f), file=f,
                        **{k:points[f][k] for k in ('lift_mm','left_j1_deg','right_j1_deg','left_j3_deg',
                                                    'right_j3_deg','new_home_match')}, source_archive=source)
            item.update(row)
            parts[item['archive']].append(item)
            index.append(item)
        def sheets(rows):
            keys = [r['file'] for r in rows]
            segments = [r for f in keys for r in intervals[f]]
            out = {'index.csv': rows,
                   'scores.csv': [scores[f][m] for f in keys for m in METHODS],
                   'publisher.csv': [pub[f] for f in keys]}
            if segments:
                out['intervals.csv'] = segments
            return {k:encode(v) for k,v in out.items()}
        for key, content in sheets(index).items():
            (folder / key).write_bytes(content)
        (folder/'interrupted.csv').write_bytes(encode([pub[f] for f in sorted(stopped)]))
        if pack:
            # Use only the previously published numeric inputs. No raw collectors or network.
            for part, records in sorted(parts.items()):
                dest = folder / part
                with ZipFile(dest.with_suffix('.tmp'), 'w') as z:
                    sums = []
                    for row in records:
                        key = 'input/' + row['file']
                        with ZipFile(DATA / row['source_archive']) as src:
                            b = src.read(key)
                        assert digest(b) == row['hdf5_sha256']
                        add(z, key, b)
                        sums.append(digest(b) + '  ' + key + '\n')
                    prefix = 'results/' + dest.stem + '/'
                    for key, b in sheets(records).items():
                        add(z, prefix + key, b)
                        sums.append(digest(b) + '  ' + prefix + key + '\n')
                    add(z, prefix + 'SHA256SUMS', ''.join(sums).encode())
                dest.with_suffix('.tmp').replace(dest)
                print(home, part, len(records), round(dest.stat().st_size/2**20, 2), 'MiB', flush=True)
    assert written == set(sources)
    (TARGET / 'summary.csv').write_bytes(encode(totals))
    exceptions = [r for r in points.values() if r['home']=='new' and r['new_home_match']=='0']
    (TARGET / 'new_home_offsets.csv').write_bytes(encode([
        dict(file=r['file'], lift_mm=r['lift_mm'], source_start_frame=r['source_start_frame'],
             in_failure_set=int(r['file'] in written), publish_1x=pub[r['file']]['reason'],
             **{k+'_failed_steps':scores[r['file']][k]['failed_steps'] for k in METHODS}) for r in exceptions]))
    paths = sorted(p for p in TARGET.rglob('*') if p.suffix in ('.csv','.zip'))
    (TARGET/'SHA256SUMS').write_text(''.join(digest(p.read_bytes())+'  '+str(p.relative_to(TARGET))+'\n'
                                            for p in paths))
    for row in totals:
        print(row)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--measure', type=Path, help='Remeasure starting poses using aligned all_motion/input')
    parser.add_argument('--pack', action='store_true', help='Rebuild Home-specific ZIPs from archived inputs')
    args = parser.parse_args()
    if args.measure:
        measure(args.measure)
    generate(args.pack)
