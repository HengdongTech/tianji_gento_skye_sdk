"""Evaluate upstream WBC defaults on the same prepared 702 inputs (offline only)."""
import argparse
import json
import time
from concurrent.futures import ProcessPoolExecutor, as_completed
from run_home702 import out, process

def run(row):
    path=out/'input'/row['file']
    folder=out/'default'
    name=path.parent.name+'__'+path.stem
    dest=folder/(name+'.json')
    if not dest.exists():
        r=process(('regression',str(path),None,{},str(folder),'wbc-qp',570.,200.,10.))
        assert r['episode']==name
        r['sha256']=row['sha256']
        dest.with_suffix('.tmp').write_text(json.dumps(r,allow_nan=False))
        dest.with_suffix('.tmp').replace(dest)
    r=json.loads(dest.read_text())
    assert r['sha256']==row['sha256']
    return row['file'],r['frames'],r['failed_frames']

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--workers',type=int,default=20)
    parser.add_argument('--part',type=int,default=0)
    parser.add_argument('--parts',type=int,default=1)
    args=parser.parse_args()
    (out/'default').mkdir(exist_ok=True)
    rows=json.loads((out/'manifest.json').read_text())
    rows.sort(key=lambda r:('1045/raw_episode_000049' not in r['file'],-r['seconds']))
    start=time.monotonic()
    with ProcessPoolExecutor(args.workers) as pool:
        jobs=[pool.submit(run,r) for r in rows[args.part::args.parts]]
        for i,f in enumerate(as_completed(jobs),1):
            print(i,round(time.monotonic()-start,2),*f.result(),flush=True)
    print('done',len(jobs),flush=True)
