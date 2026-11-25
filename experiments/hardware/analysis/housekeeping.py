#!/usr/bin/env python3
"""Housekeeping before the analyses (docs/fabric-analysis-procedure.md §2), `fabric_run.sh paper <step>`:

  verify     check every catalogued run's large data against its MANIFEST.sha256 (fabric_hw_data)
  reaudit    run scripts/hw/twin_audit.py on every catalogued run with large data, in parallel; logs in WORK/reaudit
  catalog    the catalogue check (condition.txt and obstacle.yaml of every run)

Writes experiments/hardware/results/paper/housekeeping/<step>.json and provenance.json.
"""
import argparse
import hashlib
import json
import os
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import catalog  # noqa: E402
from provenance import write_provenance  # noqa: E402

OUT = catalog.RESULTS / 'housekeeping'


def sha256(path, block=1 << 24):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        while chunk := f.read(block):
            h.update(chunk)
    return h.hexdigest()


def verify_run(run):
    manifest = run.data / 'MANIFEST.sha256'
    if not manifest.exists():
        return run.id, dict(status='no manifest')
    bad, missing, n = [], [], 0
    for line in manifest.read_text().splitlines():
        digest, _, name = line.partition('  ')
        path = run.data / name
        if not path.exists():
            missing.append(name)
            continue
        n += 1
        if sha256(path) != digest:
            bad.append(name)
    return run.id, dict(status='ok' if not bad and not missing else 'FAIL', files=n, bad=bad, missing=missing)


def verify(workers):
    runs = [r for r in catalog.RUNS if r.data.exists()]
    with ThreadPoolExecutor(workers) as pool:
        result = dict(pool.map(verify_run, runs))
    for rid, v in result.items():
        if v['status'] != 'ok':
            print(f'{rid}: {v}')
    print(f"verify: {sum(v['status'] == 'ok' for v in result.values())} of {len(result)} runs ok")
    return result


def audit_run(run, logs):
    t0 = time.time()
    log = logs / f"{run.id.replace('/', '_')}.log"
    p = subprocess.run([sys.executable, str(catalog.REPO / 'scripts/hw/twin_audit.py'), str(run.folder)],
                       stdout=subprocess.DEVNULL, stderr=open(log, 'w'))
    return run.id, dict(returncode=p.returncode, seconds=round(time.time() - t0, 1), log=str(log))


def reaudit(workers):
    logs = catalog.WORK / 'reaudit'
    logs.mkdir(parents=True, exist_ok=True)
    runs = [r for r in catalog.RUNS if r.data.exists() and (r.data / 'twin.npz').exists()
            and (r.data / 'twin.depth.npz').exists()]
    print(f'auditing {len(runs)} runs with {workers} workers (logs {logs})', flush=True)
    with ThreadPoolExecutor(workers) as pool:
        result = {}
        for rid, v in pool.map(lambda r: audit_run(r, logs), runs):
            result[rid] = v
            print(f"  {rid}: {'ok' if v['returncode'] == 0 else 'FAILED'} ({v['seconds']} s)", flush=True)
    failed = [k for k, v in result.items() if v['returncode']]
    print(f'reaudit: {len(runs) - len(failed)} of {len(runs)} ok' + (f'; failed {failed}' if failed else ''))
    return result


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('step', choices=['verify', 'reaudit', 'catalog'])
    ap.add_argument('--workers', type=int, default=6)
    a = ap.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    if a.step == 'catalog':
        problems = catalog.check()
        print('\n'.join(problems) if problems else 'catalogue check: ok')
        result = dict(problems=problems, runs=len(catalog.RUNS))
    elif a.step == 'verify':
        result = verify(a.workers)
    else:
        result = reaudit(a.workers)
    (OUT / f'{a.step}.json').write_text(json.dumps(result, indent=1))
    write_provenance(OUT, step=a.step, params=dict(workers=a.workers))
    bad = (a.step == 'catalog' and result['problems']) or (a.step == 'verify' and any(
        v['status'] != 'ok' for v in result.values())) or (a.step == 'reaudit' and any(
        v['returncode'] for v in result.values()))
    sys.exit(1 if bad else 0)


if __name__ == '__main__':
    os.environ.setdefault('PYTHONUNBUFFERED', '1')
    main()
