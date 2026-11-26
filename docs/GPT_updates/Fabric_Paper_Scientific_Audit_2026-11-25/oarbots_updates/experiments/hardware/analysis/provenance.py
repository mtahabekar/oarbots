"""provenance.json for every analysis output folder (docs/fabric-analysis-procedure.md §11): commit, catalogue hash,
analysis parameters, input checksums, date."""
import hashlib
import json
import re
import subprocess
import sys
from datetime import datetime
from pathlib import Path

import catalog


def _git(*args):
    try:
        return subprocess.run(['git', '-C', str(catalog.REPO), *args], capture_output=True, text=True).stdout.strip()
    except OSError:
        return None


def file_digest(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        while chunk := f.read(1 << 24):
            h.update(chunk)
    return h.hexdigest()


def write_provenance(out_dir, *, step, params=None, inputs=(), runs=()):
    """inputs: small files to checksum (large data are covered by each run's MANIFEST.sha256)."""
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    dirty = _git('status', '--porcelain', '--', 'experiments/hardware/analysis', 'scripts/hw')
    record = dict(
        step=step, date=datetime.now().astimezone().isoformat(timespec='seconds'),
        commit=_git('rev-parse', 'HEAD'), analysis_code_dirty=bool(dirty), dirty_files=dirty.splitlines() if dirty else [],
        catalogue_hash=catalog.catalogue_hash(), command=' '.join(sys.argv),
        params=params or {}, runs=[r.id if hasattr(r, 'id') else str(r) for r in runs],
        inputs={str(p): file_digest(p) for p in inputs if Path(p).exists()})
    # Preserve a per-step record; retain the legacy latest-record location.
    code = list((catalog.REPO / 'experiments/hardware/analysis').glob('*.py'))
    code += list((catalog.REPO / 'scripts/hw').glob('*.py'))
    code += list((catalog.REPO / 'src/fabric_twin/fabric_twin').glob('*.py'))
    record['source_sha256'] = {str(p.relative_to(catalog.REPO)): file_digest(p) for p in sorted(code)}
    record['raw_bytes_reverified_by_this_call'] = False
    record['run_configuration_sha256'] = {
        str(p.relative_to(catalog.REPO)): file_digest(p)
        for r in runs if hasattr(r, 'folder') for p in sorted((r.folder / 'cell').glob('*.yaml'))}
    step_file = 'provenance_' + re.sub(r'[^a-zA-Z0-9]+', '_', step).strip('_') + '.json'
    record['step_manifest'] = step_file
    (out_dir / step_file).write_text(json.dumps(record, indent=1))
    (out_dir / 'provenance.json').write_text(json.dumps(record, indent=1))
    return record
