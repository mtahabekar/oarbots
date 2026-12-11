"""Exercise hardware launcher failure paths with stub processes and no robot connection."""
import os
from pathlib import Path
import subprocess
import sys
import time

import pytest


REPO = Path(__file__).resolve().parents[1]


def function(filename, start, end):
    text = (REPO / 'scripts/hw' / filename).read_text()
    return text[text.index(start):text.index(end, text.index(start))]


@pytest.mark.parametrize('probe_rc', [1, 124, 139])
def test_preflight_rejects_a_failed_probe_without_repair_lines(tmp_path, probe_rc):
    result = run_preflight(tmp_path, probe_rc)
    assert result.returncode == 1, result.stdout + result.stderr
    assert 'Preflight FAILED' in result.stderr
    assert 'Preflight OK' not in result.stdout


def test_preflight_accepts_a_successful_probe(tmp_path):
    result = run_preflight(tmp_path, 0)
    assert result.returncode == 0, result.stdout + result.stderr
    assert 'Preflight OK' in result.stdout


@pytest.mark.parametrize('clock_mode', ['missing', 'bad'])
def test_preflight_rejects_unverified_clocks_after_repair(tmp_path, clock_mode):
    result = run_preflight(tmp_path, 0, clock_mode)
    assert result.returncode == 1, result.stdout + result.stderr
    assert 'clocks still unverified' in result.stderr
    assert 'Preflight OK' not in result.stdout


def run_preflight(tmp_path, probe_rc, clock_mode='good'):
    (tmp_path / 'perception_until').write_text(str(int(time.time()) + 3600))
    source = function('fabric_run.sh', 'preflight() {', '\ncmd=')
    script = '''
set -uo pipefail
state="$1"; here=/unused
ros_env() { :; }
bash() { echo 'clock repair stub'; }
timeout() {
    if [ "$1" = 45 ]; then
        if [ "$CLOCK_MODE" = missing ]; then return 0; fi
        for host in blue silver nuc tablet; do
            if [ "$CLOCK_MODE" = bad ]; then echo "$host 99 ms";
            else echo "$host 0.1 ms"; fi
        done
        return 0
    fi
    if [ "$PROBE_RC" = 0 ]; then echo '  OK    mock stream';
    else echo 'mock probe failure' >&2; fi
    return "$PROBE_RC"
}
''' + source + '\npreflight\n'
    return subprocess.run(['bash', '-c', script, 'test', str(tmp_path)],
                          env=dict(os.environ, PROBE_RC=str(probe_rc), CLOCK_MODE=clock_mode),
                          capture_output=True, text=True, timeout=5)


@pytest.mark.parametrize(('move_rc', 'completed', 'expected'), [
    (255, False, 1),  # SSH disconnect
    (130, False, 1),  # interrupted move
    (0, False, 1),    # helper exited without reporting arrival
    (0, True, 0),
])
def test_start_pose_checks_process_exit_and_completion(tmp_path, move_rc, completed, expected):
    helper = tmp_path / 'scripts/hw/lab.sh'
    helper.parent.mkdir(parents=True)
    helper.write_text('#!/usr/bin/env bash\n'
                      'if [ "$COMPLETED" = 1 ]; then echo "Done: largest joint error 0.2 deg"; fi\n'
                      'exit "$MOVE_RC"\n')
    helper.chmod(0o755)
    source = function('start_pose.sh', 'move_arm() {', '\nmapfile -t movers')
    script = '''
set -uo pipefail
state="$1"; nodead=--no-deadman
declare -A target=([blue]='0 0 0 0 0 0')
say() { echo "$*"; }
sleep() { /bin/sleep .01; }
''' + source + '\nmove_arm blue\n'
    result = subprocess.run(['bash', '-c', script, 'test', str(tmp_path)], cwd=tmp_path,
                            env=dict(os.environ, MOVE_RC=str(move_rc), COMPLETED=str(int(completed))),
                            capture_output=True, text=True, timeout=5)
    assert result.returncode == expected, result.stdout + result.stderr


def material_script():
    source = (REPO / 'scripts/hw/fabric_run.sh').read_text()
    marker = 'python3 - "$cellp" "$name" "$mass" "$bend" <<\'PY\' || exit 1\n'
    return source.split(marker, 1)[1].split('\nPY', 1)[0]


@pytest.mark.parametrize('flow', [False, True])
def test_sheet_switch_updates_both_models_bending(tmp_path, flow):
    import yaml
    for name in ('twin.yaml', 'estimator.yaml'):
        (tmp_path / name).write_text((REPO / 'experiments/hardware/cell' / name).read_text())
    path = tmp_path / 'estimator.yaml'
    data = yaml.safe_load(path.read_text())
    path.write_text(yaml.safe_dump(data, sort_keys=False))  # block list, as in older profiles
    if flow:
        text = path.read_text()
        old = '  newton_bend:\n' + ''.join(f'  - {v}\n' for v in data['physics']['newton_bend'])
        assert old in text
        path.write_text(text.replace(old, f"  newton_bend: {data['physics']['newton_bend']}\n"))
    result = subprocess.run([sys.executable, '-', str(tmp_path), 'B', '144', '0.002588'],
                            input=material_script(), text=True, capture_output=True, timeout=5)
    assert result.returncode == 0, result.stderr
    twin = yaml.safe_load((tmp_path / 'twin.yaml').read_text())
    estimator = yaml.safe_load((tmp_path / 'estimator.yaml').read_text())
    assert twin['sheet']['bend'] == pytest.approx([.002588] * 3)
    assert estimator['physics']['newton_bend'] == pytest.approx([.002588] * 3)
    assert twin['sheet']['areal_density_kg_m2'] == estimator['mesh']['areal_density_kg_m2'] == .2041


@pytest.mark.parametrize('bend', ['nan', '-1', '0'])
def test_invalid_sheet_bending_leaves_configuration_unchanged(tmp_path, bend):
    for name in ('twin.yaml', 'estimator.yaml'):
        (tmp_path / name).write_text((REPO / 'experiments/hardware/cell' / name).read_text())
    before = {p.name: p.read_bytes() for p in tmp_path.iterdir()}
    result = subprocess.run([sys.executable, '-', str(tmp_path), 'B', '144', bend],
                            input=material_script(), text=True, capture_output=True, timeout=5)
    assert result.returncode != 0
    assert {p.name: p.read_bytes() for p in tmp_path.iterdir()} == before
