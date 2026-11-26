#!/usr/bin/env python3
"""Prepare review forms covering every hardware recording; do not classify outcomes.

Read-only inputs. No ROS/GPU jobs and no modification of data or prior tables.
The forms deliberately retain unknown runtime states and unreviewed time. An
intended module flag in condition.txt is not a runtime activity observation.
"""
import argparse
import csv
import json
import re
from pathlib import Path

import yaml


def write_csv(path, fields, rows):
    if path.exists():
        raise FileExistsError(f'Refusing to overwrite a review form: {path}')
    with path.open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fields)
        writer.writeheader()
        writer.writerows(rows)


def bag_span(metadata):
    if not metadata.exists():
        return None, None, None
    info = yaml.safe_load(metadata.read_text()).get('rosbag2_bagfile_information', {})
    start = info.get('starting_time', {}).get('nanoseconds_since_epoch')
    duration = info.get('duration', {}).get('nanoseconds')
    if start is None or duration is None:
        return None, None, None
    return int(start), int(start)+int(duration), int(duration)/1e9


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--data-root', type=Path, default=Path('/home/taha/fabric_hw_data'))
    parser.add_argument('--sessions', type=Path, default=Path('/home/taha/ros2_colcon_ws/src/oarbots/experiments/hardware/sessions'))
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    names = ['run_inventory.csv', 'interval_review.csv', 'exclusion_ledger.csv', 'calibration_case_review.csv', 'preparation_status.json']
    if any((args.output/name).exists() for name in names):
        raise FileExistsError('Review files exist; use a new output directory to preserve reviewer annotations')
    args.output.mkdir(parents=True, exist_ok=True)
    inventory, intervals = [], []
    for folder in sorted(p for p in args.data_root.iterdir() if p.is_dir()):
        match = re.fullmatch(r'(\d{4}-\d{2}-\d{2})_fabric_run_(.+)', folder.name)
        meta = args.sessions/f'{match[1]}_fabric_run'/match[2] if match else None
        if meta is not None and not meta.exists():
            meta = None
        conditions = {}
        if meta and (meta/'condition.txt').exists():
            for line in (meta/'condition.txt').read_text().splitlines():
                if '=' in line:
                    key, value = line.split('=', 1)
                    conditions[key.strip()] = value.strip()
        bags = sorted(folder.rglob('metadata.yaml'))
        start = end = duration = None
        if len(bags) == 1:
            start, end, duration = bag_span(bags[0])
        row = dict(recording_id=folder.name, data_path=str(folder), run_metadata_path=str(meta) if meta else '',
                   bag_metadata_count=len(bags), bag_start_wall_ns=start, bag_end_wall_ns=end, bag_duration_s=duration,
                   intended_cbf=conditions.get('CBF','unknown'), intended_guard=conditions.get('GUARD','unknown'),
                   intended_twin=conditions.get('TWIN','unknown'), intended_distortion=conditions.get('DISTORT','unknown'),
                   twin_recorded=(folder/'twin.npz').exists(), depth_recorded=(folder/'twin.depth.npz').exists(),
                   estimate_recorded=(folder/'estimate.npz').exists(),
                   inventory_status='pending_review', canonical_recording_id='', duplicate_of='',
                   meaningful_activity_review='', inclusion_decision='pending_review', decision_evidence='')
        inventory.append(row)
        intervals.append(dict(recording_id=folder.name, interval_id='unreviewed_coverage_001',
                              start_wall_ns=start, end_wall_ns=end, start_from_bag_s=0 if start is not None else '',
                              end_from_bag_s=duration, time_basis='bag_metadata' if start is not None else 'unknown',
                              review_status='unreviewed', data_integrity='unknown', activity='unknown', grasp_topology='unknown',
                              calibration_state='unknown', fit_id='', cbf_runtime_enabled='unknown', cbf_intervening='unknown',
                              cbf_solver_status='unknown', guard_runtime_enabled='unknown', guard_binding='unknown',
                              deadman='unknown', command_enabled='unknown', hand_tracking_left='unknown',
                              hand_tracking_right='unknown', excessive_hand_motion='unknown', workspace_limited='unknown',
                              speed_or_rate_limited='unknown', constraint_competition='unknown',
                              feasibility_class='unknown', feasibility_evidence_level='unknown',
                              contact_proxy='unknown', confirmed_contact='unknown', slip_event='unknown',
                              span_excess='unknown', review_evidence='', reviewer='', review_notes=''))
    write_csv(args.output/'run_inventory.csv', list(inventory[0]), inventory)
    write_csv(args.output/'interval_review.csv', list(intervals[0]), intervals)
    write_csv(args.output/'exclusion_ledger.csv',
              ['recording_id','start_wall_ns','end_wall_ns','affected_analysis','decision','reason_code',
               'evidence','reviewer','review_date','threshold_or_rule','sensitivity_group'], [])
    cases = [dict(case='D1', distortion='stretch=0.8', warmup='warmup_1_1_221450', intended_analysis='directional_stretch_candidate',
                  expected_response='less_extension; higher_effective_stretch_stiffness'),
             dict(case='D5', distortion='bend=30', warmup='warmup_1_1_225425', intended_analysis='directional_bend_candidate',
                  expected_response='more_bending_deformation; lower_bending_stiffness'),
             dict(case='D3', distortion='hands=0.03', warmup='warmup_1_1_233926', intended_analysis='boundary_calibration_robustness',
                  expected_response='evaluate_grip_height_error_separately'),
             dict(case='combined', distortion='stretch=0.8 bend=30 hands=0.03', warmup='warmup_1_1_004604', intended_analysis='joint_robustness',
                  expected_response='separate_material_and_boundary_errors')]
    for case in cases:
        case.update(prefit_mismatch_evidence='', informative_window_start='', informative_window_end='',
                    prefit_sensitivity_or_resolution='', directional_eligibility='pending_review',
                    exclusion_reason='', fit_outcome='not_reclassified', reviewer='')
    write_csv(args.output/'calibration_case_review.csv', list(cases[0]), cases)
    status = dict(data_directories=len(inventory), unique_bag_metadata_spans=sum(r['bag_start_wall_ns'] is not None for r in inventory),
                  reviewed_intervals=0, confirmed_slip_timestamps=0, new_failure_rates_computed=False,
                  scope='All top-level data directories; not yet reviewed, deduplicated or declared valid trials',
                  inventory_timestamp_semantics='Bag recording span only; per-channel support/clock alignment still requires review')
    (args.output/'preparation_status.json').write_text(json.dumps(status, indent=2)+'\n')
    print(json.dumps(status, indent=2))


if __name__ == '__main__':
    main()
