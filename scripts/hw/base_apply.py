#!/usr/bin/env python3
"""Write measured base poses into calibration.yaml (world -> oarbot_<robot>/base_link; x, y and yaw; z kept).

    fabric_run.sh bases 10                                   # measure: sessions/<date>_bases/bases_<time>.json
    fabric_run.sh bases-apply sessions/<date>_bases/bases_<time>.json [blue|silver ...]

Takes each robot's `measured` pose from base_check.py's report (marker corners, or the edge fit with the tilted-plate
bias removed) and needs at least 5 frames with a spread under 3 mm and 0.3 deg. The previous calibration is kept
as calibration_<time>.yaml.bak next to the report. Afterwards: the obstacle background (it contains the bases),
the start pose (scripts/hw/start_pose_solve.py), commit, push and deploy.
"""
import json
import math
import re
import shutil
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
CAL = REPO / 'experiments' / 'hardware' / 'cell' / 'calibration.yaml'


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    report_path = Path(sys.argv[1])
    if not report_path.is_absolute():
        report_path = (REPO / report_path) if (REPO / report_path).exists() else report_path.resolve()
    report = json.loads(report_path.read_text())
    robots = [f'oarbot_{r}' for r in sys.argv[2:]] or [r for r in ('oarbot_blue', 'oarbot_silver') if r in report]
    text = CAL.read_text()
    shutil.copy(CAL, report_path.parent / f'calibration_{time.strftime("%H%M%S")}.yaml.bak')
    for r in robots:
        d = report.get(r)
        if d is None:
            sys.exit(f'{r}: not in {report_path.name}')
        raw = d['raw']
        if raw['n'] < 5 or max(raw['sd_mm']) > 3.0 or raw['sd_yaw_deg'] > 0.3:
            sys.exit(f'{r}: measurement too noisy or short (n {raw["n"]}, sd {raw["sd_mm"]} mm, {raw["sd_yaw_deg"]} deg): measure again')
        x, y, yaw = d['measured']['x'], d['measured']['y'], d['measured']['yaw_deg']
        h = math.radians(yaw) / 2
        pat = re.compile(rf'(- parent: world\n  child: {r}/base_link\n  translation: \[)([^,]+), ([^,]+), ([^\]]+)\]\n  rotation_xyzw: \[[^\]]*\]')
        m = pat.search(text)
        if not m:
            sys.exit(f'{r}: base_link entry not found in calibration.yaml')
        new = (f'# {r}: measured {time.strftime("%Y-%m-%d %H:%M")} from the roof marker ({d["method"]}, {raw["n"]} frames, '
               f'sd {raw["sd_mm"][0]}/{raw["sd_mm"][1]} mm {raw["sd_yaw_deg"]} deg; {report_path.name}); z kept (tape).\n'
               f'{m.group(1)}{x:.4f}, {y:.4f}, {m.group(4)}]\n  rotation_xyzw: [0.0, 0.0, {math.sin(h):.6f}, {math.cos(h):.6f}]')
        text = text[:m.start()] + new + text[m.end():]
        print(f'{r}: ({x:+.4f}, {y:+.4f}) {yaw:+.2f} deg written')
    CAL.write_text(text)
    print(f'calibration.yaml updated (backup next to {report_path.name}). Next: start_pose_solve.py --write, obstacle background, '
          'commit, push, deploy-helpers')


if __name__ == '__main__':
    main()
