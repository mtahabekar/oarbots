"""Frozen run catalogue for the RA-L analyses (docs/fabric-analysis-procedure.md §5). Frozen 2026-11-25.

Every analysis reads its runs from here. Conditions were checked against each run's own condition.txt and
cell/obstacle.yaml (capsule radius and height) on 2026-11-25; `check()` repeats that check.

Fits: the warm-up whose fit-apply result the run's twin used. E5 runs before their warm-up used the E1 fit
(warmup_1_1_155730) with the distortion applied; runs after used the E5 warm-up's fit applied to the distorted cell.
"""
from dataclasses import dataclass
from datetime import datetime, timedelta, timezone
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
SESSIONS = REPO / 'experiments/hardware/sessions'
HW_DATA = Path('/home/taha/fabric_hw_data')
RESULTS = REPO / 'experiments/hardware/results/paper'
WORK = Path('/media/taha/ExtermeLinux/claude-1000/-home-taha-ros2-colcon-ws-src-oarbots/paper')
TZ = timezone(timedelta(hours=-5))   # the lab clocks (EST) on 20-22 Nov

# Obstacles (capsule radius, cylinder height in m, from <run>/cell/obstacle.yaml)
OBSTACLES = {
    'box_1': dict(folder='2026-11-21_obstacle/box_1_161024', radius=0.150, height=0.561),
    'box_2': dict(folder='2026-11-21_obstacle/refit_box_2_175405_175618_zPPhJZ', radius=0.351, height=0.340),
    'e4_box_1': dict(folder='2026-11-21_obstacle/e4_box_1_184928', radius=0.124, height=0.548),
}

# Fits applied to the cell (fit_apply/result.json mtime = when the cell changed). stretch = Style3D weft/warp after.
FITS = {
    'warmup_1_1_135705': dict(day='2026-11-21', time='14:03:57', stretch=1094.9, role='E1 (used by live_140423)'),
    'warmup_1_1_155730': dict(day='2026-11-21', time='16:05:25', stretch=1230.9, role='E1 reference (E3, E4, E5 before)'),
    'warmup_1_1_221450': dict(day='2026-11-21', time='22:23:42', stretch=1046.6, role='E5 D1 stretch x0.8'),
    'warmup_1_1_225425': dict(day='2026-11-21', time='23:01:59', stretch=1080.5, role='E5 D5 bend x30'),
    'warmup_1_1_233926': dict(day='2026-11-21', time='23:46:49', stretch=3959.0, role='E5 D3 hands +3 cm'),
    'warmup_1_1_004604': dict(day='2026-11-22', time='00:53:24', stretch=1166.8, role='E5 combined'),
}

# E5 distortions: (folder under sessions/ holding cell_before and cell_at_restore, warm-up)
DISTORTIONS = {
    'D1': dict(spec='stretch=0.8', folder='2026-11-21_distort/215852_stretch-0.8', warmup='warmup_1_1_221450'),
    'D5': dict(spec='bend=30', folder='2026-11-21_distort/223817_bend-30', warmup='warmup_1_1_225425'),
    'D3': dict(spec='hands=0.03', folder='2026-11-21_distort/231710_hands-0.03', warmup='warmup_1_1_233926'),
    'combined': dict(spec='stretch=0.8 bend=30 hands=0.03',
                     folder='2026-11-22_distort/001928_stretch-0.8_bend-30_hands-0.03', warmup='warmup_1_1_004604'),
}


@dataclass(frozen=True)
class Run:
    day: str                 # '2026-11-21'
    name: str                # 'live_162658'
    experiment: str          # E3, E4, E5, E1 (fitting warm-ups), bank (bank warm-ups), pre (20 Nov), other
    obstacle: str = ''       # box_1, box_2, e4_box_1, detected_20nov, virtual, none
    cbf: bool = True
    guard: bool = True
    twin: str = 'fitted'     # fitted (21-22 Nov), nominal (20 Nov: 3 cm patches, self-contact on, nominal stretch)
    distortion: str = 'none' # none, D1, D5, D3, combined
    phase: str = ''          # E5: before / after the warm-up
    fit: str = ''            # the warm-up whose fit the twin used
    excluded: str = ''       # reason; empty = kept

    @property
    def id(self):
        return f'{self.day[5:]}/{self.name}'

    @property
    def folder(self):
        return SESSIONS / f'{self.day}_fabric_run' / self.name

    @property
    def data(self):
        return HW_DATA / f'{self.day}_fabric_run_{self.name}'

    @property
    def start(self):
        """Wall-clock start from the run name (epoch seconds)."""
        hms = self.name.rsplit('_', 1)[-1]
        return datetime.strptime(f'{self.day} {hms}', '%Y-%m-%d %H%M%S').replace(tzinfo=TZ).timestamp()

    @property
    def kept(self):
        return not self.excluded

    @property
    def label(self):
        if self.experiment == 'E3':
            return f"E3 {self.obstacle} CBF {'on' if self.cbf else 'off'}"
        if self.experiment == 'E4':
            return f"E4 guard {'on' if self.guard else 'off'}"
        if self.experiment == 'E5':
            return f'E5 {self.distortion} {self.phase}'
        return self.experiment


def fit_time(warmup):
    f = FITS[warmup]
    return datetime.strptime(f"{f['day']} {f['time']}", '%Y-%m-%d %H:%M:%S').replace(tzinfo=TZ).timestamp()


D21, D22, D20 = '2026-11-21', '2026-11-22', '2026-11-20'
E1FIT = 'warmup_1_1_155730'


def _e3(names, obstacle, cbf, excluded=None):
    excluded = excluded or {}
    return [Run(D21, f'live_{n}', 'E3', obstacle, cbf=cbf, fit=E1FIT, excluded=excluded.get(n, '')) for n in names]


def _e5(d, before, after, excluded=None):
    excluded, w = excluded or {}, DISTORTIONS[d]['warmup']
    out = [Run(day, f'live_{n}', 'E5', 'e4_box_1', distortion=d, phase='before', fit=E1FIT, excluded=excluded.get(n, ''))
           for day, n in before]
    out += [Run(day, f'live_{n}', 'E5', 'e4_box_1', distortion=d, phase='after', fit=w) for day, n in after]
    return out


RUNS = (
    # E3 obstacle avoidance: fitted twin, guard on
    _e3(['162658', '164006', '164441', '170719', '171907', '161421', '162228'], 'box_1', True,
        {'161421': 'E3 box_1: 88 s of motion (before the protocol settled)', '162228': 'E3 box_1: restarted'})
    + _e3(['163150', '163601', '165026', '170120', '172652'], 'box_1', False)
    + _e3(['175723', '181815', '182231', '183921', '183749'], 'box_2', True, {'183749': 'no motion'})
    + _e3(['180443', '181141', '182728', '183403'], 'box_2', False)
    # E4 stretch guard: CBF on
    + [Run(D21, f'live_{n}', 'E4', 'e4_box_1', guard=False, fit=E1FIT) for n in ('185038', '191632', '192103')]
    + [Run(D21, f'live_{n}', 'E4', 'e4_box_1', guard=True, fit=E1FIT) for n in ('185508', '190001')]
    # E5 warm-up from a distorted twin: CBF and guard on
    # live_202451 kept (26 Nov): the 25 Nov exclusion "a grip measurement missing 96 % of the time" came from
    # review.txt's share of the twin's enabled time, which ran 29 min after the deadman release (20:26-20:55); in its
    # 63 s of motion the grips were present (input degraded 5 %), and the lab log lists it as a kept D1 run.
    + _e5('D1', [(D21, '202451'), (D21, '220106'), (D21, '220422')], [(D21, '222651'), (D21, '223035'), (D21, '223427')])
    + _e5('D5', [(D21, '224137'), (D21, '224554'), (D21, '224903')], [(D21, '230247'), (D21, '230601'), (D21, '230900')])
    + _e5('D3', [(D21, '232813'), (D21, '233127'), (D21, '233540')],
          [(D21, '235519'), (D22, '000946'), (D22, '001300'), (D22, '001638')])
    + _e5('combined', [(D22, '003324'), (D22, '003919'), (D22, '004225')],
          [(D22, '005524'), (D22, '005849'), (D22, '010204')])
    # E1 fitting warm-ups (commands on, guard off by design); 221008 incomplete
    + [Run(D21 if w != 'warmup_1_1_004604' else D22, w, 'E1', 'none', guard=False,
           fit='' if w == 'warmup_1_1_135705' else E1FIT,
           distortion=next((d for d, v in DISTORTIONS.items() if v['warmup'] == w), 'none'))
       for w in FITS]
    + [Run(D21, 'warmup_1_1_221008', 'E1', 'none', guard=False, distortion='D1', excluded='incomplete warm-up')]
    # Bank warm-ups from distorted starts, 21 Nov morning (no fit-apply)
    + [Run(D21, w, 'bank', 'none', twin='bank') for w in ('warmup_10_0.1_101135', 'warmup_10_0.1_101502',
                                                          'warmup_10_0.1_101831', 'warmup_10_0.1_113825',
                                                          'warmup_10_10_115349', 'warmup_10_10_121921')]
    # Other 21 Nov
    + [Run(D21, 'live_133341', 'other', 'detected_20nov', cbf=False, excluded='shadow (commands off): fitted stretch check'),
       Run(D21, 'live_140423', 'other', 'virtual', fit='warmup_1_1_135705')]
    # 20 Nov, before calibration: nominal twin, 3 cm patch grips, self-contact on
    + [Run(D20, f'live_{n}', 'pre', 'detected_20nov', twin='nominal') for n in ('113938', '114723', '120841', '121646')]
    + [Run(D20, f'live_{n}', 'pre', 'none', twin='nominal') for n in ('115658', '120408')]
    + [Run(D20, 'live_113618', 'pre', 'detected_20nov', twin='nominal', excluded='12 s')]
)

BY_ID = {r.id: r for r in RUNS}
BY_NAME = {r.name: r for r in RUNS}
assert len(BY_NAME) == len(RUNS), 'duplicate run names'


def select(*, experiment=None, obstacle=None, cbf=None, guard=None, distortion=None, phase=None, kept=True, live=True):
    out = []
    for r in RUNS:
        if experiment is not None and r.experiment not in ((experiment,) if isinstance(experiment, str) else experiment):
            continue
        if obstacle is not None and r.obstacle != obstacle:
            continue
        if cbf is not None and r.cbf != cbf:
            continue
        if guard is not None and r.guard != guard:
            continue
        if distortion is not None and r.distortion != distortion:
            continue
        if phase is not None and r.phase != phase:
            continue
        if kept and r.excluded:
            continue
        if live and not r.name.startswith('live_'):
            continue
        out.append(r)
    return out


def closed_loop(kept=True):
    """Live runs of 21-22 Nov with commands on and a detected obstacle (E3, E4, E5)."""
    return select(experiment=('E3', 'E4', 'E5'), kept=kept)


def cbf_on(kept=True):
    return [r for r in closed_loop(kept) if r.cbf]


# The first pass (24 Nov) used every 21-22 Nov live run with condition.txt except live_202451 and live_183749,
# including the two excluded E3 runs (live_161421, live_162228): 49 runs, 40 with the CBF on. Used only to check that
# the final scripts reproduce the first-pass numbers.
FIRST_PASS = [r for r in RUNS if r.experiment in ('E3', 'E4', 'E5') and r.name not in ('live_202451', 'live_183749')]


def catalogue_hash():
    import hashlib
    return hashlib.sha256(Path(__file__).read_bytes()).hexdigest()[:12]


def check():
    """Repeat the 2026-11-25 check: condition.txt and the obstacle capsule of every run against this catalogue."""
    import yaml
    problems = []
    for r in RUNS:
        if not r.folder.exists():
            problems.append(f'{r.id}: folder missing')
            continue
        cond = r.folder / 'condition.txt'
        if cond.exists():
            c = dict(line.strip().split('=', 1) for line in cond.read_text().splitlines() if '=' in line)
            if r.experiment in ('E3', 'E4', 'E5'):
                if (c.get('CBF') == 'on') != r.cbf or (c.get('GUARD') == 'on') != r.guard:
                    problems.append(f'{r.id}: condition.txt {c} vs catalogue cbf={r.cbf} guard={r.guard}')
                spec = DISTORTIONS[r.distortion]['spec'] if r.distortion != 'none' else 'none'
                if c.get('DISTORT', 'none') != spec:
                    problems.append(f"{r.id}: DISTORT={c.get('DISTORT')} vs {spec}")
        if r.obstacle in OBSTACLES:
            o = yaml.safe_load((r.folder / 'cell/obstacle.yaml').read_text())['obstacle']['capsule']
            ref = OBSTACLES[r.obstacle]
            if abs(o['radius'] - ref['radius']) > .002 or abs(o['cylinder_height'] - ref['height']) > .002:
                problems.append(f"{r.id}: capsule r={o['radius']} h={o['cylinder_height']} is not {r.obstacle}")
        if r.name.startswith('live_') and not r.data.exists():
            problems.append(f'{r.id}: no large data in {r.data}')
    return problems


if __name__ == '__main__':
    import sys
    from collections import Counter
    probs = check()
    print('\n'.join(probs) if probs else 'catalogue check: every run matches its condition.txt and obstacle.yaml')
    kept = [r for r in RUNS if r.kept]
    print(f'{len(RUNS)} runs, {len(kept)} kept; hash {catalogue_hash()}')
    for k, v in sorted(Counter(r.label for r in kept if r.name.startswith('live_')).items()):
        print(f'  {k:28s} {v}')
    print(f'closed loop kept: {len(closed_loop())}, CBF on: {len(cbf_on())}; first pass: {len(FIRST_PASS)}, '
          f'CBF on {sum(r.cbf for r in FIRST_PASS)}')
    sys.exit(1 if probs else 0)
