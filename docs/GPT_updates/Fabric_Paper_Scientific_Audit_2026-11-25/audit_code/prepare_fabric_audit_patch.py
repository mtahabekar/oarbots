#!/usr/bin/env python3
"""Stage reviewed oarbots updates and produce a patch without writing that repo."""
import ast
import difflib
import shutil
from pathlib import Path

HERE = Path(__file__).resolve().parents[1]
OUT = HERE / 'docs/fabric_paper_audit_20261125'
SOURCE = Path('/home/taha/ros2_colcon_ws/src/oarbots')
STAGE = OUT / 'oarbots_updates'
changed = {}


def stage(relative, text):
    old = (SOURCE / relative).read_text() if (SOURCE / relative).exists() else ''
    if old == text:
        return
    path = STAGE / relative
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text)
    if path.suffix == '.py':
        ast.parse(text)
    changed[relative] = (old, text)


claims = (OUT / 'revised_claims.md').read_text()
protocol = (OUT / 'analysis_protocol_addendum.md').read_text()
stage('docs/fabric-paper-audit-claims-2026-11-25.md', claims)
stage('docs/fabric-paper-audit-protocol-2026-11-25.md', protocol)
stage('docs/moment_review_protocol.md', (OUT / 'moment_review_protocol.md').read_text())

name = 'docs/fabric-ral-paper-plan.md'
text = (SOURCE / name).read_text()
notice = '''
> **Independent audit, 25 November 2026:** This is a post-hoc study, not a
> preregistered or safety-certified evaluation. The current claims and submission
> conditions are in [the audited claims](fabric-paper-audit-claims-2026-11-25.md).
> The measurement and statistical corrections in [the audit protocol](fabric-paper-audit-protocol-2026-11-25.md)
> override conflicting text below. Sections 5.1-5.7 retain historical first-pass
> interpretations only. Section 5.0 is scripted output, not final validated truth.
> A6's guard-activity outputs are stale; class_summary uses a different class
> column from the strict counts quoted in the narrative. See the audit outputs.
> **Operator-context revision:** Evaluate all recorded time by the conditions
> present at each moment. CBF-on contact is not automatically a CBF algorithm
> failure. See [the time-resolved protocol](moment_review_protocol.md) for
> infeasibility evidence, intentional guard-off slips, data exclusions and
> directional stretch/bend calibration. Shear identification is outside scope.

'''
text = text.replace('# RA-L paper plan after the hardware tests\n', '# RA-L paper plan after the hardware tests\n'+notice, 1)
start, end = text.index('## 1. Summary'), text.index('## 2. What we have done')
text = text[:start] + '## 1. Current summary\n\n' + claims[claims.index('## Three contributions'):claims.index('## Supporting results')] + '\n---\n\n' + text[end:]
start, end = text.index('### 6.1 Supported'), text.index('### 6.3 Claims')
text = text[:start] + '''### 6.1 Current evidence boundary

Use the contribution/claim table in the audited claims. The retained E3 runs
show fewer depth-in-prism proxy events (4/9 versus 9/9; Fisher p=0.029), not a
verified contact-free success rate. The single-session interleaving is not a
randomized causal experiment. These are whole-record descriptors, not CBF
algorithm failure rates. Review human boundary motion, module activity, intact
grasps, span protection and robot authority at each moment before assigning
mechanisms. The directional material-calibration question uses overly
extensible and overly stiff-bending twins, with D3/combined cases separate;
the old all-E5 pooled test does not decide that claim. Shear is outside scope.
The filter's own source describes a linearized coarse prediction, not a
whole-mesh safety certificate. Post-filter guard, norm caps and bridge clipping
further change its output. Do not assert a guarantee even on the full twin.

### 6.2 Remaining evidence

Independent contact review or proxy-only framing; common-support ungated
residuals; replay fidelity; causal-input prediction baselines; selected
hardware-era simulation comparisons; nuisance-factor and inclusion sensitivity;
source verification and a precise advance over the direct predecessors.
Review and document recording/interval exclusions; distinguish operator-assessed,
log-consistent and verified-model/geometric infeasibility. Intentional guard-off
slip is an ablation outcome; post-slip time is not four-grip control. Do not
assume exclusive causality without timestamped evidence. No additional hardware
is assumed for this reanalysis.

''' + text[end:]
start, end = text.index('## 7. Claims and contributions'), text.index('## 8. What we need')
text = text[:start] + '## 7. Claims and contributions for the paper\n\n' + claims[claims.index('## Recommended title'):claims.index('## Defensible abstract draft')] + '\n---\n\n' + text[end:]
text = text.replace('Scripted (final)', 'Scripted (post-hoc; audit caveats apply)')
text = text.replace('### 5.1 E3:', '> **Historical first-pass material below:** superseded by the audited claims and protocol.\n\n### 5.1 E3:', 1)
text = text.replace('Our guarantee holds only on the twin; we measure how far it transfers to the real sheet',
                    'No formal whole-mesh guarantee is established; we measure predicted-versus-observed clearance')
old = 'No paper found combines a perception-corrected physics twin'
if old in text:
    start = text.index(old)
    end = text.index('\n\n---', start)
    text = text[:start] + '''A particular system combination is not sufficient novelty by itself. Related work
must also include Aksoy & Wen's 2025/26 real-DLO planning/control extension,
Anatoliotakis et al. (2025) on digital-twin cloth manipulation, Bonci et al.
(2024) on deformation-constrained co-transport, and Li et al. (2026) on online
deformable safety filtering. Explain a specific experimental or methodological
advance over the direct predecessors; do not claim that the literature is complete.''' + text[end:]
text += '''
### 13.10 Mandatory additions from the independent audit

- Aksoy & Wen, *Planning and Control for Deformable Linear Object Manipulation*,
  [arXiv:2503.04007](https://arxiv.org/abs/2503.04007). Direct lab predecessor:
  real-to-sim identification, simulation-based local CBF control and real DLO tests.
- Anatoliotakis, Koustoumpardis & Moustakas, *A Framework for Digital Twin-based
  Robotic Cloth Manipulation*, 2025, [doi:10.1007/s10846-025-02317-1](https://doi.org/10.1007/s10846-025-02317-1).
- Bonci et al., *Human-Robot Co-Transport of Flexible Materials Using Deformation
  Constraints*, ETFA 2024, [doi:10.1109/ETFA61755.2024.10711132](https://doi.org/10.1109/ETFA61755.2024.10711132).
- J. Li et al., *Online Safety Filter for Deformable Object Manipulation with
  Horizon Agnostic Neural Operators*, [arXiv:2605.01069](https://arxiv.org/abs/2605.01069).
  Its reported tasks are fluids in simulation, not a validated cloth-hardware baseline.
- Kruse, Radke & Wen, *Human-Robot Collaborative Handling of Highly Deformable
  Materials*, ACC 2017, [author page](https://john-wen.com/publications/human-robot-collaborative-handling-highly-deformable-materials).

The source inventory in the audit package records 133 original URLs, including
retrieval failures. A reachable URL is not verification of every claim; unresolved
items must not support final claims without a verified primary source.
'''
stage(name, text)

name = 'docs/fabric-analysis-procedure.md'
text = (SOURCE/name).read_text()
text = text.replace('# Analysis procedure for the RA-L paper\n', '# Analysis procedure for the RA-L paper\n\n'+
    '> **Audit override (25 November):** Read [the corrected protocol](fabric-paper-audit-protocol-2026-11-25.md) first.\n'+
    '> The protocol was written after inspecting results; all existing analyses are post-hoc.\n'+
    '> Apply moment-level condition/feasibility labels, directional calibration and documented exclusions.\n'+
    '> CBF-on contact is not itself CBF algorithm failure; formal safety guarantees remain outside scope.\n', 1)
start, end = text.index('## 7. Episode classification'), text.index('## 8. Hardware analyses')
text = text[:start] + '## 7. Episode descriptions\n\n' + protocol[protocol.index('## A2:'):protocol.index('## A3:')] + '\n---\n\n' + text[end:]
start, end = text.index('## 10. Statistics'), text.index('## 11. Code layout')
text = text[:start] + '## 10. Statistical reporting\n\n' + protocol[protocol.index('## Statistical reporting'):]+ '\n---\n\n' + text[end:]
text = text.replace('Split-conformal margin: on box_1 runs, the 95th percentile',
                    'Empirical frame-quantile offset (no conformal guarantee): on box_1 runs, the 95th percentile')
text = text.replace('solve the CBF QP again with the box faces as hard constraints',
                    'only if the full historical matrices and bounds can be reconstructed, solve the local CBF QP again with the box faces as hard constraints')
text = text.replace('Infeasible inside the boxes → reach-limited\n     confirmed; feasible → a workspace-aware CBF would have found a motion.',
                    'Infeasibility concerns that local model only; feasibility is not proof that a physical contact would have been avoided. Historical matrices are not logged, so this test is currently unavailable.')
text += '\n\n## 14. Current binding corrections\n\n'+protocol[protocol.index('## Measurement and sampling'):]
stage(name, text)

for name in ['docs/fabric-sim-evaluation-report.md', 'docs/fabric-state-estimation-research.md',
             'docs/fabric-state-estimation-progress-report.md', 'docs/fabric-learning-methods-report.md']:
    text = (SOURCE/name).read_text()
    lines = text.splitlines(keepends=True)
    stage(name, lines[0]+'\n> **Historical document:** For the post-hardware paper use the '
          '[audited claims](fabric-paper-audit-claims-2026-11-25.md) and '
          '[corrected protocol](fabric-paper-audit-protocol-2026-11-25.md). '
          'Simulation findings here do not establish hardware safety or general material identification.\n\n'+''.join(lines[1:]))

name = 'experiments/hardware/analysis/README.md'
text = (SOURCE/name).read_text()
text += '\n\n## Independent scientific audit - 25 November 2026\n\n'+\
    'Read `docs/fabric-paper-audit-claims-2026-11-25.md` and `docs/fabric-paper-audit-protocol-2026-11-25.md`. '\
    'Historical outputs require regeneration after the attached code corrections. '\
    'A6 retained stale M7 values in all 47 rows; the disabled-guard value becomes zero. '\
    'The A2 aggregate previously summarized primary, while the paper quoted primary_strict. '\
    'E5 has four fitted cases and 24 replay trajectories. '\
    'Future-grip prediction is conditional replay. The frame quantile is empirical, not a conformal guarantee.\n'
text += '\nOperator-context revision: follow `docs/moment_review_protocol.md`. Review all recorded time, '+\
    'including intentional guard-off slip, post-slip intervals, human-imposed infeasibility, '+\
    'workspace/span/speed restrictions and tracking state. Use D1/D5 as candidate directional '+\
    'material-calibration cases after pre-fit checks; D3/combined are separate robustness cases. '+\
    'No shear identification claim. Do not reassign old counts before the review.\n'
stage(name, text)

# Patch statistical routines without requiring a newer SciPy API.
name = 'experiments/hardware/analysis/stats_primary.py'
text = (SOURCE/name).read_text()
text = text.replace('from itertools import product', 'from itertools import product, combinations\nfrom scipy.stats import rankdata')
start, end = text.index('def hodges_lehmann'), text.index('\ndef compare', text.index('def hodges_lehmann'))
text = text[:start] + '''def hodges_lehmann(x, y, alpha=.05):
    """Descriptive shift and percentile bootstrap CI; not an exact small-n interval."""
    x, y = np.asarray(x, float), np.asarray(y, float)
    rng = np.random.default_rng(20261125)
    bx = rng.choice(x, (10000, len(x)))
    by = rng.choice(y, (10000, len(y)))
    shifts = np.median((bx[:, :, None]-by[:, None, :]).reshape(10000, -1), axis=1)
    return float(np.median(x[:, None]-y)), [float(v) for v in np.quantile(shifts, [alpha/2, 1-alpha/2])]


def tie_aware_rank_p(x, y):
    """Exhaustive run-label permutation with average ranks for ties."""
    ranks = 2*rankdata(np.r_[x, y])
    observed = ranks[:len(x)].sum()
    center = len(x)*(len(x)+len(y)+1)
    scores = [ranks[list(ids)].sum() for ids in combinations(range(len(ranks)), len(x))]
    return float(np.mean(np.abs(np.asarray(scores)-center) >= abs(observed-center)-1e-9))

''' + text[end:]
text = text.replace('p=float(u.pvalue), hodges_lehmann_on_minus_off=hl, hl_ci95=ci',
                    "p=tie_aware_rank_p(on, off), inference='exploratory association; exchangeability unestablished', "
                    "hodges_lehmann_on_minus_off=hl, hl_ci95=ci, hl_ci_method='percentile bootstrap; small-n exploratory')")
# Replace the previous line's final parenthesis once (the old return already closes it).
text = text.replace("small-n exploratory')))", "small-n exploratory')")
text = text.replace("small-n exploratory'))", "small-n exploratory')")
text = text.replace("method='exact'", "method='asymptotic'")
text = text.replace('exact CI from the pairwise', 'bootstrap CI from the pairwise')
text = text.replace('exact, from the pairwise\ndifferences', 'percentile bootstrap over runs')
stage(name, text)

name = 'experiments/hardware/analysis/a2_attribution.py'
text = (SOURCE/name).read_text()
text = text.replace("cs = [r for r in sel if r['primary'] == c]", "cs = [r for r in sel if r['primary_strict'] == c]")
text = text.replace('cls=c, episodes=len(cs),', "cls=c, classification_column='primary_strict', evidence='association_only_not_physical_infeasibility', episodes=len(cs),")
stage(name, text)

name = 'experiments/hardware/analysis/a1_contact.py'
text = (SOURCE/name).read_text()
text = text.replace("summary = dict(labelled=len(merged)", "summary = dict(population_accuracy_estimable=False, "
                    "sampling='case-control flagged/control selection; decidable subset', labels_provisional=all('claude' in m['labeller'].lower() for m in merged), labelled=len(merged)")
text = text.replace('precision=tp / max(tp + fp, 1), recall=tp / max(tp + fn, 1),',
                    'decidable_sample_precision=tp / max(tp + fp, 1), decidable_sample_recall=tp / max(tp + fn, 1),')
stage(name, text)

name = 'experiments/hardware/analysis/provenance.py'
text = (SOURCE/name).read_text()
text = text.replace('import json', 'import json\nimport re')
text = text.replace("(out_dir / 'provenance.json').write_text(json.dumps(record, indent=1))", '''# Preserve a per-step record; retain the legacy latest-record location.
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
    (out_dir / 'provenance.json').write_text(json.dumps(record, indent=1))''')
stage(name, text)

name = 'experiments/hardware/analysis/a3_drift.py'
text = (SOURCE/name).read_text()
text = text.replace('split-conformal margin:', 'empirical frame-quantile offset (no conformal guarantee):')
text = text.replace("res = dict(train='E3 box_1 (CBF on and off)', train_frames=n, margin_add_m=q,",
                    "res = dict(method='empirical_frame_quantile', formal_conformal_guarantee=False, "
                    "calibration_runs=len(train), finite_95pct_run_max_split_conformal_possible=len(train) >= 19, "
                    "train='E3 box_1 (CBF on and off)', train_frames=n, margin_add_m=q,")
text = text.replace("note='twin clearance - margin_add covers 95 % of real clearance (frame level; frames are not exchangeable '",
                    "note='Empirical offset only. No distribution-free or closed-loop guarantee. Frames are not exchangeable '")
stage(name, text)

name = 'scripts/hw/prediction_eval.py'
text = (SOURCE/name).read_text()
text = text.replace('free-run it on the recorded grips (60 Hz)',
                    'free-run it on the selected boundary inputs (60 Hz; recorded mode knows future grips)')
index = text.index('def evaluate(')
helper = '''def origin_grips(c_ns, corners, origin_ns, target_ns, mode):
    """Input baseline using only samples at/before the origin unless mode is recorded.

    Holding/extrapolating all four grips is causal at the delayed twin timestamp,
    not an end-to-end wall-clock forecast with sensor/estimator latency removed.
    """
    if mode == 'recorded':
        j = int(np.argmin(np.abs(c_ns-target_ns)))
        return corners[j]
    i = int(np.searchsorted(c_ns, origin_ns, side='right'))-1
    if i < 0:
        raise ValueError('No boundary sample available at prediction origin')
    if mode == 'hold' or i == 0:
        return corners[i].copy()
    if mode != 'constant_velocity':
        raise ValueError('Unknown future grip mode')
    j = max(0, int(np.searchsorted(c_ns, origin_ns-int(.2e9), side='right'))-1)
    dt = (int(c_ns[i])-int(c_ns[j]))/1e9
    velocity = (corners[i]-corners[j])/dt if dt > 0 else np.zeros_like(corners[i])
    return corners[i]+velocity*((int(target_ns)-int(origin_ns))/1e9)


'''
text = text[:index] + helper + text[index:]
text = text.replace('cloth.step(corners[j])', "cloth.step(origin_grips(c_ns, corners, t0, int(c_ns[j]), a.future_grips))")
text = text.replace('return dict(run=str(run), config=str(config),',
                    "return dict(run=str(run), config=str(config), future_grips=a.future_grips, "
                    "uses_recorded_future_inputs=a.future_grips == 'recorded', "
                    "live_is_future_measurement_reference=True, "
                    "window_policy='entire_recording_not_deadman_gated',")
text = text.replace("ap.add_argument('--tag',", "ap.add_argument('--future-grips', choices=['recorded', 'hold', 'constant_velocity'], default='recorded', "
                    "help='recorded is oracle boundary-input replay; other modes use samples at the origin only')\n    ap.add_argument('--tag',")
text = text.replace('a = ap.parse_args()\n', "a = ap.parse_args()\n    if a.future_grips != 'recorded' and not a.tag:\n        a.tag = a.future_grips\n")
stage(name, text)

patch = []
for relative, (old, new) in changed.items():
    patch.extend(difflib.unified_diff(old.splitlines(keepends=True), new.splitlines(keepends=True),
                                    fromfile='a/'+relative if old else '/dev/null', tofile='b/'+relative))
(OUT/'oarbots_scientific_corrections.patch').write_text(''.join(patch))
print(f'Staged {len(changed)} files; original oarbots repository was not modified.')

