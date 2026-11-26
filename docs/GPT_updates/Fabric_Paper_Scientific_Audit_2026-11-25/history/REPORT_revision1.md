# Scientific audit of the fabric transport paper

**Taha Bekar | 25 November 2026 | Evidence reviewed before the current simulation reruns finish**

## Conclusion

**The architecture is scientifically coherent, and several empirical results
are credible. The current proposal and analysis narrative are not yet coherent
enough to submit unchanged.** The largest problems concern what the measurements
mean, which observations are independent, and how much causality or safety is
being inferred from logs. They do not imply that the experiments were worthless
or that the central bibliography was fabricated.

There is a defensible, narrower paper: a reproducible evaluation of a
perception-corrected physics twin and predictive clearance filter for human-led
sheet transport, including successful reductions in a measured collision proxy
and explicit failure/transfer limitations. The current data do not establish a
physical safety guarantee, a generally reliable warm-up identification method,
force-limited hardware handling, an independently validated full-sheet state, or
a new general concept of simulation-based deformable control.

**I would keep the hardware dataset, restrict the claims, finish the high-value
offline checks below, and make the submission decision from the frozen results.**
No new hardware is assumed in this recommendation. Whether that narrower result
meets RA-L's novelty threshold remains a substantive reviewer/coauthor question.
The deadline is not evidence that the missing claims have been established.

## What I examined and changed

I reviewed the proposal PDF *RA-L paper after the hardware tests*, the paper
plan and analysis procedure, the A1-A8 analysis implementations, shared loaders,
metrics, catalogue and statistics, their saved tables/JSON outputs, and relevant
controller, guard, prediction and simulation code. I checked the earlier
simulation report against its stated design and limitations. I checked all
133 distinct source URLs in the paper plan and read/search-checked primary work
for the main overlap questions. The separate literature review records scope
and unresolved sources.

The reviewed `oarbots` HEAD was `4d9397edd8f0d8adcf097bc25e9f5808b6ae4c74`;
simulation HEAD was `38d3a9893ca6ef0033110a78449a5a5ee58f258d`;
fabric-simulator HEAD was `7a65557e30c9375ac3192d9efef22e19c1ecd31b`.
The latter two already contained uncommitted work when I started. I preserved it.

**Access limitation:** this session can read all three repositories but can write
only to the simulation checkout. Consequently, the live `oarbots` files have
not been edited. Their revised versions and an apply-ready patch are included
under `oarbots_updates/`. The patch passed `git apply --check` against the
reviewed repository. Do not mistake staged changes for already deployed changes.

Completed in the writable checkout:

- Added `tools/audit_fabric_paper.py`: a CPU-only, read-only reanalysis of existing
  results and cached measurements; it does not start ROS or a GPU job.
- Regenerated tie-aware E3 association statistics, inclusion sensitivity,
  descriptive episode tables, fit-level warm-up summaries, reconciled A6 activity,
  E4-specific layer comparisons, run-level margin checks, cross-camera correlation
  checks and denominator sensitivity. Results are under `results/`.
- Added seven regression checks for tied permutations, finite-sample conformal
  ranks, stratum allocations, timestamp weighting and signed-bias interpretation.
- Prepared revised claims, a binding protocol addendum, literature review,
  source inventory and blank independent contact-review form.

Prepared for `oarbots` (15 files; **not applied**):

| Change | Purpose |
| --- | --- |
| Paper-plan summary, evidence boundary and contributions revised; historical text marked | Remove contradictory first-pass claims from the authoritative narrative |
| Analysis procedure plus two new audit documents | Separate proxies from truth, descriptions from causes, and post-hoc tests from preregistration |
| Historical notices on simulation, research, progress and learning reports; analysis README updated | Prevent older findings being presented as current hardware evidence |
| `stats_primary.py` | Tie-aware exhaustive run-label permutation; label bootstrap shift intervals accurately rather than as universally exact small-sample intervals |
| `a2_attribution.py` | Make class aggregation use `primary_strict`, matching the counts the paper quotes; mark causal limits |
| `a1_contact.py` | Mark provisional labels and case-control sampling; avoid naming sampled decidable-label results as population accuracy |
| `a3_drift.py` | Label the existing margin as empirical and explicitly withhold a conformal guarantee |
| `prediction_eval.py` | Record future-input leakage and offer held/constant-velocity boundary inputs using samples only at the prediction origin |
| `provenance.py` | Hash source/config contents and retain per-step provenance instead of only an overwritten last-step record |

## Results that survive the challenge

### 1. CBF association: strong signal, narrower endpoint

The retained E3 data reproduce the headline counts:

| Endpoint | CBF on, n=9 | CBF off, n=9 | Interpretation |
| --- | --- | --- | --- |
| Any depth-in-prism event | 4/9 | 9/9 | Observed risk difference -55.6 percentage points; Fisher p=0.0294 |
| Proxy frames, median per run | 0 | 147 | Tie-aware pooled permutation p=0.0000823 |
| Proxy-frame fraction, median | 0% | 14.3% | Tie-aware pooled permutation p=0.000165 |
| Observed capsule-clearance p5, median | +3.07 cm | -11.14 cm | Difference of medians +14.21 cm; a distinct quantity from the old +20.9 cm Hodges-Lehmann shift |

Stratifying the permutation by obstacle retains the association: p=0.000340
for frame counts, p=0.000794 for frame fraction and p=0.000113 for clearance.
These calculations handle the tied zero counts correctly. They remain
**exploratory associations under an exchangeability assumption**, not randomized
causal evidence. Interleaving helps but does not remove drift, operator adaptation,
different paths, different approach directions or condition-dependent exposure.
The three post-hoc hypotheses are not a preregistered confirmatory family.

The excluded early run `live_161421` has measurable motion and no proxy event.
Including it gives 4/10 versus 9/9 (Fisher p=0.0108), so the direction does not
depend on this exclusion. The restarted `live_162228` has no enabled, valid
depth exposure in the existing frame cache. This sensitivity supports the
association; it does not validate the original post-hoc exclusion policy.

**Required wording:** “Filtering was associated with fewer depth-in-prism
events and larger observed capsule clearance in this session.” Do not call
the endpoint verified physical contact or report p<0.001 for the binary 4/9
versus 9/9 comparison. The latter is the wrong test/result pairing in the
older claims table.

### 2. Calibration helps as a configuration bundle; warm-up recovery is mixed

The existing paired model-only replay reports the new configuration better
than the old nominal configuration on all 24 tested recordings (18 E3 plus
six from 20 November). That is meaningful evidence on recorded inputs.
However, point grips, self-contact, bending, stretch and other settings changed
together. It establishes a bundle effect, not “the stretch fit alone closes
the gap.” A near-zero signed median is also not low absolute surface error.

The E5 replay contains **four fitted distortion cases**, evaluated on 24
trajectories. Its pooled robust-RMS change is only -0.12 mm, with the existing
trajectory bootstrap interval spanning zero. Fit-level summaries are:

| Fitted case | Test trajectories | Median fitted-minus-distorted robust RMS | p95 absolute residual change |
| --- | --- | --- | --- |
| D1: stretch distortion | 5 | -0.10 mm | -0.65 mm |
| D5: stiff bend | 6 | -0.50 mm | -5.12 mm |
| D3: hand height | 7 | **+0.94 mm** | **+10.13 mm** |
| Combined | 6 | -0.43 mm | -1.32 mm |

The seven D3 trajectories are seven tests of one resulting fit, not seven
independent identification attempts. The same distinction applies to the
other cases. Short-warm-up reliability cannot be claimed from n=24 independent
fits. Local sensitivity under independent 20 mm point noise also does not prove
global identifiability or uniquely diagnose the staged optimizer's failure.
Profile the coupled hand-height/stretch objective before making that claim.

### 3. Depth residuals track the clearance discrepancy, including across cameras

I repeated the association after taking residuals from one camera and clearance
from the other. Across 47 runs, Pearson r is approximately 0.819 in one direction
and 0.835 in the other. Within E3's 18 runs it is approximately 0.883 and 0.927.
Thus, the relationship does not disappear merely by separating depth cameras.

This is useful evidence for an online monitoring hypothesis. It is not proof
of an independent truth signal or a prospective warning: both cameras share
world registration, obstacle geometry, twin state and session conditions.
Residual and distance error also have a structural geometric relationship.
Test warning lead time and false alarms on held-out time/fit blocks; do not
present an in-sample correlation as a calibrated safety detector.

### 4. Visual correction has a small measured benefit, with unresolved replay limits

The saved A7 analysis reports a median paired robust-RMS improvement of about
1.21 mm, with improvement in 45/47 runs; the withheld Silver camera improves
in 20/21. This is more persuasive than scoring only on assimilated cameras.
The paired median change differs from subtracting the marginal medians
(33.3 and 31.4 mm); use the right quantity and label it.

The corrected replay differs from the live particle state by a median mean
distance of 8.46 mm, up to 30.44 mm. That is a different metric from residual
gain, so their magnitudes are not directly comparable. Nevertheless, the
reproduction criterion was not met. Similar scalar depth scores and p=0.63
do not establish replay equivalence. Report the benefit as conditional replay
evidence until internal state and timing fidelity are checked. It does not
show that toggling correction would have improved real closed-loop safety.

## Material problems in the existing interpretation

| Claim or assumption | Audit finding | Correction |
| --- | --- | --- |
| Depth is independent ground truth for the whole sheet | Only visible, selected surface samples are recorded; correspondence, registration and occlusion remain | “Depth reference on observed surface”; report coverage and geometric uncertainty |
| M1 is real minimum clearance | It is the third-smallest point distance to a fitted capsule, usually conditional on >=50 points | Separate observed capsule clearance from prism contact and unobserved whole-sheet clearance |
| M2 counts are a strict lower bound on contact | Top contact can be missed; segmentation/calibration errors can also create positives | Keep “proxy”; a one-sided mathematical lower bound is not established |
| A1 confirms contact | All current labels are `claude-visual-blind-provisional`; most tall-box crops are undecidable | Independent human clip review or proxy-only framing; do not treat AI labels as validation truth |
| A1 precision/recall are population accuracy | Flagged/control case-control sampling and decidable-only filtering bias these summaries | Report sampled agreement and uncertainty, without unweighted population accuracy claims |
| “No solution” explains 216 episodes | Relaxed model rows plus a co-occurring limit do not establish physical/global infeasibility | “Relaxation with another limit”; preserve overlapping mechanisms and count all events in overall outcomes |
| Episode table matches the quoted classes | The file aggregates `primary` (229 relaxation cases), while the narrative quotes `primary_strict` (216) | Select the class column explicitly and regenerate tables |
| Guard action/conflict is fully disentangled from speed limiting | A6 still uses stale M7 values in all 47 rows; M9's vector difference includes all post-CBF changes | Reconcile A6 and log/reconstruct each actual transformation before making mechanism claims |
| CBF-only clearance vs both-on shows the layer trade-off generally | E4 guard-off n=3 was compared with 35 heterogeneous both-on runs | Compare E4's own n=2 both-on runs; treat all layer effects descriptively |
| More hand speed causes failures; ~8 cm/s is safe | The first-pass estimate failed its own observational check; centered features use future samples | No hardware speed guarantee; evaluate direction, approach rate and causal warning features on held-out data |
| A8 tests deployable prediction | It drives the rollout with measured future grips and starts across the entire recording | Label oracle-input conditional dynamics; run the new causal-input options and motion-window scoring |
| An 11.7 cm “split-conformal” margin gives 95% safety | Frames are dependent, calibration/test obstacles shift, and coverage fails on box_2 | Empirical offset only; no conformal or closed-loop guarantee |
| Grip span bounds physical pull or local strain | Endpoint distance is not local membrane strain/tension; F/T sign/scale validity is open | Hardware span results only; qualify simulated pull by the plant model |
| The CBF guarantees full-twin safety | Its source explicitly limits scope to a linearized coarse prediction; guard/caps/bridge modify commands | No full-twin or physical invariance guarantee is established |
| 60 Hz is a certified real-time loop | CBF is 15 Hz; frame p95 can exceed 16.7 ms; sensor/estimator delays are substantial | State nominal and observed rates, deadline misses and end-to-end ages separately |

### The E4 comparison changes materially when kept within its experiment

| E4 condition | Runs | Median span p95 minus rest, Blue/Silver | Median observed clearance p5 | Median proxy frames |
| --- | --- | --- | --- | --- |
| Guard off | 3 | -2.72 / -3.30 cm | -0.92 cm | 17 |
| Guard on | 2 | -4.46 / -6.73 cm | -7.69 cm | 91.5 |

The guard-on trajectories had more slack and worse observed clearance in this
small dataset. This is compatible with a trade-off but does not establish that
the guard caused the clearance loss; motion/task confounds remain. The earlier
pooled “both” row (+5.6 cm clearance) is not an E4 matched comparison. “CBF
alone keeps clearance” is also inconsistent with its proxy events and negative
p5. The corrected disabled-guard activity is zero, versus the stale 28.1%.

### The margin is much weaker than the frame coverage suggests

The historical 11.7 cm offset gives approximately 86.3% frame coverage on
box_2. On the stricter “all observed frames in the run are covered” endpoint,
it covers only **1/8 box_2 runs**, **0/5 E4 runs** and **10/24 E5 runs**.
That is not an estimate of physical safe-run probability: invisible surfaces
and feedback effects remain untested.

For standard 95% split conformal using one maximum-error score per run, the
rank is ceil((n+1)*0.95). With ten box_1 calibration runs that is rank 11,
requiring an infinite bound. At least 19 exchangeable runs are required for
any finite nonrandomized bound at this level. The illustrative 90% rank gives
25.3 cm on these ten maxima; it is **not** a recommended controller setting
and has no validated transfer guarantee. Increasing a clearance margin can
also make the constrained control problem less feasible.

## Literature, novelty and source integrity

The most consequential omission is Aksoy & Wen's 2025/26 *Planning and Control
for Deformable Linear Object Manipulation*: it already includes identification,
simulation-based CBF control and real-DLO experiments. Also add the 2025
digital-twin cloth framework by Anatoliotakis et al., deformation-constrained
co-transport by Bonci et al., the 2017 Kruse extension, and the 2026 neural-operator
safety filter. See `literature_review.md` for primary links and distinctions.

The core Aksoy 2024, CORD-SLS, DiffCP, DiffCloud, PhysTwin, GaussTwin,
Cloth-Splatting and cloth reality-gap benchmark references are genuine.
Some retrieved papers are preprints; that does not make them invalid prior art.
Different arXiv posting/conference years are not automatically errors.
Several peripheral links still need exact-source retrieval or should be removed.
I cannot honestly certify that no related work is missing from all literature.

The most defensible contribution is **the evaluated system and its transfer
limits**, not “first physics twin plus CBF,” “first calibrated safety margin,”
or “first real hardware for this general idea.” CORD-SLS has a substantially
stronger robust-control construction; the present logs do not supply a competing
certificate. A specific integration can support a systems paper, but novelty
needs a clear advance and appropriate baselines rather than a long component list.

## Remaining work using the data already recorded

| Priority | Work | Acceptance evidence | Hardware needed? |
| --- | --- | --- | --- |
| P0 | Apply reviewed patch after checking the current worktree; regenerate affected A1/A2/A3/A6/statistics outputs | One internally consistent set of tables, correct class column, zero disabled-guard activity, per-step hashes | No |
| P0 | Contact review or formally freeze proxy-only endpoint | Independent human clip labels with visibility/uncertainty, or no physical-contact claims in text/video captions | No |
| P0 | Score common fixed depth support with ungated geometric errors; quantify point/triangle and mesh-resolution error | Per-camera/run p50/p95/mean, support rejection and visibility; retained benefit under fixed support | No |
| P0 | Perturb prism/capsule registration, top height, time alignment, count threshold and persistence | The E3 effect direction and magnitude are reported across credible uncertainty ranges; no outcome-dependent threshold choice | No |
| P0 | Reconcile causal-input prediction and replay timing | Held/constant-velocity inputs, origin availability, motion-only and full-run results; full correction state or explicit replay-approximation limit | No |
| P1 | Fit-level and temporal holdout analysis | Leave-one-fit/time-block/camera checks; warning lead time, misses and false alarms, not merely pooled correlation | No |
| P1 | Separate old/new configuration factors | Same recorded raw grips, one changed model factor at a time; identified factors explicitly conditional on this dataset | No |
| P1 | Joint hand-height/stretch profile and multistart fit | Held-out motion benefit, uncertainty valleys and failure cases; no claim of material recovery without truth | No |
| P1 | Validate a simple actuator response from recorded command/joint-motion traces | Held-out response error and plausible lag/gain ranges, avoiding double-counted controller/camera delays | No |
| P2 | Frozen-hand counterfactual simulation, priority/workspace sweeps | Plant-truth outcomes and intervention-specific comparisons; label human-trajectory invariance as a modeling assumption | No |

Some missing evidence cannot be recovered from these logs: a global proof of
physical infeasibility, verified force calibration if no reference load was
recorded, unobserved sheet geometry, or outcomes on a second operator/material.
Keep those as limitations. An offline replay on fixed robot/hand trajectories
cannot establish the closed-loop hardware outcome that a different controller
would have produced.

## Advice for the simulation tests currently being rerun

I did not start, stop or modify the active simulation studies. Their completed
new results were not available for this audit's conclusions. Preserve the old
study and the new rerun as separate versions; do not overwrite raw outputs.

1. **First establish a consistent nominal plant/twin baseline.** Measure mesh,
   grip, solver, damping and collision effects. Do not treat shared-solver truth
   as an independent physical validation. Keep the fine/mismatched plant case.
2. **Prioritize R3 and R7 over a large unstructured sweep:** actual speed/response
   limits and workspace-aware filtering directly address observed failures.
   Compare identical tasks and seeds with plant-truth clearance and validated
   load measures. Include completion/progress, path deviation, stopping and slack
   so a controller cannot look safe by doing little.
3. **Retain R2 only if calibration remains a contribution.** Include the failed
   hand-height case and evaluate repeated fits, not only repeated tests of a
   single fit. Freeze a held-out motion set before tuning.
4. **Avoid double-counting lag.** The measured ~0.5 s hand-following lag is a
   property of the closed-loop task, not directly an arm's first-order time
   constant. The existing camera/twin delays, command bridge, dead time and
   plant servo already contribute latency. Fit or bound the arm response using
   command-to-motion traces, then report total simulated latency.
5. **R5 must validate descriptive labels against injected interventions**, with
   simultaneous causes and an unresolved class. It cannot retroactively certify
   the exclusive cause of a hardware event.
6. **R6 is a trade-off study**, not proof that tuning removes all failures.
   Use a manageable prespecified grid; report both clearance and stress/span.
   The >1000 N loads in the old idealized pinned-grip plant are evidence of model
   runaway under those assumptions, not measured hardware pull or material damage.

The recommended minimum set is a nominal/mismatch check, R3 speed/response,
R7 workspace/filter comparison, and a small R2 if keeping calibration central.
Large R4-R6 grids are lower priority until those analyses are sound.

## Decisions for you and Prof. Wen

| Decision | Options and consequence | Recommendation |
| --- | --- | --- |
| Main paper claim | A: empirical system evaluation with explicit limits; B: new robust-control/identification method needing stronger intervention evidence | A for this dataset and deadline |
| Contact endpoint | A: independent human clip review plus uncertainty; B: depth-proxy-only claim | A if footage is interpretable; otherwise B is scientifically valid |
| Warm-up positioning | A: failure/identifiability case study; B: main successful calibration method | A unless held-out repeated-fit tests change the result |
| “No solution” wording | A: descriptive co-occurrence; B: physical infeasibility claim requiring reconstructable constraints and a justified feasible set | A |
| Margin result | A: exploratory empirical coverage; B: formal 95% conformal/safety contribution | A; B is unsupported by the current calibration design |
| Stretch guard claim | A: measured geometry plus simulated load behavior; B: hardware force/damage guarantee | A |
| Simulation budget | A: focused nominal/R3/R7 and selected R2; B: all R1-R7 combinations | A; broaden only if the focused results expose a specific unanswered question |
| 1 December submission | A: submit a narrowed paper after P0 checks and frozen evidence; B: use a later submission for a stronger methodological result | Decide after P0 and the focused reruns, not from the deadline alone |

Suggested title: **Evaluating a Perception-Corrected Physics Twin for Human-Robot
Sheet Transport**. The narrower abstract and contribution list are in
`revised_claims.md`.

## Validation and reproduction

The audit script completed successfully on the existing CSV and cached NPZ
inputs. All seven regression tests passed. All staged Python files parse, the
staged statistical routine reproduces the independent tie-aware calculations,
the origin-only boundary helper passes a future-sample leakage check, and
`git apply --check` passed. The original repositories and raw records were not
modified by these checks.

The patch's GPU prediction modes were **not run through the full ROS/Warp stack**;
they remain to be exercised when that patch is applied. This session's Python
has no Warp package. I did not independently re-hash every large raw bag; the
new provenance explicitly records reliance on secondary caches and hashes all
used caches/tables/source files. The prior manifest verification is evidence
from the previous analysis, not a newly repeated verification by this audit.

Run the independent audit from the simulation checkout:

```bash
python3 -m unittest tools.test_paper_audit -v
python3 tools/audit_fabric_paper.py --output docs/fabric_paper_audit_20261125/results
```

Inspect and apply the staged changes when ready:

```bash
git -C /home/taha/ros2_colcon_ws/src/oarbots apply --check /media/taha/ExtermeLinux/oarbot_simulation/docs/fabric_paper_audit_20261125/oarbots_scientific_corrections.patch
git -C /home/taha/ros2_colcon_ws/src/oarbots apply /media/taha/ExtermeLinux/oarbot_simulation/docs/fabric_paper_audit_20261125/oarbots_scientific_corrections.patch
```

Then regenerate affected outputs in the project's normal environment. Applying
the patch alone does not update historical JSON/CSV results or complete the P0
scientific validation tasks.
