# Time-resolved hardware and simulation review

**Revision 2 - 25 November 2026, following the operator's experimental clarification**

This protocol supersedes whole-run success/failure interpretations in the first
audit. A recording is a container of changing conditions, not a single trial
state. Evaluate the system at each supported timestamp, group related moments
into episodes for interpretation, and retain recording/session clusters for
statistical uncertainty. This does not make consecutive frames independent trials.

## 1. Paper objective and experimental interpretation

The proposed contribution is a system for collaborative manipulation of a 2D
deformable sheet, integrating effective material calibration, obstacle avoidance
and geometric stretch limitation. A human provides boundary motion that the
robots do not control. Successful robot behavior must therefore be evaluated
under the available authority and active constraints at that moment.

The operator reports two important mechanisms:

1. Some CBF-on contacts occurred when the human imposed boundary motion that the
   robots could not counter within the available workspace/span constraints.
2. Guard-off tests intentionally exposed excessive pulling and eventual release
   of a corner from a gripper. These are ablation outcomes demonstrating the
   intended role of stretch protection, rather than normal full-system trials.

Use this first-hand account to guide review and annotate the relevant intervals.
Do not manufacture exact event times or assume that every CBF-on contact has
the same mechanism. Link each numerical assignment to a log, image/clip,
operator annotation or reconstructed constraint check, with an evidence level.

## 2. Cover the entire recording inventory

Start from every recording directory, including development recordings, short
starts, calibration, nominal operation, ablations, tracking dropouts, recovery,
idle tails and recordings not present in the frozen 73-entry catalogue.
`review/run_inventory.csv` inventories the 90 top-level data directories found
under `/home/taha/fabric_hw_data` during this revision. This is an inventory,
not a declaration that all 90 are usable independent transport tests.

For every recording, partition the recorded interval into reviewed intervals
whose union covers its timestamp support. Mark gaps or unreviewable periods
explicitly. The initial `review/interval_review.csv` contains one **unreviewed**
coverage row per recording; split those rows as the review proceeds. A blank
value means unknown, never disabled/healthy/no contact. Keep both absolute time
and time relative to the bag start. Distinguish capture time, model state time,
command issue time and arm response time during alignment.

Avoid double counting duplicated streams or overlapping recordings of the same
physical episode. Record the canonical recording or duplicate-of relation. The
union of recording time is not automatically a sum of independent trial time.

## 3. Use multiple condition axes at every moment

| Axis | Required labels or signals | Review requirement |
| --- | --- | --- |
| Data integrity | valid / unusable / unknown; missing, corrupt or misaligned channels | Distinguish corrupt records from genuine runtime faults |
| Activity | setup, idle, warm-up, transport, deliberate stress/ablation, recovery | Determine from logs/video; a run name alone is insufficient |
| Grasp topology | four corners held, slip onset, detached corner, regrasp, unknown | Split at confirmed slip; later four-grip cloth metrics are inapplicable until restored |
| Calibration state | reference/nominal, distorted, fitted; fit ID and application time | “No warm-up in this run” does not imply uncalibrated if an earlier fit is still active |
| Module configuration | CBF/guard/correction/estimator enabled or disabled | Use actual runtime transitions; retain intended configuration separately |
| Command authority | commands enabled, deadman, stop, deliberate zero command | Distinguish safety stop, missing-input stop and operator release |
| CBF behavior | not evaluated, evaluated without intervention, intervening, relaxed/infeasible local constraints, numerical solver failure | Enabled is not the same as active; relaxation is not a numerical failure |
| Stretch limitation | disabled, enabled inactive, changing command, constraint binding, unable to satisfy span limits | Distinguish guard projection from subsequent speed caps |
| Tracking | each hand valid, age/visibility, coasted, lost, jump, unknown | Use raw hand observations and timestamps before twin reach clamping |
| Human motion | speed, acceleration, approach direction, model-bound exceedance | Fast motion alone does not prove unavoidability; retain continuous values |
| Robot authority | workspace/box face, joint limit, speed/rate cap, command delivery | Distinguish a MoveIt-checked box from an actual joint/workspace infeasibility certificate |
| Outcomes | observed clearance, contact proxy, confirmed contact, span excess, slip, tracking loss | Keep measurement and interpretation separate |

Preserve all concurrent flags. One interval may simultaneously contain a human
pull, a binding span constraint, workspace clipping, CBF relaxation and contact.
If a primary category is needed for a plot, publish the precedence rule and show
the overlapping labels too. Never silently assign all mixed cases to one module.

## 4. Distinguish events from responsibility

| Situation | Evaluation category | What it does and does not establish |
| --- | --- | --- |
| Human-imposed motion cannot be countered while respecting current workspace and span constraints | Infeasible under stated constraints, with evidence level | A contact need not be an algorithmic CBF failure; state the constraints and evidence |
| CBF requests clearance motion but the span guard restricts it | Competing clearance/span constraints | A legitimate protection-priority trade-off; may be feasible through a different joint command, so establish feasibility separately |
| Robot at a limiting face, joint/rate or speed cap | Authority-limited interval | Report whether the applied command was limited, and by which constraint |
| Missing/coasted/jumping hands | Input-degraded interval | Assess tracking/stop behavior separately from healthy-input control |
| Guard intentionally disabled, excessive pulling followed by slip | Guard-off ablation with grasp-loss event | Relevant positive evidence for the guard's role when confirmed; not a full-system CBF failure |
| Contact with valid inputs, intact grasps and no established limiting mechanism | Unresolved or candidate model/control shortfall | Investigate; do not discard or automatically call it unavoidable |
| Numerical QP failure | Solver failure | A distinct computational event, not synonymous with “constraints infeasible” |
| Record corrupt or protocol/channel identity unrecoverable | Invalid for specified analyses | Exclude only the affected interval/metric unless the whole record is unusable |

**Evidence levels for “no solution”:**

- `verified_for_stated_model`: a reproducible joint feasibility check with the
  relevant clearance, span, workspace, speed/rate and boundary-motion constraints;
  its certificate applies to that model, horizon and uncertainty assumptions.
- `verified_geometric_necessity`: a necessary-condition argument showing why
  the stated boundary positions and allowed robot/grasp region cannot satisfy
  the specified geometry; retain the derivation and tolerances.
- `operator_assessed`: first-hand account with annotated footage/observations.
- `log_consistent`: relaxation and limiting signals support the explanation,
  but alternative feasible commands have not been ruled out.
- `unknown`: insufficient evidence.

Do not silently turn `operator_assessed` or `log_consistent` into a mathematical
proof. Conversely, do not count a properly supported infeasible episode as a
CBF algorithm failure. Report such intervals as operating-envelope/authority
limitations and retain their observed outcomes in the overall time accounting.

## 5. Guard-off slip review

For each intentional guard-off test, annotate:

1. Module/fit configuration and start of meaningful manipulation.
2. Intact-grasp interval, raw grip spans, CBF intervention and applied arm motion.
3. First reliable evidence of slip, with a timing uncertainty interval.
4. Detached-grasp interval, stopping/recovery behavior and any later regrasp.

Evaluate avoidance/span behavior only against the assumptions actually satisfied
in each interval. Once a robot loses a material corner, its tool pose no longer
specifies that cloth boundary. Do not keep treating it as a pinned corner when
scoring four-grip model accuracy or normal controller performance. Preserve the
slip event itself as an ablation outcome; it is not a reason to erase the test.
The operator's report establishes experimental intent; video/log review should
locate the event before quantifying the causal sequence.

## 6. Exclusion policy

Use a separate ledger recording recording ID, start/end, affected metric,
reason, evidence, reviewer, review date and keep/exclude decision.

- Exclude corrupt/truncated files only where required channels cannot be recovered.
- Mark wrong configuration or an unfinished start as unusable for its intended
  comparison if the actual condition cannot be established. A known deliberate
  disabled-module condition remains a valid ablation.
- Ignore zero meaningful-task exposure in efficacy estimates, while counting it
  as setup/idle in the inventory. Define any minimum exposure threshold by the
  task and metric before using outcomes to select records; report sensitivity.
- A short recording that captures a meaningful slip or limiting event can still
  support that event analysis. Shortness alone is not a universal invalidity rule.
- Genuine tracking loss, limits and infeasibility are operating conditions,
  not recording errors. They leave the relevant normal-condition denominator
  but remain in their own strata and total coverage accounting.
- Do not discard an otherwise valid adverse result because it conflicts with a
  desired contribution. Revise a claim if valid evidence contradicts it.

Prefer interval-level exclusions over discarding usable parts of a recording.
Freeze this ledger before recomputing performance. Keep a sensitivity analysis
including review-disputed intervals. Preserve all original records.

## 7. Directional material calibration; shear outside scope

Evaluate **effective stretch and bending parameters at a fixed solver/mesh**.
The task is to correct visible deformation mismatch in the informative
direction, rather than recover every parameter from every possible start.

| Parameter/test | Eligible starting state, established before fitting | Expected corrective direction | Primary check |
| --- | --- | --- | --- |
| Stretch | Twin visibly more extensible than the nearly inextensible reference under the same boundary motion | Increase effective stretch stiffness / reduce compliance | Reduce extension and geometric discrepancy on held-out informative motion without adverse span/clearance behavior |
| Bending | Twin too resistant to bending, with less sag/curvature than the reference in a resolvable excitation | Increase bending deformation, usually by **decreasing bending stiffness** | Recover the reference shape/curvature and held-out geometric behavior within the discretization/measurement floor |
| Already stiff/inextensible stretch regime | Stretch response indistinguishable at the chosen excitation and noise | Report a bound or non-identifiable plateau | Useful negative/control condition, not a primary recovery failure |
| Already very compliant bending regime | Further compliance produces no mesh-resolvable difference | Report resolution/sensitivity limit | Useful negative/control condition, not a primary recovery failure |
| Hand-height distortion | Boundary calibration error, not a material-only distortion | Separate nuisance/robustness analysis | Do not pool into isolated material-recovery success/failure |
| Combined distortion | Multiple unknowns changed | Separate joint-robustness case | Do not attribute outcome solely to stretch or bend |

“Bend more” describes deformation. A larger bending-stiffness coefficient normally
resists bending. Verify the solver parameter convention in the configuration
before assigning an expected coefficient direction. This revision does not
assert a universal identifiability theorem from finite mesh resolution alone;
eligibility requires a measurable pre-fit mismatch in the actual test.

The existing case definitions make D1 (`stretch=0.8`) a candidate overly
stretchy-twin test and D5 (`bend=30`) a candidate overly stiff-bending test.
Confirm their pre-fit deformation before including them in the directional
primary analysis. D3 and combined stay in separate nuisance/robustness tables.
Shear is removed from the paper's identification claims and primary metrics;
retain its existing fixed setting/configuration for reproducibility.

Use raw recorded boundary observations, hold solver/mesh/camera settings fixed,
and compare before/after on the same informative intervals. Select eligibility
from distortion intent plus pre-fit deformation/sensitivity, **not** from whether
the fit eventually succeeds. An eligible directional fit that fails remains a
failure case. Nearly inextensible material often identifies an effective lower
stiffness bound or geometry-equivalent range rather than a unique material modulus.

For each fit, report pre-fit mismatch, coefficient/shape change, calibration
cost, held-out error, uncertainty/resolution floor and resulting controller
behavior. Different trajectories using the same fitted coefficients do not
constitute independent repeated fits. The former all-E5 pooled test does not
answer this directional material-calibration question.

## 8. Outputs and statistical reporting

Produce a complete aligned time table, its reviewed intervals, event records,
the exclusion ledger and a feature dictionary with units and age limits.
Report time-weighted exposure and outcomes within the relevant states:

- nominal valid four-grip transport, separated by fit/module configuration;
- feasible-and-authorized operation where feasibility is established;
- assessed/verified infeasible human-boundary inputs;
- clearance/span conflicts and workspace/speed/rate limits;
- degraded tracking, deliberate ablation, slip/post-slip, warm-up and idle;
- invalid/unreviewable time and unobserved gaps.

Show conditional controller performance **and** the prevalence of each operating
condition. These answer different questions. Do not label all contact as CBF
failure, or all constrained contact as proven unavoidable. Preserve uncertain
labels and mixed mechanisms. Keep time/episode evaluation separate from the
recording/session/fit units used for confidence intervals; pool moments for
description but use clustered/block resampling, not independent-frame tests.

Old run-level counts and A2 class counts remain historical descriptors until
this review is complete. This revision adds the review framework and templates;
it does not retroactively supply reviewed timestamps, confirmed slip events,
directional fit success rates, or a new CBF-failure rate.
