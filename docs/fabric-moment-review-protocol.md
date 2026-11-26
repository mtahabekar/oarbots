# Time-resolved review of the hardware recordings

**25 November 2026.** Adopted from the scientific audit (Revision 2, `docs/GPT_updates/Fabric_Paper_Scientific_Audit_2026-11-25/moment_review_protocol.md`),
which incorporates the operator's account of the experiments. Corrected against the logs on the same day; the
changes are listed in [the audit response](fabric-paper-audit-response-2026-11-25.md). The analysis procedure
([fabric-analysis-procedure.md](fabric-analysis-procedure.md)) refers here for everything that labels moments.

A recording is a container of changing conditions, not a single trial. Evaluate the system at each timestamp under
the conditions present then, group related moments into episodes for interpretation, and keep recordings, sessions
and fits as the units for statistical uncertainty. Consecutive frames are not independent trials.

## 1. Objective and the operator's account

The paper presents a system for collaborative manipulation of a sheet: RGB-D estimation, a corrected physics twin,
effective calibration, obstacle avoidance (CBF) and geometric stretch limitation (guard). The person moves part of
the sheet's boundary, which the robots do not control, so robot behaviour is judged under the authority and active
constraints at that moment.

The operator reports two mechanisms:

1. Some CBF-on contacts happened when the person pulled the sheet in a way the robots could not counter within the
   workspace and span limits.
2. The guard-off runs (E4) deliberately pulled the sheet too far, and a corner eventually left a gripper. These are
   ablation outcomes showing what the guard is for, not normal full-system trials.

**What the logs add (25 Nov).**

- *Over-stretch and grip loss (mechanism 2): operator's account, consistent with the logs (25 Nov evening).* In every
  guard-off run the stretch limit was violated and a grip was lost on the Blue side; the run was stopped within
  5–10 s of the loss. The loss time is not located and is not needed: these runs are reported qualitatively. The
  logs agree: the robot–robot edge (pair 01, TF only) exceeded the sheet's length by 3.8–11.8 cm for 0.6–5 s at a
  time in all three runs (19 episodes from 7, 10 and 17 s; none in the other 44 closed-loop runs), and the last
  such exceedance came 8, 10 and 3 s before the deadman release. The earlier exceedances are stretch-limit
  violations while the sheet was still held (it slid in the jaws or stretched more than the 2 cm assumed), not slip
  onsets; the 25 Nov afternoon reading "the first candidate is the latest possible onset" is withdrawn. Most
  guard-off depth-in-box frames came before the loss. `a6/slip_candidates.csv`, review rows `seed_slip_*`.
- *Contact (mechanism 1): mostly a robot held at its workspace wall, always with twin error.* Operator's rule
  (25 Nov evening): read it from the robot grips against the MoveIt-swept workspace boxes (`bridge.yaml`).
  `fabric_run.sh paper walls run` (`results/paper/walls/`): at the contact frames of 21 of 29 episodes (321 of 478
  frames) a robot was at a face and the wall blocked the correction the CBF computed; 2 were guard-limited; 2 had a
  robot at a wall that did not block the correction; 3 had the robots clear of the walls with the person's hands
  faster than the robots' 0.15 m/s cap; 1 (2 frames) is unresolved. In all 29 the twin put the sheet further from
  the obstacle than it was, by 4–39 cm at the contact frames (median 11.7; more than the 9.5 cm margin in 20). A
  blocked correction is measured, but it does not show that no other admissible motion existed. Keep twin error
  as a concurrent label on every contact interval; do not resolve a contact to "infeasible human pull" alone.

Use the operator's account to guide the review. Do not invent event times or assume every CBF-on contact has the
same mechanism. Link every label to a log, a clip, an operator note or a reconstructed check, with its evidence
level.

## 2. Cover every recording

`experiments/hardware/review/run_inventory.csv` lists the 90 top-level folders under `/home/taha/fabric_hw_data`:
the 73 of the frozen catalogue and 17 development recordings of 18–20 Nov morning (before the paper's twin
configuration), seeded as outside the paper's scope pending confirmation. It is an inventory, not a list of usable
independent trials.

For each recording, partition its time into reviewed intervals that cover it. Mark gaps and unreviewable periods
explicitly. `interval_review.csv` starts with one **unreviewed** coverage row per recording; split it as the review
proceeds. A blank or `unknown` means unknown, never disabled, healthy or no contact. Keep absolute time and time from
the bag start, and say which clock: capture time (depth), grip measurement time (twin corners, physical), twin time
(CBF log, 0.15 s behind wall), command time, arm response.

Do not double count duplicated streams or overlapping recordings of one physical episode; record the canonical
recording or the duplicate-of relation.

## 3. Condition axes at every moment

| Axis | Labels or signals | Requirement |
| --- | --- | --- |
| Data integrity | valid / unusable / unknown; missing, corrupt or misaligned channels | Separate corrupt records from genuine runtime faults |
| Activity | setup, idle, warm-up, transport, deliberate stress or ablation, recovery | From logs and video; a run name alone is not enough |
| Grasp topology | four corners held, slip candidate, slip onset, detached corner, regrasp, unknown | Split at a confirmed slip; four-grip metrics do not apply after it until the grasp is restored |
| Calibration state | reference, distorted, fitted; fit id and time applied | "No warm-up in this run" does not mean uncalibrated if an earlier fit is still active |
| Module configuration | CBF, guard, correction, estimator on or off | Actual runtime state; keep the intended configuration separately |
| Command authority | commands enabled, deadman, stop, zero command | Separate a safety stop, a missing-input stop and an operator release |
| CBF behaviour | not evaluated, evaluated without change, changing the command, relaxed (clearance rows slack), solver failure | Enabled is not active; relaxed is not a numerical failure |
| Stretch guard | off, on and inactive, changing the command, limiting (`speed_limited`) | The guard's own change (`change_mps`, M7), not the later 0.15 m/s cap (M24) |
| Tracking | each hand valid, age, coasted, lost, jump | Raw hand observations before the twin's reach clamp |
| Human motion | speed, acceleration, approach rate of the twin clearance | Fast motion alone does not prove unavoidability; keep continuous values |
| Robot authority | workspace face, joint limit, speed cap, command delivery | A wall clip is not a certificate that no admissible motion existed |
| Twin error | twin − depth residual (M3, M3c), real − twin clearance (M4) | Concurrent with every contact label |
| Outcomes | observed capsule clearance (M1), depth-in-prism proxy (M2), confirmed contact, span excess, slip, tracking loss | Keep measurement and interpretation apart |

Keep all concurrent labels. One interval can hold a human pull, a binding span limit, a wall clip, CBF relaxation,
twin error and contact at once. If a plot needs one primary category, publish the precedence rule and show the
overlaps too.

## 4. Events and responsibility

| Situation | Category | What it does and does not establish |
| --- | --- | --- |
| The person's motion cannot be countered within the workspace and span limits | Infeasible under stated constraints, with evidence level | A contact need not be a CBF failure; state the constraints, the evidence and the twin error at the time |
| The CBF asks for clearance motion and the guard restricts it | Competing clearance and span constraints | The chosen protection priority; may be feasible with another command, so feasibility is separate |
| Robot at a face, joint limit or speed cap | Authority-limited | Report which limit changed the applied command |
| Missing, coasted or jumping hands | Input-degraded | Judge tracking and stop behaviour separately |
| Guard off, over-pull, slip | Guard-off ablation with a grasp-loss event | Evidence for the guard's role once located; not a full-system CBF failure |
| Contact with valid inputs, intact grasp, no limiting mechanism | Unresolved, or candidate model or control shortfall | Investigate; do not discard or call it unavoidable |
| Contact where the twin's clearance stayed above the margin | Twin error | The CBF acted on a wrong model; a perception/model shortfall |
| QP solver failure | Solver failure | Computational; not "constraints infeasible" (none occurred on hardware) |
| Corrupt record or unrecoverable identity | Invalid for the named analyses | Exclude only the affected interval and metric unless the whole record is unusable |

**Evidence levels for infeasibility ("no solution"):**

- `verified_for_stated_model`: a reproducible joint feasibility check with clearance, span, workspace, speed and
  boundary-motion constraints. It holds for that model, horizon and uncertainty, and for the twin's geometry, not the
  real sheet's. The CBF log keeps no constraint rows, so this level is not reachable for the hardware runs without a
  replay that rebuilds them.
- `verified_geometric_necessity`: a necessary-condition argument that the stated boundary positions and the allowed
  robot region cannot meet the geometry (e.g. the person's hands below the obstacle top with the robots at their
  lower faces); keep the derivation and tolerances.
- `operator_assessed`: first-hand account with annotated footage.
- `log_consistent`: relaxation and limiting signals support the explanation (strict class `no_solution`), but other
  feasible commands are not ruled out. Seeded for 25 of 29 contact episodes.
- `unknown`.

Do not turn `operator_assessed` or `log_consistent` into proof. Do not count a properly supported infeasible
episode as a CBF algorithm failure either. Report such intervals as operating-envelope or authority limits, keep
their outcomes in the time accounting, and keep the twin error beside them.

**Evidence for slip:** `geometric_from_logs` (span beyond rest + material stretch + grip calibration, A6 step 5: a
stretch-limit violation; on hardware the grasp held through such exceedances, so they do not date a slip),
`video_confirmed`, `operator_assessed`, `unknown`.

## 5. Guard-off slip review

**Done (operator, 25 Nov evening):** in each guard-off run (live_185038, live_191632, live_192103) the stretch limit
was violated and a Blue-side grip was lost; the run was stopped within 5–10 s. The runs are reported qualitatively,
without a located loss time. The general procedure, for any later run where the loss time matters:

1. Module and fit configuration; start of meaningful manipulation.
2. Intact-grasp interval: raw spans, CBF changes, applied motion.
3. First reliable evidence of slip, with an uncertainty interval (video or operator); a span exceedance alone does
   not date it.
4. Detached-grasp interval, stopping or recovery, any regrasp.

Judge avoidance and span behaviour only against the assumptions that hold in each interval. Once a corner has left
its gripper, the tool pose no longer fixes that sheet corner: do not score four-grip twin accuracy or normal
controller performance there. Keep the slip itself as an ablation outcome.

## 6. Exclusions

Keep a ledger (`exclusion_ledger.csv`: recording, start/end, affected metric, reason, evidence, reviewer, date,
decision). The catalogue's seven whole-record exclusions are seeded there.

- Exclude corrupt or truncated files only where required channels cannot be recovered.
- A wrong configuration or unfinished start is unusable for its intended comparison if the actual condition cannot
  be established. A known deliberate module-off condition stays a valid ablation.
- Zero meaningful exposure is left out of efficacy estimates but counted as setup or idle in the inventory. Define any
  minimum exposure by task and metric before using outcomes to select records, and report the sensitivity (E3:
  adding live_161421 gives 4 of 10 vs 9 of 9, Fisher p = 0.011).
- A short recording with a meaningful slip or limit event can support that event's analysis.
- Tracking loss, limits and infeasibility are operating conditions, not recording errors: they leave the
  normal-condition denominator but stay in their own strata and in the total time.
- Never discard a valid adverse result because it conflicts with a claim; revise the claim.

Prefer interval exclusions to whole recordings. Freeze the ledger before recomputing performance, and keep a
sensitivity analysis that includes disputed intervals.

## 7. Directional calibration; shear outside scope

Evaluate **effective stretch and bending coefficients at a fixed solver and mesh** (28 × 28, 8 × 6 on hardware). The
question is whether the warm-up corrects a visible mismatch in an informative direction, not whether it recovers
every parameter from every start.

"Bend more" means more deformation. In Style3D a larger bending coefficient resists bending: D5 (`bend=30`, the
coefficient 1.4e-5 → 4.2e-4) put the twin a median 5.6 mm *above* the depth on the E5 runs (less sag), as expected.

The reference values are themselves effective: stretch 1230.9 (×0.041 of the nominal 30 000) compensates the
solver's under-convergence; the strip-measured bending 1.4e-5 was never fitted. A "nearly inextensible" real sheet
does not imply a stiff effective coefficient at these numerics: on 20 Nov the nominal (stiff) stretch left the twin
50–84 mm above the sheet.

| Case | Eligible start, shown before looking at the fit | Corrective direction | Primary check |
| --- | --- | --- | --- |
| Stretch, twin too extensible | Distorted cell worse than the reference on the same recorded inputs | Raise effective stretch stiffness | Lower extension and error on held-out motion, no adverse span or clearance change |
| Stretch, twin too stiff | Same | Lower effective stretch stiffness | Same; on hardware this is the 20 → 21 Nov calibration (nominal → ×0.036), confounded with the grip model and self-contact |
| Bending, twin too stiff | Same; too little sag or curvature | Lower the bending coefficient | Shape and held-out error within the discretisation and measurement floor |
| Bending, twin too compliant | Same | Raise it | Same; may hit the mesh resolution (soft side flat in the 21 Nov fits) |
| Hand height (D3) | Boundary calibration error, not material | – | Separate nuisance/robustness table |
| Combined | Several unknowns at once | – | Separate joint-robustness table |

**Eligibility rule (fixed before looking at the fitted cell):** the distorted cell D scores worse than the reference
R on robust RMS in every paired E5 run (A4 `directional`). A sign criterion needs no tuned threshold; with 5–7 runs per
case it is the smallest test that can show a consistent mismatch. Also report the still-hold cost of the fit's own
objective at the start, the fit and the reference value.

**Results (25 Nov, `a4/directional.json`):**

| Case | D worse than R | Mismatch D − R (robust RMS, p95, signed bias R/D) | Fit removed (RMS, p95) | Eligible |
| --- | --- | --- | --- | --- |
| D1 stretch ×0.8 | 1 of 5 | −0.21, −0.55 mm; −3.9 / −3.3 mm. Still hold: reference 37.0 mm, start 35.8, fit 34.4 | – | **No**: the distortion is below the stretch resolution of this warm-up |
| D5 bending ×30 | 6 of 6 | +0.85, +5.23 mm; −1.1 / +3.5 mm | 59 %, 98 %; bias overshoots to −6.7 mm | **Yes** |
| D3 hands +3 cm | 7 of 7 | +1.36, +8.70 mm | −69 %, −116 % (worse) | Robustness case: failed |
| Combined | 6 of 6 | +1.80, +8.18 mm | 24 %, 16 %; bending moved the wrong way (×100, lower bound only, not applied) | Robustness case: partial |

Two independent bending fits, from the strip value (D1's warm-up) and from ×30 (D5), both ended near ×0.55 of the
strip value with overlapping intervals that exclude ×1. Against the strip value D5 "overshoots"; against those two
fits it converges. The E1 reference warm-up gave only an upper bound. Report all three.

Stretch has no eligible hardware case. The twin-start refits of the six warm-ups (`a5/starttest.csv`, 25 Nov 16:49)
show that the still hold bounds stretch only to about a decade (flat within 1 mm over 0.9–1.6 decades, as in the
simulation re-run R2); the narrow, repeatable hardware values come from the sag start. All six ranges still exclude
the nominal stretch, so "much softer than nominal" is supported. The bending fit is start-dependent too: from the
twin start D5's correction is not found (upper bound only). Judge directional calibration by the held-out motion
replays (the table above), which do not depend on how the fit was started.

The four fits are four identification attempts; the 5–7 runs per fit are trajectories of one fit. An eligible fit that
fails stays a failure. Shear is outside the paper's identification claims; its fixed setting is kept for
reproducibility.

## 8. Outputs and reporting

Produce an aligned time table, the reviewed intervals, the event records, the exclusion ledger and a feature
dictionary with units and age limits. Report time-weighted exposure and outcomes within:

- nominal valid four-grip transport, by fit and module configuration;
- feasible-and-authorised operation where feasibility is established;
- assessed or verified infeasible boundary input;
- clearance–span conflicts, workspace, speed and rate limits;
- degraded tracking, deliberate ablation, slip and post-slip, warm-up and idle;
- invalid or unreviewable time and gaps.

Show conditional controller performance **and** how common each condition was. Do not label all contact as CBF
failure, or all constrained contact as proven unavoidable. Keep uncertain labels and mixed mechanisms. Pool moments
for description but use recording-, session- or fit-level resampling for uncertainty.

Old run-level counts and A2 class counts remain historical descriptors until the review is done.

## 9. Forms and tools

| File | Made by | Contents |
| --- | --- | --- |
| `experiments/hardware/review/run_inventory.csv` | `fabric_run.sh paper review seed` | 90 folders; catalogue status seeded |
| `experiments/hardware/review/interval_review.csv` | same | 90 coverage rows; 19 slip-candidate and 29 contact-episode seed rows |
| `experiments/hardware/review/exclusion_ledger.csv` | same | The catalogue's 7 exclusions |
| `experiments/hardware/review/calibration_case_review.csv` | same | Eligibility and fit outcome per E5 case |
| `results/paper/config/` | `fabric_run.sh paper config run` | Intended (catalogue) vs recorded (condition.txt, cell/) vs runtime (CBF log) vs the 21 Nov lab log, per run: 66 runs, 0 mismatches (25 Nov) |
| `results/paper/coverage/` | `fabric_run.sh paper coverage run`; `apply` fills the per-recording coverage rows (reviewed rows keep their values) | Every condition axis of §3 as intervals for the 73 catalogued recordings (`intervals.csv`; 17 development recordings get one run-level row), seconds per signal (`signal_time.csv`) and per condition with outcomes (`condition_time.csv`, `condition_by_config.csv`): the §8 time accounting |
| `results/paper/walls/contact_walls.csv` | `fabric_run.sh paper walls run`; `apply` fills the `seed_contact_*` rows still `log_seed` | Workspace walls, guard and speed at the contact frames; group per episode |
| `results/paper/a1/` and the audit package's `human_contact_review.csv` | A1 | Not used: contact is reported from depth only (25 Nov evening) |

Every seeded value is marked `log_seed`. `seed` refuses to overwrite existing forms; `fabric_run.sh paper review
status` counts what is reviewed.
