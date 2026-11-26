# Binding analysis corrections - 25 November 2026

**Revision 2:** Follow [the moment-level review protocol](moment_review_protocol.md)
first. It incorporates the operator's account of infeasible human pulls,
protection-priority trade-offs and intentional guard-off slips. Cover all
recorded time; evaluate conditions per moment/episode. Recording/session/fit
clusters remain the units for uncertainty, not whole-run efficacy labels.
Directional material identification concerns overly extensible and overly
stiff-bending twins; shear identification is outside scope. Invalid intervals
need an evidence-based exclusion ledger. Historical outputs remain available.

## Measurement and sampling

- M1 is the third-smallest signed distance of visible, quality-gated depth
  samples to a fitted collision capsule, conditional on at least 50 points.
  Call it **observed capsule clearance**. It is not whole-sheet minimum clearance
  or distance to the actual prism. Missing/occluded surfaces can be closer.
- M2 is a depth-in-prism proxy. Specify the minimum point count, depth density,
  prism calibration, table/base plane and tolerance. Verify robustness to erosion,
  dilation, top-height error, time offsets and persistent-event definitions.
  Top-surface contact may yield M2=0; sensor/segmentation errors may yield M2>0.
  Do not call the count a rigorous lower bound without a no-false-positive case.
- Keep physical contact, depth proxy, virtual twin contact, excessive residual,
  large endpoint separation and missing input as separate endpoints. An excessive
  residual is not itself contact, stretch, or a disconnected grasp.
- Use deadman-enabled exposure, including stopped commands, as the operational
  denominator. Also report the nonzero-command subset. Integrate durations using
  timestamps and split gaps; update counts divided by 15 Hz are an approximation.
  Report coverage and exclusion rates by condition and camera.
- Recompute every downstream result after changing M7. A6 currently retains
  the old speed-cap-contaminated value in all 47 run rows.

## A1: independent review

Keep Claude's annotations as provisional. Obtain human labels on anonymized
clips where possible, with an uncertainty option and an explicit visibility
criterion. A still image at 5 Hz cannot resolve every possible contact.
Provide a second rater/adjudication if feasible. Keep condition and depth flags
hidden, record frame/clip offsets and uncertainty by obstacle.
The intentionally sampled flagged/control frames do not identify population
recall, specificity, predictive value or contact prevalence without sampling
weights and representative labels. Decidable-only agreement has selection bias.

## A2: conditions, feasibility and module responsibility

A contact with CBF enabled is not automatically an algorithm failure. Use the
complete multi-axis time labels and graded feasibility evidence specified in
`moment_review_protocol.md`. A supported inability to avoid contact under human
boundary motion, span constraints and available authority belongs in its own
operating-envelope stratum. Deliberate guard-off slip is an ablation outcome;
separate the slip onset and detached-grasp time before scoring four-grip control.
The legacy labels below may seed review but are not final event diagnoses.

Replace causal names in publication tables as follows:

| Historical class | Publication description |
| --- | --- |
| no_solution | relaxation with another limit |
| reach_limited | workspace clipping associated |
| avoidable_latency_speed | speed or acceleration associated |
| avoidable_twin_error | measured/twin clearance disagreement |
| input_loss | input loss associated |
| unexplained | unexplained |

Retain overlapping labels and the original class for reproducibility. Explicitly
select `primary_strict` when reproducing the 216/37/26/15/6/1 counts; the old
`class_summary.csv` actually uses `primary` and counts 229/11/13/45/2/1.
Co-occurring relaxation and limits do not prove no feasible trajectory exists.
Re-solving an instantaneous linearized QP could establish only local model
infeasibility, not global physical impossibility. Full matrices and actuation
constraints are absent from the historical log; acknowledge what cannot be
reconstructed. Avoid excluding difficult episodes from overall failure totals.
Centered differentiation/median filtering includes future samples: these are
retrospective descriptors, not deployable early-warning predictors. Compare
causal lagged features at predeclared warning horizons on held-out runs.

## A3: monitor validity and margin

M3 and M4 share the same geometry and depth source; correlation is partly
structural. Report cross-camera, within-condition and within-fit checks, and
temporal holdout prediction before claiming an online detector. The audit's
cross-camera association remains strong but does not remove shared calibration
or establish warning performance. Define false alarms, missed events and lead time.

The historical 11.7 cm number is an **empirical frame-quantile offset**. It is
not a split-conformal guarantee. Correlated frames, obstacle distribution shift,
and choosing covariates/bins on the evaluation data invalidate that reading.
Use held-out runs for exploratory validation; distinguish equal-run frame
coverage from complete-run coverage. A standard 95% split-conformal bound using
one maximum-error score per run needs at least 19 exchangeable calibration runs
for any finite nonrandomized bound. Box_1 supplies ten, or five if restricted to
CBF-on. Use the infinity order statistic when the rank exceeds sample size.
Do not simply cap the rank or interpolate it. Even adequate sample size would
not establish exchangeability between obstacles or closed-loop safety.

## A4-A7: replay and identifiability

- The material-identification primary cases are the informative directions:
  a twin more extensible than the reference, and a twin too resistant to bending.
  Confirm mismatch before fitting; judge shape/extension recovery and held-out
  useful motion. More bending deformation usually corresponds to less bending
  stiffness. D3 hand-height and combined distortions are separate robustness
  questions; stiff-stretch/compliant-bend plateaus are controls; shear is not a
  claimed identified parameter. Eligible failed fits stay in the results.
- E5 has four fitted distortion cases and 24 test trajectories. Report each
  fit separately, then trajectory consistency conditional on that fit. Do not
  promote trajectory-level p-values to evidence of repeated fit reliability.
- A4 old/new comparison changes grips, numerics/contact and several coefficients.
  It establishes a configuration-bundle effect. Isolate factors on the same
  recordings for claims about which factor causes improvement.
- Signed median bias can cancel opposing errors. The robust tanh-50-mm RMS is
  bounded by 50 mm. A hypothesis-specific 150 mm gate drops the worst points and
  changes the scoring set. Report common independently selected samples, ungated
  distance errors, p95, support rejection and visibility. Use triangle distances
  or quantify nearest-vertex/normal approximation at each mesh resolution.
- Replay differences (corrected-vs-live mean particle discrepancy median 8.5 mm,
  maximum 30 mm) do not meet the planned few-mm reproduction check. Equal scalar
  scores or p>0.05 do not prove replay equivalence. Preserve complete internal
  state, time phases, correction integrator, resets and all deadman intervals.
- Local sensitivity/Fisher rank with independent point noise is not structural
  or global identifiability. Profile the joint hand-height/stretch objective,
  test multiple starts, use correlated noise and validate on held-out motion.
- Hardware spans do not establish local fabric strain or force. Do not claim
  a pull bound while F/T sign, scale, baseline and inertial effects are unverified.
  E4 both-on n=2 should be compared with E4 guard-off n=3, with task caveats;
  pooling E3/E5 into both-on is not a factorial layer comparison. Within E4,
  further separate intact-grasp, slip, post-slip and recovery conditions rather
  than evaluating each recording as one homogeneous trial.

## A8: conditional rollouts and runtime

Label the old prediction test **recorded-future-grip conditional replay**.
For prospective prediction compare held grips and a velocity extrapolation
computed only at the prediction origin; use no future measured robot or hand
motion. Report origin availability, horizon, delay and capture/receipt times.
The live corrected future state is a future-measurement reference, not a causal
baseline. Use identical still/motion windows and scoring support.
Timing percentiles do not prove a hard 60 Hz deadline. Report missed-deadline
and skipped-frame rates, wall-clock real-time factor and separate CBF frequency.

## Statistical reporting and provenance

All current hypotheses were chosen after inspection. Describe them as
post-hoc/exploratory, with effect sizes. Keep obstacle strata and temporal/session
dependence visible. Non-significant hand-speed differences do not demonstrate
equivalent task difficulty or absence of confounding. Use tie-aware exact
permutation calculations, not the no-ties exact Mann-Whitney distribution.
Record inclusion sensitivity, endpoint definitions, multiplicity and uncertain
labels. A single session does not create independent operators or sheets.

Hash analysis source contents, each input table/cache, configs, raw manifests,
parameters and output versions. A git SHA plus `dirty=true` cannot reproduce the
executed source. Give each step its own provenance file instead of overwriting
one folder-level record. Do not mistake a manifest hash for re-verifying raw bytes.
