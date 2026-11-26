# Paper claims after the operator's experimental clarification

**Revision 2 - 25 November 2026**

This revision incorporates the operator's description of infeasible human pulls,
competing span/workspace constraints and intentional guard-off slips. It replaces
the previous whole-run failure framing and the all-distortions calibration
interpretation. The original numerical outputs remain available as historical
descriptors; no moment-level labels or success rates have yet been reverified.

## Recommended title

**Human-Robot Collaborative Sheet Manipulation with Material Calibration,
Obstacle Avoidance, and Stretch Limitation**

Use "effective material calibration" in the methods: the fitted coefficients
depend on the solver, mesh, boundary model and excitation. This is not a claim
to recover an independently measured material modulus.

## Three contributions for the revised evaluation

1. **An integrated collaborative 2D deformable-object manipulation system.**
   RGB-D state estimation and a corrected physics twin support a human-led sheet
   carried by two robot arms, with effective stretch/bending calibration,
   predictive obstacle avoidance and geometric span protection. Specify the
   actual module rates and latency. Shear identification is outside scope.
2. **Time-resolved evaluation of obstacle avoidance and stretch limitation.**
   Evaluate the complete recording inventory by the conditions present at each
   timestamp: module configuration/activity, applied calibration, tracking,
   human motion, intact/slipped grasps, robot workspace/speed/rate authority,
   competing constraints and evidence of feasibility. Separate intentional
   ablations and supported infeasible episodes from nominal full-system control.
   A CBF-on contact alone is not a CBF algorithm failure.
3. **Directional calibration evaluation in observable deformation regimes.**
   Test an overly extensible twin against the nearly inextensible reference and
   a twin that resists bending too strongly against resolvable reference
   deformation. Compare identical inputs and held-out informative intervals.
   Report nuisance-boundary errors, combined distortions and uninformative
   stiffness/compliance plateaus separately, rather than pooling them into a
   material-recovery verdict.

These are the proposed claims and required evaluation structure. The existing
hardware data can supply evidence for them after the operator's interval review;
this document does not assert that every directional fit or nominal interval has
already passed its acceptance test.

## Supporting results and their interpretation

| Evidence | Appropriate interpretation | Required qualification |
| --- | --- | --- |
| Existing E3 on/off records | Evidence of reduced obstacle-proxy exposure with filtering | Old 4/9 vs 9/9 counts are whole-record descriptors, not algorithm-failure rates |
| Human pull with supported lack of admissible robot response | Infeasible boundary input or authority limitation | State constraints and evidence level; do not infer global physical impossibility from relaxation alone |
| Clearance command opposed by span protection | Constraint competition / selected protection priority | Do not label the guard ineffective just because avoiding stretch costs clearance |
| Guard-off pull followed by confirmed slip | Intended ablation demonstrating loss of grasp without protection | Mark slip time; separate post-slip intervals from four-grip controller/model metrics |
| D1 overly stretchy start | Primary directional stretch-calibration candidate | Establish pre-fit informative mismatch; retain eligible failed fits |
| D5 overly stiff-bending start | Primary directional bending-calibration candidate | More bending deformation generally requires less bending stiffness |
| D3 hand-height / combined starts | Boundary-calibration and joint-robustness evidence | Separate from isolated material-parameter identification |
| Already inextensible / mesh-limited bend response | Non-identifiable or bounded regime | Retain as scope/negative controls; do not invent unique coefficient recovery |
| Visual correction and depth residual monitoring | Supporting shape-consistency results | Fixed-support residuals, replay validity and withheld observations still matter |

## Defensible abstract draft

We present a system for human-robot collaborative manipulation of two-dimensional
deformable sheets that combines RGB-D estimation, a perception-corrected physics
twin, effective material calibration, predictive obstacle avoidance and geometric
stretch limitation. Because a human controls part of the sheet boundary, the
robot's ability to satisfy clearance and span constraints depends on the
instantaneous boundary motion and available actuation. Our evaluation therefore
separates nominal manipulation, competing constraints, authority-limited or
assessed infeasible inputs, tracking degradation and intentional ablation
intervals within the recorded hardware experiments. Material calibration is
evaluated directionally, from twins that are more extensible or more resistant
to bending than the reference, while nuisance calibration errors and
resolution-limited regimes are reported separately. The hardware recordings,
paired offline replay and controlled simulation studies support evaluation of
the integrated system and characterize its operating envelope.

**Draft status:** add reviewed numerical outcomes after the interval ledger and
directional eligibility decisions are frozen. Do not replace this sentence with
an unverified contact-free, successful-fit or certified-safety percentage.

## Submission conditions

Complete the time/condition review in `moment_review_protocol.md`, document
recording exclusions, confirm relevant slip/contact events, and recompute the
conditional metrics. Confirm directional pre-fit mismatch and score the same
informative intervals before/after fitting. Keep unknown causes, contradictory
valid observations and the limits of the force/depth references visible.

A supported infeasible episode is not a CBF algorithm failure. An erroneous
record may be excluded with evidence. A valid adverse episode cannot be excluded
solely because it conflicts with the paper's claim. Existing data do not establish
generality across untested operators/materials or a formal whole-sheet guarantee.
