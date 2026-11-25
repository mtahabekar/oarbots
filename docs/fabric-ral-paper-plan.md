# RA-L paper plan after the hardware tests

**Date:** 24 November 2026. **Submission:** RA-L special issue *Robot Manipulation of Deformable Objects*,
1 December 2026.

**What this document is.** The working plan for turning the simulation study (15–16 November) and the hardware
experiments (16–22 November) into the paper. It lists what we have, what we still need, what we claim and on
what evidence, what others have done, and the sources to cite. The live version with charts is the Claude doc
[RA-L paper after the hardware tests](https://claude.ai/artifact/XuazBKJv3xwddp8H8n2rut). The pre-experiment
analysis is in [Fabric twin: RA-L readiness](https://claude.ai/artifact/FqjyiepcbGE5Mr3xgqeQz6).

**Evidence boundary.** Hardware numbers in §5 are a first pass over each run's `audit.json`, `review.txt`, the
twin and CBF logs and `twin.npz`. They have not yet been checked against the camera images. Simulation numbers
come from [the simulation evaluation report](fabric-sim-evaluation-report.md). Every number marked *(first pass)*
is to be confirmed by the analyses in §8.

The analysis procedure (data formats, metrics, classification rules, step-by-step analyses) is in
[fabric-analysis-procedure.md](fabric-analysis-procedure.md).

Related repository documents: [research proposal](fabric-state-estimation-research.md),
[progress report](fabric-state-estimation-progress-report.md), [learning methods report](fabric-learning-methods-report.md),
[hardware demo plan](fabric-hardware-demo-plan.md), [hardware test guide](fabric-hardware-test-guide.md),
[simulation evaluation](fabric-sim-evaluation-report.md), [platform audit](platform-audit.md),
lab logs in `experiments/hardware/sessions/2026-11-1*_lab_log.md` and `2026-11-2*_lab_log.md`, and the runbook
[scripts/hw/README.md](../scripts/hw/README.md).

---

## 1. Summary

*25 November: the scripted analyses replace the first-pass numbers; see §5.0 for the final values and the claims they
change (items 3, 6 and 8 below in particular).*

1. **The paper becomes a hardware study of the twin–reality gap and what it means for safety.** The
   16 November plan led with "what makes a cloth twin useful". The hardware data support a narrower and stronger
   story: how far the twin is from the real sheet, what closes the gap, how the gap can be seen online, and how
   it limits a twin-based safety filter in natural human–robot collaboration.
2. **The CBF cut contact with real obstacles, but did not prevent it at natural speed.** Sheet depth entered the
   obstacle in 4 of 9 CBF-on runs and in 9 of 9 CBF-off runs *(first pass)*.
3. **The failures come from twin error and from latency when the person moved faster than the loop reacts.** The
   person moved naturally, as in a real two-person collaboration: hand speed p95 was 33 cm/s, the robots were
   capped at 15 cm/s and followed about 0.5 s behind *(first pass)*. The Isaac validation used leaders at
   0.1 m/s or less. The failures therefore measure the speed limit of the current implementation; raising it
   is future work.
4. **Calibration closes the gap, but it drifts.** The still-hold grip-and-stretch fit took the twin from
   50–84 mm above the real sheet (20 November) to within ±14 mm right after the fit (21 November). Within
   10–50 minutes the twin was again 20–80 mm above.
5. **The gap is observable online.** Across 49 closed-loop runs the real-minus-twin clearance follows the twin's
   depth residual (r = 0.71) *(first pass)*.
6. **The CBF and the stretch guard often pushed against each other.** In CBF-on obstacle runs the CBF changed
   the command in a median 66 % of updates, the guard in 24 %, and both at once in opposite directions in 19 %
   *(first pass)*. Moments with no solution occur in almost every run: the person pulls the sheet down onto the
   obstacle, so clearance needs a longer span than the slack limit or the arms' reach allows. In all 40 CBF-on
   runs the CBF relaxed its clearance while the guard or a workspace wall was also limiting, in a median 24 % of
   commanded updates (10–52 %). There the outcome is set by the priority between the layers (today the guard
   wins, so the sheet touches), not by perception or prediction. Such moments are identified from the logged
   signals (§8.1, A2b) and evaluated apart from avoidable failures. The weights between stretch resistance and
   obstacle avoidance can be adjusted to move the system either way; they have not been tuned on this setup.
7. **The arms' workspace limits caused some failures.** The bridges hold each grip inside a box around the
   grasp (30 × 24 × 42 cm), and the CBF does not know the boxes. In CBF-on obstacle runs at least one arm's
   command was clipped at its box wall in a median 69 % of commanded updates *(first pass)*. When safety needed a
   robot to go further, no allowed motion could provide it.
8. **The warm-up must be judged by the twin's error against depth, not only by recovered parameters.** In the
   closed-loop runs before and after each warm-up, the error did not improve measurably *(first pass)*. Paired
   offline replays (A4) are the test.
9. **All remaining evidence comes from recorded data, offline replays and re-runs of the simulation studies.**
   No further lab time is planned before submission.

---

## 2. What we have done

| When | Work | Where it is recorded |
| --- | --- | --- |
| 3–10 Nov | Research proposal; estimator, hand fusion, observer (8 × 8 ensemble, LETKF-style); progress review | [research](fabric-state-estimation-research.md), [progress](fabric-state-estimation-progress-report.md) |
| 12–15 Nov | Demo plan; twin node, estimate-to-twin feedback, parameter bank, CBF bridge, guard mode; closed-loop rehearsal in Isaac; tension approach (stretch guard, clearance-only CBF) | [demo plan](fabric-hardware-demo-plan.md), [test guide §1–7](fabric-hardware-test-guide.md) |
| 15–16 Nov | Controlled Isaac study: 14 datasets with hidden material, paired one-switch replays, closed-loop repeats, two full live runs | [simulation evaluation](fabric-sim-evaluation-report.md), `experiments/sim_eval/` |
| 16 Nov | Network, isolation, first arm motion (H3), real arms driven by the Isaac twin | 2026-11-16 lab log |
| 17 Nov | Clocks, world frame, parked bases, cantilever bending of the stand-in (1.4e-5 N m) | 2026-11-17 lab log |
| 18 Nov | Gloves on three cameras, S2 estimation, S3 shadow twin, joint-velocity bridge (Cartesian refused at grasp), first closed loop with the twin driving both arms | 2026-11-18 lab log, `s2_*`, `s3_shadow`, `s5_closed_loop` |
| 19 Nov | Wider workspace boxes, 36 deg/s and 15 cm/s, no limit stops (deadman is the stop), real obstacle detection (20-face prism + fitted capsule), margin 9.5 cm after an Isaac check | 2026-11-19 lab log, [test guide §9.0](fabric-hardware-test-guide.md) |
| 20 Nov | Eight warm-ups (bank fit of bend and shear: no information), seven full runs; depth audit found the twin 50–85 mm above the sheet | 2026-11-20 lab log, readiness doc |
| 20–21 Nov | Offline diagnosis: solver convergence, grip model, self-contact, coupled Style3D worlds; grip-point factorial; warm-up redesign (194 s, robot moves and spoken hand cues); still-hold grip + stretch fit (`fit-apply`, 40–75 s) | `2026-11-20_grip_calibration`, `2026-11-21_warmup_design`, 2026-11-21 lab log |
| 21–22 Nov | Experiments E1, E3, E4, E5 (§4) | `2026-11-21_fabric_run`, `2026-11-22_fabric_run`, `*_distort` |
| 24 Nov | First-pass analysis (§5) and this plan | this file |

---

## 3. What others have done, and how we differ

| Topic | Work | What it does | How this paper differs |
| --- | --- | --- | --- |
| Collaborative deformable transport with a CBF | [Aksoy & Wen, ICRA 2024](https://arxiv.org/abs/2401.16560); [RPI dissertation 2025](https://core.ac.uk/outputs/664599530) | PBD prediction of the object and its obstacle distance; CBF for clearance and overstretch. Simulation. | Real arms, real sensing, a human leader, an identified and corrected twin, clearance measured on the real sheet |
| Human–robot sheet handling | [Kruse, Radke & Wen, ICRA 2015](https://doi.org/10.1109/ICRA.2015.7139725); Makris et al., CIRP Annals 2022 ([doi](https://doi.org/10.1016/j.cirp.2022.04.048)); [Nicola et al. 2023](https://arxiv.org/abs/2301.05609); [Ojanen et al., RO-MAN 2026](https://arxiv.org/abs/2606.11818) | Force + vision tension control; model-based co-manipulation planning; depth-learned deformation state; carbon-ply co-manipulation with wrist tracking | A dense physics twin of the whole sheet in the loop, judged against depth |
| Cloth co-transport with learned prediction | [Forouhar et al. 2026](https://arxiv.org/abs/2610.06641); [Behnia et al. 2026](https://arxiv.org/abs/2609.10308) | Physics-residual dynamics with whole-body planning; real-time full-shape estimation under partial observability | Physics twin with measured calibration; safety evaluated on hardware against an independent depth reference |
| Robust deformable MPC | [CORD-SLS, Li et al. 2026](https://arxiv.org/abs/2606.14188) | Parallel simulation and robust MPC with certificates | Our guarantee holds only on the twin; we measure how far it transfers to the real sheet |
| Physics-in-the-loop tracking and twins | [Schulman et al. 2013](https://rll.berkeley.edu/tracking/paper.pdf); [PEGS](https://arxiv.org/abs/2406.10788); [GaussTwin](https://arxiv.org/abs/2603.05108); [PhysTwin](https://arxiv.org/abs/2503.17973); [Cloth-Splatting](https://arxiv.org/abs/2501.01715); [DeformGS](https://arxiv.org/abs/2312.00583) | Simulators corrected by vision; visual forces; video-to-twin | Hardware closed loop with a human; quantified twin–reality gap and its drift |
| Cloth identification | [DiffCP](https://arxiv.org/abs/2311.05141); [DiffCloud](https://arxiv.org/abs/2204.03139); [DiffCloth](https://arxiv.org/abs/2106.05306); [Antonova et al.](https://arxiv.org/abs/2112.05068); [Ru et al.](https://arxiv.org/abs/2503.16310); [Blanco-Mulero et al., RA-L 2024](https://doi.org/10.1109/LRA.2024.3360814) | Differentiable or Bayesian real-to-sim; sim-to-real gap benchmarks | Non-differentiable Style3D; a 40–75 s in-cell fit; tests from deliberately wrong twins; error against raw depth on held-out runs |
| Simulator-in-the-loop cloth control | [Liu et al. 2026](https://arxiv.org/abs/2606.24552); [Tian et al.](https://arxiv.org/abs/2503.11999) | Simulator rollouts or learned dynamics for planning on real cloth | Safety filter rather than task planner; human partner |
| Model-free and factor-graph tracking | [CDCPD](https://arxiv.org/abs/2101.00733); [CDCPD2](https://arxiv.org/abs/2011.00627); [Al-Zogbi et al. 2026](https://arxiv.org/abs/2609.16686) | Geometric tracking under occlusion; mesh state by factor graph | Candidates for the independent reference we still lack |
| Informative excitation | [Kruzliak et al., IROS 2024](https://arxiv.org/abs/2404.07344) | Actions chosen by expected information gain | Our warm-up was designed by simulated identifiability (`warmup-design`) |
| Safety filters and conformal margins | Ames et al., IEEE TAC 2017; [Yang et al.](https://arxiv.org/abs/2304.00194); [Lindemann et al.](https://arxiv.org/abs/2210.10254); [Angelopoulos & Bates](https://arxiv.org/abs/2107.07511); [adaptive conformal inference](https://arxiv.org/abs/2106.00170) | CBF-QP; perception-based and conformal robust margins | Margin from the measured real-minus-twin gap |
| Data assimilation | [Evensen 1994](https://doi.org/10.1029/94JC00572); [Hunt et al. 2007](https://doi.org/10.1016/j.physd.2006.11.008); [Emerick & Reynolds 2013](https://doi.org/10.1016/j.cageo.2012.03.011) | EnKF, LETKF, ES-MDA | Our observer and offline fits use these |
| Solvers | [Vertex Block Descent](https://arxiv.org/abs/2403.06321); [Newton](https://newton-physics.github.io/newton/stable/guide/overview.html) | Convergent GPU cloth solver; the physics engine we use | Style3D non-convergence and coupled worlds are findings of ours |
| Survey | Longhini et al., Annu. Rev. Control Robot. Auton. Syst. 2025 ([doi](https://doi.org/10.1146/annurev-control-022723-033252)) | Review of robotic cloth manipulation | Positioning |

No paper found combines a perception-corrected physics twin of a hanging sheet, carried by a person and two
robots, with a CBF on real hardware and clearance measured on the real sheet. That is the opening. Reviewers will
expect the identification and the safety result to be validated as carefully as the single-topic papers above.

---

## 4. What we have

### 4.1 Hardware data

All runs on 21–22 November used the fitted twin: 28 × 28, 8 substeps × 6 iterations, point grips, self-contact
off, one operator, the 0.84 × 0.84 m stand-in sheet (152 g), CBF margin 9.5 cm, robot cap 15 cm/s.

| Experiment | Runs kept | Conditions | Folder |
| --- | --- | --- | --- |
| E3 obstacle avoidance | 9 CBF on, 9 CBF off; excluded live_161421 (88 s), live_162228 (restarted); live_183749 had no motion | box_1 (tall; capsule radius 15 cm, height 56 cm): 5 + 5; box_2 (wide, low; radius 35 cm, height 34 cm): 4 + 4; interleaved | `2026-11-21_fabric_run` |
| E4 stretch guard | guard off live_185038, 191632, 192103; guard on live_185508, 190001 | e4_box_1 (box_1 re-detected), CBF on | `2026-11-21_fabric_run` |
| E5 wrong twin, then warm-up | per distortion 3 runs before, a warm-up and fit, 3–4 runs after | D1 stretch ×0.8; D5 bend ×30; D3 both hands +3 cm; combined; stretch ×10 kept as "not visible" (live_192534, 192956) | `2026-11-21/22_fabric_run`, `2026-11-21/22_distort` |
| E1 warm-ups and fits | 8 fits | warmup_1_1_135705, 155730 (before E3), the E5 warm-ups 221450, 225425, 233926, 004604, two morning fits | run folders, `fit_apply/result.json` |
| Earlier days | 18–20 Nov | Nominal twin, 3 cm patch grips, self-contact on, detected obstacles | `2026-11-18..20_*` |

Each run folder holds `audit.json`, `review.txt`, `condition.txt`, `twin.cbf.jsonl.gz`, `twin.status.jsonl`, the
run's cell configuration and its commit. `/home/taha/fabric_hw_data/<day>_fabric_run_<run>/` holds the MCAP bag
(F/T, joints, TF, gloves, hands, sheet observations, twin and estimator topics, commands to bridge, guard and
driver, deadman, e-stop, overhead preview 640 × 360 at 5 Hz), `twin.npz` (states, commands, the four grips at
60 Hz), `twin.depth.npz`, `estimate.npz` and camera logs, with checksums.

### 4.2 Simulation data

The 15–16 November Isaac study: 14 identification datasets, closed-loop and full-loop runs, about 20 GB in
`/media/taha/ExtermeLinux/oarbot_simulation/logs/sim_eval/` (`id/`, `closed/`, `full/`, `obs/`); tables and
figures in `experiments/sim_eval/`. Tag `sim-eval-2026-11-16` in this repository and both simulation repositories.

### 4.3 Tools already built

| Tool (`scripts/hw/fabric_run.sh …`) | Use in the analysis |
| --- | --- |
| `audit <run>` | Twin and estimate against raw depth; real clearance from depth; depth inside the obstacle prism |
| `results` | `experiments/hardware/results/runs.csv` / `runs.md` |
| `identify <run> --mode sensitivity\|fit\|evaluate` | Free-run replay of recorded grips scored on raw depth; identifiability; ES-MDA |
| `static-fit`, `fit-apply`, `grip-check` | The still-hold fit, and its held-out check on the hand-cue motion |
| `twin-compare`, `twin-timing` | Score named twin configurations on recorded windows; frame time |
| `prediction-eval <run>` | Twin prediction error at 0.1, 0.33 and 1 s |
| `estimator-withheld <run> --withhold <cam>` | Estimator scored on a camera it did not use |
| `warmup-design`, `warmup-calibrate`, `grip-search` | Identifiability of candidate warm-ups; factorial tests |
| `src/fabric_sim_cell/scripts/run_teleop_replay.sh`, `run_twin_check.sh`, `run_experiment_set.sh` | Isaac re-runs, including replay of recorded hand motion |

### 4.4 Housekeeping before any analysis

- **The cell configuration is still distorted.** `experiments/hardware/cell/distortion.txt` holds the combined
  E5 distortion of 00:19:28, and `twin.yaml` has bend 4.2e-4 and the last fitted stretch. Run
  `fabric_run.sh cell-restore` before any live use. Analyses must read each run's own `cell/` snapshot.
- **Commit the data.** The late 21 November and 22 November run folders, the `_distort` folders, the lab log and
  `runs.csv` are uncommitted.
- **Regenerate `runs.csv`.** It stops at live_192534 and misses the E5 runs.
- **Fix the lab log.** It lists the box_2 runs (live_175723–183921) under "E3 box_1".
- **Record the camera losses.** Silver's wrist camera dropped repeatedly from 16:55 and was out from 00:08. It fed
  only glove detection: the estimator, the twin's depth record and the warm-up fits used Blue's wrist and the
  overhead camera throughout (`estimator.yaml` `observation_topics`), so its loss reduced hand coverage, not depth.

---

## 5. First-pass results

### 5.0 Scripted results of 25 November (supersede the first-pass numbers below)

From `experiments/hardware/analysis/` (`fabric_run.sh paper <step>`), outputs in `experiments/hardware/results/paper/`,
log and definitions in `experiments/hardware/analysis/README.md`. Frozen catalogue: 47 closed-loop runs kept, 38 with
the CBF on (the first pass also used the two excluded E3 runs). Windows use the bag's deadman edges.

| Quantity | First pass | Scripted (final) | Output |
| --- | --- | --- | --- |
| E3 contact runs (depth inside the box), CBF on / off | 4 of 9 / 9 of 9 | same; Fisher p = 0.029; frames inside 0 (0–79) / 147 (67–245), p = 0.0001; real clearance p5 +3.1 / −11.1 cm, Hodges–Lehmann +20.9 cm (12.2–33.2), p = 0.0008; hand speed equal (p = 0.34) | `stats/` |
| Is depth inside the box contact? (A1) | to check | Specific: decidable flagged frames are contact in 34 of 35 (provisional labels, to be repeated by a person); Silver's unused wrist camera sees depth inside in 23 of 39 flagged, 0 of 23 controls. Not sensitive: a sheet resting on the box top is not "inside" (4 of 7 low-box controls look like contact): counts are lower bounds | `a1/` |
| CBF active, E3 CBF on | 66 % (58–77) | 66.2 % (57.6–78.7) | `a2/aggregate.json` |
| Guard active, E3 CBF on / off | 24 % / 83 % | **13.4 % / 5.6 %**: the first pass counted the 0.15 m/s speed cap applied after the CBF as guard action (all of it with the CBF off) | `a2/` |
| CBF–guard conflict, E3 CBF on | 19 % | **9.0 %** (4.7–17.0) | `a2/` |
| CBF asked for more than the 15 cm/s cap | – | 22.5 % of updates (9.8–43.5) | `a2/` |
| No solution while guard or wall limiting, CBF-on runs | 24 % (10–52), 40 of 40 | 24.1 % (8.9–50.3), 38 of 38 | `a2/` |
| Wall clip, E3 CBF on / off | 69 % / 64 % | 71.7 % / 66.2 % (grip taken when the command reaches the bridge) | `a2/` |
| Grip missing | 29 % (2–62) | **0.5 % (0–3.6) of the motion**; 29 % reproduces over all enabled time, i.e. the idle tail after the last release | `a2/` |
| Span at full length (twin clamp) | 35 / 27 / 9 % | **0–5 % of commanded updates**; the first pass counted all updates | `a2/` |
| Hand speed p95 | 33 cm/s (24–40) | 26.3 cm/s (20.5–35.1) with the procedure's 0.23 s median filter | `a2/` |
| Robot speed p95; follow lag | 14.8 cm/s; 0.50 s | 14.7 cm/s; 0.5 s (0.47–0.53) | `a2/`, `a8/` |
| What predicts losing the margin | hand speed (first-order 8 cm/s) | **Not hand speed** (below-margin share falls from 41 % to 12 % as hand speed rises). The twin clearance's approach rate does: 11–14 % when not approaching, 31 % at 5–10 cm/s, 39 % at 10–20 cm/s, 50 % at 17 cm/s (near the 15 cm/s cap) | `a2/speed_clearance.json` |
| Lost-clearance episodes, CBF on (strict classes) | – | 301: no solution 216, avoidable twin error 37, avoidable latency/speed 26, reach-limited 15, unexplained 6, input loss 1 | `a2/class_summary.csv` |
| Contact episodes | – | 29: 25 "no solution"; in all 29 the twin's own clearance fell below the margin; at the contact frames the twin still saw 6.0 cm (−0.3 to 11.8) and the real sheet was 11.6 cm further in (4–39): both the CBF's infeasibility and the twin's error were needed | `a2/`, `a2/timeline_*.pdf` |
| Gap vs residual (primary test 3) | r = 0.71, slope 1.3, 49 runs | r = 0.77 (0.64–0.88) with the first-pass definition, n = 48; **r = 0.84 (0.72–0.93), slope 1.6**, n = 47 with commanded frames | `a3/gap_vs_residual.json` |
| Drift | 20–80 mm within 10–50 min | theta_drift 45 mm; drift episodes > 1 s in 36 of 47 runs; disconnected corners rare | `a3/` |
| Per-run grip refit (A3 step 3) | – | 18 of 47 runs had a 3 s still hold before motion; the refit lowered that hold's error 11.7 → 8.8 mm but not the run's error (robust RMS −0.16 mm, p = 0.09; p95 p = 0.73): the drift is not a start-of-run grip error | `a3/refit_tests.json` |
| Depth-calibrated margin | – | Split-conformal from box_1 frames: +11.7 cm; coverage box_2 86 %, E4 88 %, E5 96 % (does not fully transfer) | `a3/conformal.json` |
| Warm-up, paired replay (primary test 2) | to test | **No overall gain**: fitted vs distorted cell −0.12 mm (−0.40 to +0.19), 16 of 24 runs, p = 0.62; D5 and combined better (6/6 each), D3 worse (0/7) | `a4/paired_tests.json` |
| Calibration across days (paired replay) | −50 to −84 mm vs ±14 mm (not paired) | Calibrated model better than the 20 Nov nominal in **24 of 24 runs**: median \|twin − depth\| −36.5 mm (E3, p = 7.6e-6), −52.1 mm (20 Nov runs) | `a4/` |
| D3 failure | cause open | Hand height is informed on the still hold but trades off with stretch (correlation −0.62 in D3, +0.04 in E1): the staged fit, not a missing signal | `a4/d3_sensitivity.json` |
| Stretch fits | 7 of 8 within ×0.034–0.041 | same; CV 7.4 % without D3 | `a5/` |
| Guard layers (A6) | – | CBF only: spans to −2.7/−3.3 cm of rest, clearance p5 −0.9 cm; both: −7.7/−8.5 cm, +5.6 cm; guard only: −9.3 cm, −11.1 cm. Wrist force change uninformative (12–13 N p95 everywhere, gate H5 open) | `a6/` |
| Visual correction on hardware (A7) | – | Corrected vs free twin, 47 runs: robust RMS 33.3 → 31.4 mm (45 of 47, p = 3e-11), p95 112 → 102 mm, real − twin clearance −6.2 → −5.2 cm; on the withheld Silver wrist camera better in 20 of 21. The estimator alone on that camera: 17.7 mm RMS, p95 42 mm | `a7/` |
| Prediction (A8, E2) | – | Free-run prediction vs holding still, robust RMS: 1 s 32.3 vs 34.4 mm (better in 41 of 46, p = 3e-7), 0.33 s −0.2 mm, 0.1 s none; the live corrected twin 0.5 mm better at 1 s. Error dominated by the static gap | `a8/prediction_summary.json` |
| Timing (A8) | frame p95 11–17 ms | frame p95 15.5 ms (10.9–18.1), CBF 5.8 ms p95; hand state age 137 ms, depth age 144–153 ms, estimator 245 ms (p95 405) | `a8/` |

Claims affected: §1 item 3 and §5.2 (failures from latency when the person moved fast) are replaced by the approach
rate and the joint CBF-infeasibility + twin-error mechanism; §1 item 6 and §5.3 (guard 24 %, conflict 19 %) are
corrected above; §5.7 grip missing 29 % is idle time, not motion; §1 item 8 (warm-up) is now tested: no overall gain,
calibration across days a large gain.

### 5.1 E3: the CBF cut contact, at natural speed it did not prevent it

"Depth inside the box" counts frames, with commands on and the deadman pressed, in which sheet depth points fall
inside the detected obstacle's prism. It is a contact proxy until the overhead images confirm it (A1).

| Obstacle | Condition | Runs with depth inside the box | Frames inside per run, median (range) | 5th-percentile real clearance > 0 |
| --- | --- | --- | --- | --- |
| box_1 | CBF on | 3 of 5 | 10 (0–54) | 4 of 5 |
| box_1 | CBF off | 5 of 5 | 161 (147–245) | 0 of 5 |
| box_2 | CBF on | 1 of 4 | 0 (0–79) | 3 of 4 |
| box_2 | CBF off | 4 of 4 | 101 (67–133) | 0 of 4 |

- Pooled, 80 of 81 on/off pairs favour the CBF (Mann–Whitney on per-run frame counts, p < 0.001). Runs were
  interleaved but share the day's drift.
- Median 5th-percentile real clearance: +3.1 cm with the CBF, −11.1 cm without.
- Even in the twin, clearance fell below the 9.5 cm margin in all 9 CBF-on runs, and the twin sheet entered the
  capsule in 3. Clearance rows were relaxed on 10–48 % of CBF updates.
- In live_182231 the twin kept 8.3 cm while real depth entered box_2 for 79 frames: twin error.

### 5.2 Speed and latency: the person moved faster than the loop reacts

Computed from the four grips in `twin.npz` (60 Hz) over 49 closed-loop runs: 30 Hz resampling, 0.23 s median
filter, glove jumps above 1.5 m/s removed, moving samples above 2 cm/s *(first pass)*.

| Quantity | Value |
| --- | --- |
| Human grip speed, run median of p50 | 9.4 cm/s |
| Human grip speed, p95 per run | median 33 cm/s, range 24–40 cm/s |
| Share of moving time above the robots' 15 cm/s cap | median 28 %, range 18–44 % |
| Robot grip speed, p95 per run | median 14.8 cm/s (at the cap) |
| Robot lag behind the human corner on its side (velocity cross-correlation) | median 0.50 s, IQR 0.47–0.53 s |
| Commanded vs delivered robot speed (review.txt, live_175723) | 12–14 cm/s commanded, 5–10 cm/s delivered |

The lag is measured from the twin's human-corner input, which already trails the real hand by the glove pipeline
(capture age p95 0.17–0.23 s in the 18 November glove test). The real hand-to-robot delay is therefore about
0.65–0.75 s. The chain: camera capture and perception (gloves 15 Hz, sheet 5 Hz), hand fusion, the twin's fixed
0.15 s delay, CBF at 15 Hz, bridge, and the arm's 0.2–0.8 s joint-velocity response (18 November).

A first-order envelope: the margin covers twin error plus leader speed × latency. With a 9.5 cm margin, about
4 cm of twin error and 0.7 s of latency, the loop keeps up with leaders up to about 8 cm/s. That is near the
median hand speed and far below its p95. The Isaac study validated leaders at 0.1 m/s or less and assumed a
leader acceleration bound of 0.3 m/s². **The hardware failures measure the speed limit of the current
implementation; they do not show that the method fails at the speeds it was designed for.** A2 tests this per
frame.

### 5.3 CBF and stretch guard: when each acted, and when they conflicted

From `twin.cbf.jsonl.gz`, CBF updates at 15 Hz with commands enabled and all grips present *(first pass)*.
**CBF active:** the CBF changed the plain-following command by more than 1 cm/s at either robot.
**Guard active:** the guard changed the CBF's output by more than 1 cm/s. **Conflict:** both active in the same
update, with the guard's change opposing the CBF's. **Guard speed-limited:** the guard could not meet every
pair's limit within the speed bound.

| Runs | CBF active | Guard active | Conflict | Guard speed-limited | Depth inside the box (frames per run) |
| --- | --- | --- | --- | --- | --- |
| E3 CBF on, 9 runs | median 66 % (58–77 %) | median 24 % (15–30 %) | median 19 % (11–27 %) | 3–7 % | median 0 (0–79) |
| E3 CBF off, 9 runs | – | median 83 % (70–93 %) | – | 2–10 % | median 147 (67–245) |
| E4 guard on: live_185508, live_190001 | 79 %, 89 % | 39 %, 50 % | 30 %, 45 % | 4 %, 15 % | 91, 92 |
| E4 guard off: live_185038, 191632, 192103 | 45–54 % | (not applied) | – | – | 35, 3, 17 |
| E5, 25 runs, CBF on | 65–82 % | 14–42 % | 12–40 % | 1–16 % | 0–45 |

- **Each single-layer condition shows what the other layer prevents.** With the guard off (E4), the CBF kept
  clearance by stretching the sheet. With the CBF off (E3), the guard kept the sheet slack and the sheet lay on
  the box. Share of commanded time in which a measured robot-to-hand span reached the sheet's full length (the
  twin had to pull the hand grip in, `within_reach`), from `twin.npz` *(first pass)*:

  | Layers on | Runs | Span at the sheet's length | Depth inside the box, frames per run |
  | --- | --- | --- | --- |
  | CBF only (guard off) | 3 | median 35 % (3–48 %) | median 17 (3–35) |
  | CBF and guard | 12 (E3 and E4, no distortion) | median 27 % (1–57 %) | median 5 (0–92) |
  | Guard only (CBF off) | 9 | median 9 % (0–65 %) | median 147 (67–245) |

  A span at full length means the sheet was taut or a grip estimate was off; A6 separates the two with the bag's
  raw grips and the wrist force. With both layers on, the CBF changed the command more and the sheet entered
  the box more than with the CBF alone, because the guard resisted the CBF's clearance moves.
- **Moments with no solution occur in almost every run.** When the person pulls the sheet deep onto the
  obstacle, keeping clearance needs spans longer than the slack limit or motion beyond the workspace box. No
  controller satisfies all of these; today's strict priority (the guard runs after the CBF, the bridge walls
  after both) gives up clearance. The other possible outcome, giving up slack, ends with the sheet over-stretched
  or a corner pulled out of a gripper. In all 40 CBF-on runs the CBF relaxed its clearance rows while the guard
  or a wall was also limiting, in a median 24 % of commanded updates (10–52 %); the twin's own sheet touched the
  obstacle (virtual collision) in 20 of them *(first pass)*. These moments are not failures of perception or
  prediction and are classified from the logs, not by run (A2b).
- **The weights are a design choice not yet tuned here.** The guard's gain (2 s⁻¹) and slack (3.5 cm), the CBF's
  soft-row weights and the priority between the two can move the system toward clearance or toward slack.
- **Three measurement cautions.** (i) The robot–robot pair started about 1 cm beyond its limit at the start pose,
  so the guard trimmed commands even in plain following; separate that pair from the hand pairs (this likely
  explains the 70–93 % guard activity with the CBF off). (ii) The guard's logged spans include glove jumps
  (single updates with pairs metres "too long"); filter them before use. (iii) The twin pulls a measured hand grip
  inward whenever a span exceeds the sheet (`cloth.py` `within_reach`), so the twin and its recorded grips cannot
  show stretch. Real spans must come from the bag's raw grips.
- **Drift and a disconnected corner show in depth.** The logs and lab notes record no corner pulled out, only
  Silver's corner moving in its fingers before E3 (15:57). A drifting twin or a corner that slipped shows as a
  twin − depth error far above its post-fit level for a long period; `twin.depth.npz` holds the depth points per
  frame, so these episodes can be found in every run (A2b, A3).

### 5.4 Workspace limits: the arms could not go where the CBF asked

Each bridge holds its arm's grip inside a box around the grasp grip (`bridge.yaml`, MoveIt-checked on
19 November): x ±15 cm, y ±12 cm, z −33/+9 cm. The box is a wall: outward motion is slowed near a face and held at
it. The twin and the CBF do not know the boxes, so the CBF plans robot motions the bridges then refuse. From the
final commands in `twin.cbf.jsonl.gz` and the robot grips in `twin.npz`, per commanded update *(first pass)*:

| Runs | At least one arm's outward command clipped by its wall | At least one grip within 1 cm of a face |
| --- | --- | --- |
| E3 CBF on, 9 runs | median 69 % (46–80 %) | median 76 % |
| E3 CBF off, 9 runs | median 64 % (48–93 %) | median 69 % |
| E4 guard on, 2 runs | 56 %, 63 % | 48 %, 72 % |
| E4 guard off, 3 runs | median 26 % (24–47 %) | median 63 % |
| E5, 25 runs | median 66 % (28–91 %) | median 72 % |

"Clipped" means the commanded outward speed exceeded the wall's allowance (2/s × distance left) by more than
1 cm/s. The faces hit most often were the top (z+, only 9 cm above the grasp), the faces toward the other arm
(Blue x+, Silver x−) and the faces toward or away from the person (y). The person's hands travelled 45–70 cm in a
run; each box is 30 × 24 × 42 cm.

- **Some safety failures are reach failures.** When the CBF needs a robot to rise or move further than its box
  allows, no clearance-keeping motion is available to it, whatever the twin's accuracy or the loop's speed.
  Plain following hit the walls as often (CBF off, 64 %), so the person's motions exceeded the setup's reach in
  general, not only when the CBF acted.
- **A planner that ignores the walls overstates its authority.** The CBF's clearance prediction assumes robot
  motion that does not happen. Adding the box faces as constraints in the CBF would let it pick a motion inside
  the reach, or report that none exists.

### 5.5 The twin–reality gap: closed by calibration, then drifting

| Twin | Twin − depth median (mm) | MAD (mm) | p95 abs (mm) |
| --- | --- | --- | --- |
| Nominal, 20 Nov, 6 runs | −50 to −84 | 25–46 | 124–140 |
| Fitted, right after the fit (live_162658) | +1.5 / +3.0 | – | – |
| Fitted, E3 CBF-on, 9 runs (mean) | −31 | 30 | 105 |

Negative means the twin is above the real sheet. The real-minus-twin clearance on CBF-on E3 runs had a median of
−4.3 cm (−9.9 to +1.1), against −9.1 to −12.5 cm with the nominal twin on 20 November. Across 49 closed-loop runs
it follows the twin's whole-sheet depth residual with r = 0.71 and a slope of 1.3 *(first pass)*. Candidate causes
of the drift: grip points that change between holds (they did not transfer between warm-ups), Silver's corner
moving in its fingers (seen at 15:57), and a fit made only before the runs.

### 5.6 E5: warm-up from deliberately wrong twins

**Parameters.**

| Distortion | Distorted → after the fit (E1 reference) | Recovered |
| --- | --- | --- |
| D1 stretch ×0.8 | 985 → 1047 (1231) | 27 % of the log distance; bend fitted to 7.7e-6 (flat region) |
| D5 bend ×30 | 4.2e-4 → 7.9e-6 N m (strip 1.4e-5) | Yes; identified on both sides |
| D3 hands +3 cm | hand z −5.1 / −5.7 → −5.2 / −5.6 cm (−8.1 / −8.7) | No; stretch went ×3.2 instead (cause open, A4) |
| Combined | stretch 985 → 1167; hands −5.1 / −5.7 → −5.5 / −5.6 cm; bend unchanged (fit pointed stiffer, at the search edge, not applied) | Stretch 76 %; hands and bend no |
| Stretch ×10 | – | Not visible: above the fit, a slack sheet's sag is set by geometry |

**Error against depth on the warm-up itself** (in-sample, `fit_apply/result.json`, start → fitted):

| Warm-up | Grip stage, still hold (mm) | Stretch stage (mm) |
| --- | --- | --- |
| 135705 (E1) | 12.6 → 10.7 | 28.8 → 28.1 |
| 155730 (E1, before E3) | 10.4 → 8.7 | 22.7 → 22.2 |
| 221450 (D1) | 13.8 → 12.1 | 35.8 → 34.4 |
| 225425 (D5) | 14.7 → 12.6 | 33.3 → 30.8 |
| 233926 (D3) | 13.3 → 12.9 | 39.3 → 35.7 |
| 004604 (combined) | 13.9 → 10.8 | 48.6 → 33.5 |

**Error against depth in the closed-loop runs before and after the warm-up** (run means of the two depth cameras, Blue wrist and overhead):

| Distortion | Runs before / after | Median (mm) | MAD (mm) | p95 abs (mm) | Points > 30 mm | Real − twin clearance (cm) |
| --- | --- | --- | --- | --- | --- | --- |
| D1 stretch ×0.8 | 2 / 3 | −15 / −21 | 28 / 32 | 96 / 104 | 50 / 54 % | −1.8 / −3.5 |
| D5 bend ×30 | 3 / 3 | −12 / −13 | 28 / 26 | 102 / 85 | 50 / 42 % | −2.0 / −2.0 |
| D3 hands +3 cm | 3 / 4 | −25 / −33 | 28 / 32 | 101 / 117 | 54 / 59 % | −4.2 / −7.0 |
| Combined | 3 / 3 | −9 / −13 | 26 / 30 | 86 / 91 | 45 / 53 % | −2.6 / −2.7 |

D1's first run (live_202451, 96 % of grips missing) is excluded. The fit lowers the error on the warm-up it was
fitted to, by 0.4–15 mm. In the runs after it, the error is no lower; only D5's p95 and share above 30 mm fell.
These columns cannot settle the question: under one condition (E3, CBF on) the twin − depth median spans +2 to
−80 mm between runs, more than any distortion moves it, and every "after" block ran later, with more drift. The
paired replay in A4 removes both confounds.

### 5.7 E1, E4, timing and inputs

- **Stretch fit is repeatable.** 7 of 8 fits gave ×0.034–×0.041 of Style3D's nominal 30 000 (1020–1231), from
  starts at ×0.8, ×1 and bend ×30, in 40–75 s. The eighth (D3) gave ×0.13.
- **Bending is one-sided.** A ×30 stiff bend was corrected alone (D5). A softer bend is never visible: the
  stand-in's 1.9 cm bending length is below one 3 cm cell.
- **E4 is descriptive.** Depth inside the box: guard off 35, 3 and 17 frames; guard on 91 and 92 (frames inside
  the capsule: 40, 8, 36 vs 106, 129). Without the guard the CBF corrected less (§5.3). Stretch and wrist force
  are in the bags, not yet analysed; the guard's spans are not logged when it is off.
- **Timing.** Twin frame p95 11–17 ms against 16.7 ms at 60 Hz; CBF about 5 ms per update at 15 Hz.
- **Hand input.** A grip measurement was missing a median 29 % of commanded time in E3 (2–62 % per run); the twin
  then sends zero.

---

## 6. What is true, what is not yet proven, and which claims were wrong

### 6.1 Supported by our experiments

| Statement | Evidence | Strength |
| --- | --- | --- |
| The full loop runs live on two Jaco2 arms with a human leader: twin at 60 Hz, CBF at 15 Hz | 49 closed-loop runs on 21–22 Nov; frame p95 11–17 ms | Strong |
| The twin-based CBF reduces contact with real obstacles | E3: 4/9 vs 9/9 runs, p < 0.001 per run | Strong, pending the image check (A1) |
| The CBF prevents contact in simulation at leader speeds ≤ 0.1 m/s | Isaac S4/S5: contact in every no-CBF run; 7–8 cm from the box with the CBF | Strong (simulation) |
| The measured-grip stretch guard bounds pull | Isaac: 59–1146 N p95 without it, 4–7 N with it | Strong (simulation); hardware descriptive |
| The twin–reality gap is set by solver convergence, grip model and effective stretch, not by bend or shear | 20 Nov factorial and replays: bend/shear move the twin 2–14 mm against a 97 mm gap; point grips 27.7 mm vs 3 cm patch 35.3 mm and 6 cm patch 42.6 mm; stretch fit took −50…−84 mm to ±14 mm | Strong (one sheet) |
| A 40–75 s still-hold fit gives a repeatable effective stretch | 7 of 8 fits within ×0.034–×0.041 | Strong (one sheet, one solver setting) |
| Bending is identifiable only on the stiff side at this mesh | D5 corrected; soft side flat in every fit | Moderate |
| The gap drifts within a session | Twin − depth +2 mm after the fit, −20 to −80 mm within 10–50 min | Moderate (one session) |
| The clearance gap is observable from the depth residual | r = 0.71, 49 runs | Moderate (first pass; pooled) |
| The robots lag the human by about 0.5 s and saturate at 15 cm/s; the person moved at p95 33 cm/s | `twin.npz`, 49 runs | Moderate (first pass) |
| The CBF and the stretch guard act often and pull against each other | CBF changed the command in 58–89 % of updates; the guard opposed it in 11–45 % (§5.3) | Moderate (first pass) |
| Alone, the CBF keeps clearance by stretching the sheet; alone, the guard keeps slack and lets the sheet touch | Span at full length 35 % (CBF only) vs 9 % (guard only) of commanded time; depth inside the box median 17 vs 147 frames per run (§5.3) | Moderate (first pass; CBF-only n = 3) |
| The arms spent much of the commanded time at their workspace walls, and the CBF plans without them | Outward command clipped in a median 64–69 % of updates in E3 (§5.4); no workspace terms in the twin or CBF code | Moderate (first pass) |
| Self-contact makes the twin irreproducible | Identical runs 21–44 mm apart with it, 0.2 mm without | Strong |
| Style3D's batched worlds are coupled | One world 10× softer moved its neighbour 50 mm | Strong |
| Calibration matters more than visual correction | Isaac: true coefficients −52 %, correction −15 %; perfect observer adds nothing | Strong (simulation) |
| Vision halves the observer's error | Isaac S1b | Strong (simulation) |
| Online adaptation is inert | Isaac: 0–4 moves in 62 updates | Strong (simulation) |

### 6.2 Not yet proven

| Statement | What is missing | Analysis |
| --- | --- | --- |
| The sheet touched the box in the flagged runs | Image confirmation of the depth proxy | A1 |
| Twin error and latency, not limited authority, caused the CBF-on contacts | Per-frame attribution | A2 |
| The loop is safe below a measurable leader speed | A speed–clearance relation (hardware per frame; simulation speed sweep) | A2, R3 |
| Which contacts and over-stretches had no solution and which were avoidable | Episode classification from the logged signals (CBF relaxed, guard limit, workspace wall, contact evidence) | A2b |
| The guard kept the real spans within the sheet's slack, and no corner was pulled out of a gripper | Spans from the bag's raw grips; grip-loss detection; wrist force | A2b, A6 |
| Which contacts happened because the needed robot motion lay outside the workspace box | Per-frame attribution with the faces hit; offline re-solve of the CBF with the box faces as constraints | A2, A2b |
| A CBF that knows the workspace, or a larger workspace, would have avoided those contacts | Counterfactual | R7 |
| Retuned weights between slack and clearance give a better trade-off | Not tried on this setup | R6 |
| The warm-up improves the twin on later runs | Paired replay of the same runs through distorted and fitted twins | A4 |
| Hand height is identifiable from the warm-up | D3 and combined did not recover it; the fit used the same two cameras (Blue wrist, overhead) as every other fit, so the cause is open | A4, R2 |
| A depth-calibrated margin or an online refit would have prevented contact | Counterfactual | A3, R3, R4 |
| Visual correction improves the twin on hardware | Free-run vs corrected replay on raw depth | A7 |
| The estimator is accurate against an independent reference | One withheld-camera replay (MAD 12.7 mm, coverage 91 %), most frames flagged degraded | A7 |
| The guard bounds pull on the real sheet | Force analysis; F/T gates H5/H6 never closed | A6 |
| Generality to carbon, other fabrics, other operators, more obstacles | Not tested | Limitation |

### 6.3 Claims in our earlier documents that the data contradict or that are superseded

| Earlier claim | Where | What the data say |
| --- | --- | --- |
| "The CBF prevents contact; the sheet stayed 7–8 cm from the box" | Status report 16 Nov, Summary and §3.4 | True in Isaac at ≤ 0.1 m/s. On hardware at natural speed, contact proxy in 4 of 9 CBF-on runs |
| A 4 cm margin (twin error 2 cm + 0.1 m/s × 0.15 s) is enough | Test guide §3.2 | Hardware twin error up to 10 cm, latency about 0.7 s; 9.5 cm was used and was not enough at p95 hand speeds |
| Robot speed limited to 0.1 m/s; first obstacle virtual so no trial can touch | Status report §1 | Hardware used 0.15 m/s and real boxes; CBF-off runs put the sheet on the box |
| The warm-up identifies bend and shear | Demo plan §4.5; status report §2.4 | Hardware bank cost changed 0.3 mm over ×1/16–×16 on a 26–28 mm residual; bend/shear cannot explain the gap |
| Bending length 4–8 cm, so warm-up must create slack to see bending | Demo plan §4.5 | Measured 1.9 cm, below one twin cell |
| Debiased identification by time-resolved cost and fold reset | Status report §4.1 (E1) | Not run on hardware; replaced by the still-hold grip + stretch fit |
| Visual correction improves the twin | Status report claim 4 | Isaac only (15 %); corrected twin was 50–85 mm off on 20 Nov |
| Ensemble members and bank worlds are independent | Research §3; demo plan §4.5 | Coupled through Style3D's global solve |
| A finer mesh is needed for accuracy | Research §15 (17 × 17 to 25 × 25 online, 57 × 57 offline) | With point grips every mesh from 14 × 14 to 56 × 56 is within 7 mm (median) |
| Glove grips accurate to 2–7 mm | Test guide §2.1; status report §3.1 | Simulation. On hardware the template tag-to-pinch offset was 4.3 cm off, and grips were missing a median 29 % of commanded time |
| Online adaptation is part of the loop | Demo plan §4.5 | Inert in Isaac; off on hardware |
| Clearance and bounded pull hold together | Status report 16 Nov, Summary points 1–2; sim report S4 | In Isaac, with slow carries that stayed above the obstacle. On hardware, when the person pulled the sheet deep onto the obstacle, both could not hold; the guard's priority gave contact |

---

## 7. Claims and contributions for the paper

**Framing (decided 25 November): gap-centred.** **Working title:** *Closing the Twin–Reality Gap for Human–Robot Fabric Transport: Calibration, Online
Monitoring and Measured Safety on Real Hardware.*

**Contributions.**

1. **System.** A live perception–twin–CBF loop for human-led four-corner sheet transport on two Jaco2 arms, with
   a measured-grip stretch guard that bounds pull without trusting model tension.
2. **Safety measured on the real sheet.** Clearance audited from depth, independent of the twin, over 18
   interleaved CBF-on and CBF-off runs on two real obstacles at natural human speed. Each close approach is
   attributed to twin error, latency or speed, workspace limits, limited authority, or lost input, and cases
   where clearance and the slack limit cannot both hold are separated from avoidable failures.
3. **The twin–reality gap and its calibration.** What sets the gap; a 40–75 s still-hold fit that closes it;
   tests from deliberately wrong twins, judged both by recovered parameters and by the twin's error against
   depth before and after.
4. **The gap is observable online.** The depth residual predicts the clearance error, which gives a measured
   margin and a trigger for refitting.
5. **Supporting simulation.** The Isaac decomposition (calibration outweighs correction; the guard is necessary),
   re-run with the hardware-era settings, plus a leader-speed sweep that maps the operating envelope.

**Claims and their status.**

| Claim in the paper | Evidence | Status |
| --- | --- | --- |
| C1 The loop runs live with a human at 60 Hz | Timing logs | Ready (A8) |
| C2 The CBF reduces contact with real obstacles | E3 | Ready after A1 |
| C3 Remaining failures come from twin error and latency at natural speed, and from the arms' workspace limits; the loop's safe speed is measurable | E3 logs, speeds, wall clipping | Needs A2, R3, R7 |
| C4 Numerics, grip model and effective stretch set the gap; a short fit closes it | 20–21 Nov | Ready (A5) |
| C5 The warm-up corrects stretch and a stiff bend, and lowers twin error on later runs | E5 | Parameters ready; error claim needs A4 |
| C6 The gap is observable online and sets a measured margin | 49 runs | Needs A3 |
| C7 The guard is necessary for bounded pull | Isaac; E4 | Ready from simulation; hardware descriptive (A6) |
| C8 Visual correction helps | Isaac | Secondary; hardware needs A7 |
| C9 Clearance and slack conflict when the person pulls the sheet onto the obstacle. Alone, the CBF stretches the sheet and the guard lets it touch; together, the priority decides | E3 CBF off, E4 guard off, both-on runs; CBF and guard logs | First pass ready; needs A2b, A6; the weight trade-off needs R6 |

Do not claim: a safety guarantee on the real sheet; material identification (the fitted values are effective
values for one solver setting and one mesh); bend or shear identification; online adaptation; generality beyond
one sheet, one operator and two obstacles; that contacts in no-solution episodes are failures of perception or
prediction; that the current weights between slack and clearance are tuned.

---

## 8. What we need: the analyses

Freeze the run list first (`runs.csv` regenerated, exclusions from the lab log) and produce every table from one
script. The run is the statistical unit. Report per obstacle and pooled, with exact permutation tests and
bootstrap intervals.

### 8.1 Hardware analyses

| # | Question | Data | Method and tool | Output | Effort |
| --- | --- | --- | --- | --- | --- |
| A1 | Did the sheet touch the box? | Bags of every run with depth inside the box; overhead preview | Extract flagged frames; label contact blind to condition; validate the third-closest-point proxy | Contact counts per condition; validated proxy | 0.5 day |
| A2 | Why did CBF-on runs come close? | Per-frame audit clearance; `twin.npz` grips; `twin.cbf.jsonl.gz`; `twin.status.jsonl`; review.txt | New script, per frame inside the margin (below): twin error, latency and speed, authority, input loss; plus clearance against hand speed and acceleration | Attribution per condition; speed–clearance curve; the speed limit of the current loop | 1 day |
| A2b | When did the CBF act, when did the guard act, and when did they fight? | `twin.cbf.jsonl.gz` (nominal, CBF and final velocity, status, guard pairs), bag grips (TF, hand states), depth near each grip, wrist force | Timeline per run (protocol below); robust spans from raw grips; feasibility test per update; grip-loss detection | Seconds and episodes of CBF action, guard action and conflict per run; contact and over-stretch split into avoidable and conflict cases | 1 day |
| A3 | What drives the drift, and can depth correct it? | All 21–22 Nov runs | (i) residual over time, with drift episodes defined as in A2b step 4; (ii) refit grips on each run's first still seconds, keep stretch, replay, re-audit; (iii) regress the clearance gap on the residual near the obstacle; split-conformal margin trained on box_1, tested on box_2 | Drift figure; gap after refit; margin covering 95 % of the gap | 1.5 days |
| A4 | Does the warm-up improve the twin? | E5 runs and warm-ups; E3 and 20 Nov runs | Protocol below | Paired error before/after per distortion; parameter recovery; identifiability table | 1 day GPU |
| A5 | Is the fit repeatable? | 8 fits | Stretch, grips, bending verdict, fit time; held-out hand-cue error (`grip-check`) | E1 table | 0.25 day |
| A6 | What does the guard cost and buy? | E4 and E3 bags | Grip-pair distances from the bag's raw grips against the guard's limits (the guard logs no spans when it is off); wrist force change from the arming baseline (relative, H5 open); CBF activity and contact with and without the guard (A2b) | Descriptive E4 figure: clearance against stretch | 0.5 day |
| A7 | Does correction help on hardware; is the estimator accurate? | E3 runs with `estimate.npz` | Free-run vs corrected vs live twin on raw depth; `estimator-withheld`, after explaining the degraded flags | Hardware counterpart of the Isaac 15 %; independent estimator error | 1 day GPU |
| A8 | Prediction and timing | All runs | `prediction-eval` at 0.1, 0.33, 1 s; frame time, lag, CBF time, latency chain per stage | E2 and E7 table | 0.25 day |

**A2: attribution of each frame inside the margin.** Align the audit's per-frame real clearance with `twin.npz`
and the CBF log, and label each frame:

1. **Twin error:** the twin's clearance is above the margin while the real clearance is below it.
2. **Latency and speed:** the human corner moved faster than the robots can follow (above 15 cm/s, or the robot
   at its cap) within the latency window before the frame, or the leader acceleration exceeded the CBF's
   0.3 m/s² bound.
3. **Workspace limit:** the command needed outward motion at a box face and the bridge's wall clipped it. Record
   the face. Re-solve the CBF offline with the box faces as constraints: if no clearance-keeping motion exists
   inside the boxes, the frame is reach-limited; if one exists, the CBF's ignorance of the walls cost it.
4. **Authority:** clearance rows relaxed or the stretch guard overrode the CBF.
5. **Input loss:** commands were zero because a grip measurement was missing.
6. **No solution:** the CBF relaxed its clearance rows while the stretch guard or a workspace wall was also
   limiting (A2b). Report these apart from the other five.

Labels can overlap, so report each combination. Plot real clearance against hand speed in the preceding 0.7 s
and fit the speed at which the margin is first violated. This turns the failures into the operating envelope of
the current implementation.

**A2b: CBF and guard timeline, conflicts and their outcome.** Per CBF update (15 Hz), with commands on:

1. *CBF active:* ‖CBF output − plain following‖ > 1 cm/s at either robot; also log relaxed clearance rows.
2. *Guard active:* ‖final command − CBF output‖ > 1 cm/s; *guard limited:* the guard could not meet every pair's
   limit within the speed bound. Report the robot–robot pair separately: it started about 1 cm beyond its limit.
3. *Workspace:* an arm at a box face with its outward command clipped (which face, for how long).
4. *Conflict:* both active with opposing changes. Re-solve each update offline with the clearance rows and the
   pair limits both hard: infeasible means no robot motion could satisfy both at that moment.
5. *Outcome of each conflict episode:* real clearance from depth (contact or not), real spans from the bag's raw
   grips after removing glove jumps (the twin clamps its grips to the sheet's reach, so `twin.npz` shows only
   when a span reached full length), wrist force change, and drift or a disconnected corner: twin − depth error
   above its post-fit level for a sustained period. Set the threshold from the residual distribution right after
   the fit (for example its p95) and the duration from the twin's correction time; both are to be derived, not
   assumed. Where the error is concentrated near one corner, label it a disconnected corner.
6. *Report:* seconds and episodes of each state per run (CBF, guard, wall, conflict); episode outcome as
   clearance kept, contact, or over-stretch, drift or a disconnected corner; each episode classified by the rule
   below.
7. *Single-layer baselines:* report the guard-off runs (E4) as the CBF acting alone, which keeps clearance by
   stretching, and the CBF-off runs (E3) as the guard acting alone, which keeps slack and lets the sheet touch.
   Both-on runs sit between them, set by the priority.

**Episode classification, from the logs only.** Deep-pull moments occur in almost every run, so the evaluation
classifies each episode in which clearance or slack was lost, not each run. The signals:

| Signal | Source |
| --- | --- |
| CBF reports no solution: clearance rows relaxed (soft slack > 0) | `twin.cbf.jsonl.gz` status, slack |
| Stretch limit hit: guard changed the command, or could not meet every pair limit | `twin.cbf.jsonl.gz` stretch_guard |
| Workspace limit hit: an arm at its MoveIt-checked box face with the outward command clipped | Final command and robot grip against `bridge.yaml` |
| Contact: depth inside the obstacle prism; the twin's sheet touching the obstacle (virtual collision); or excessive twin − depth or estimate − depth error in the contact region near the obstacle | `audit.json` per frame, `twin.status.jsonl`, `twin.depth.npz`, `estimate.npz` |
| Over-stretch or a disconnected corner: a span at or past the sheet's length from the raw grips, or sustained excessive twin − depth error near a corner | Bag grips, `twin.depth.npz` |

| Class | Rule |
| --- | --- |
| No solution | Contact or over-stretch while, within the latency window before it, the CBF reported no solution and the guard or a wall was also limiting |
| Reach-limited | Contact while an arm was at a wall with its outward command clipped, the guard not limiting |
| Avoidable: twin error | Contact while the CBF reported clearance above the margin and no limit was active |
| Avoidable: latency and speed | Contact while the CBF reported no solution with no guard or wall limit, the person moving faster than the arms follow |
| Input loss | Contact while commands were zero for a missing grip |

**A4: warm-up evaluation by error, not only by parameters.**

1. *Parameters:* recovered value against the E1 reference and the measured strip bending (§5.6).
2. *On the warm-up (in-sample):* still-hold and stretch-stage error before and after the fit (§5.6), and the
   held-out hand-cue part of the same warm-up (`grip-check`).
3. *Closed loop before and after (as run):* twin − depth median, MAD, p95, share above 30 mm, real − twin
   clearance and contact proxy (§5.6), with time since the fit as a covariate.
4. *Paired replay (the test):* replay each E5 run's recorded grips through the distorted twin, the fitted twin
   and the E1 reference twin over identical windows (`twin-compare`, `identify --mode evaluate`). Report paired
   differences per run. This removes run-to-run spread and drift.
5. *Calibration across days:* the same paired replay for the E3 runs (fitted vs the 20 November nominal twin)
   and for the 20 November runs (nominal vs fitted).
6. *Hand-height identifiability:* run `identify --mode sensitivity` on warmup_1_1_233926 (D3) and
   warmup_1_1_155730 (E1) for hand height and stretch, and report their correlation. Silver's camera loss is not
   the cause: the fits never used that camera.

### 8.2 Simulation re-runs with the hardware-era settings

The Isaac study of 15–16 November used settings that changed during the hardware tests. Re-run it with the
settings the hardware ended with, so simulation and hardware describe the same system.

| Setting | Isaac study (tag `sim-eval-2026-11-16`) | Hardware, 21–22 Nov |
| --- | --- | --- |
| Grip model | 3 cm patch (2 × 2 particles) | One held particle per corner, fitted per warm-up |
| Self-contact | On | Off |
| Stretch | Nominal | Fitted, ×0.034–×0.041 |
| Bending, density | Package defaults, 0.14 kg sheet | Strip-measured 1.4e-5 N m, 0.215 kg/m² |
| Identification | Bank fit of bend and shear | Still-hold grip fit, stretch line search, bending stage (`fit-apply`) |
| Warm-up | 2 and 4 cm insets (13-hold extended) | 194 s, 24 holds: robot insets, narrowing, lifts, shifts, and person hand moves of 15–25 cm |
| Online adaptation | On | Off |
| CBF margin, robot speed | 4 cm, 0.1 m/s | 9.5 cm, 0.15 m/s, 36 deg/s per joint |
| Stretch-guard slack | 3 cm | 3.5 cm |
| Obstacle | Table box with a circular capsule | Detected 20-face prism with a fitted capsule |
| Leader motion | Scripted carry (0.08 m/s in the rehearsal script) | Natural, p95 0.33 m/s |
| Arm model | Plant's Cartesian servo | Joint velocity, 0.2–0.8 s lag, 65–99 % delivered |

| # | Re-run | Question | Output |
| --- | --- | --- | --- |
| R1 | S3 replay decomposition with point grips, self-contact off and the fit-apply calibration | Do "calibration outweighs correction" and the 15 % correction gain hold for the current twin? | Updated Table I of the sim report |
| R2 | S2 identification with `fit-apply` on the 14 recorded datasets, plus E5-style distortions with known truth, with the hardware's two depth cameras (Blue wrist, overhead) | Ground truth for E5: is hand height identifiable, and why did D3 fail? | Recovery table with truth |
| R3 | S4 closed-loop carry with hardware settings; leader speed sweep 0.05–0.35 m/s; arm lag 0–0.8 s; margin 4–15 cm | Where is the safe-speed envelope? Does it match the hardware speed–clearance curve from A2? | Envelope figure |
| R4 | Recorded human hand paths from the E3 bags drive the Isaac plant (`run_teleop_replay.sh`) | Would a depth-calibrated margin, an online grip refit or a faster arm have avoided the hardware contacts? | Counterfactual table with real human motion |
| R5 | Attribution check: inject twin error and latency separately with known truth | Does A2's labelling recover the injected cause? | Validation of A2 |
| R6 | Weight and priority sweep between stretch resistance and obstacle avoidance (guard gain and slack, CBF soft-row weights, strict priority vs weighted), including a deep-pull carry where both cannot hold | Which setting moves the system toward clearance or toward slack, and at what true pull and grip load? | Pareto curve of clearance against pull, from plant truth |
| R7 | Workspace: the hardware boxes imposed on the plant's arms; CBF with and without the box faces as constraints; boxes enlarged (for example the reach without the wrist-singular band) | How many contacts are reach-limited, and how many does a workspace-aware CBF or a larger reach remove? | Contact and clearance by workspace setting |

The plant needs an actuator lag model matching the measured joint-velocity response (test guide §8.2) before R3
and R4. The 19 November `run_twin_check.sh` check (0.6 m descent at 15 cm/s, 9.5 cm margin, 6.25 cm clearance) is
the starting configuration.

---

## 9. Paper structure and figures

Eight RA-L pages (six plus two paid).

| Section | Pages | Content | Figure or table | From |
| --- | --- | --- | --- | --- |
| I. Introduction | 0.75 | Human-led sheet transport; why the twin's distance from reality decides safety | – | – |
| II. Related work | 0.5 | §3 of this plan | – | §3 |
| III. System | 1.25 | Observer, twin, clearance CBF, stretch guard, bridges, latency chain | Fig. 1: cell and loop; Table I: timing per stage | A8 |
| IV. Twin–reality gap and calibration | 1.25 | What sets the gap; the still-hold fit; wrong-twin tests judged by parameters and by error | Fig. 2: residual over the sheet, 20 vs 21 Nov; Fig. 3: paired error before/after warm-up; Table II: identifiability | A4, A5, R2 |
| V. Online gap monitoring | 0.75 | Residual predicts clearance error; drift; measured margin | Fig. 4: gap vs residual and drift | A3 |
| VI. Hardware obstacle study | 1.25 | CBF on vs off; attribution; speed envelope; CBF–guard conflicts; guard on vs off | Fig. 5: per-run real clearance; Fig. 6: attribution, speed–clearance, and a CBF–guard timeline of one conflict episode; Table III: contact and over-stretch, split into avoidable, reach-limited and conflict cases | A1, A2, A2b, A6 |
| VII. Simulation | 0.75 | Decomposition re-run; speed sweep; replay of real hand paths | Table IV; Fig. 7: envelope | R1, R3, R4 |
| VIII. Limitations, future work, conclusion | 0.5 | §6.2, §11 | – | – |

Video: box_1 with the CBF on and off, side by side from the bag's overhead preview, plus phone footage if any.

---

## 10. Schedule to 1 December

1. **Wed 25 Nov.** Housekeeping (§4.4); A1; A5; start A4 paired replays overnight.
2. **Thu 26 Nov.** A2 attribution and speed–clearance; A2b CBF–guard timeline and conflicts; A3 drift and per-run
   refit; A8. Start R1 and R2 overnight.
3. **Fri 27 Nov.** A3 margin; A6; R3 speed sweep; R6 weight sweep; R7 workspace. Start A7 overnight. Write III and IV.
4. **Sat 28 Nov.** Write V–VII from frozen figures. First full draft to Prof. Wen.
5. **Sun 29 Nov.** R4 and R5 if time allows; video.
6. **Mon 30 Nov.** Revisions; PaperCept check.
7. **Tue 1 Dec.** Submit.

Cut in this order if time runs short: R5, R4, A7, R1. Do not cut A1, A2, A2b, A3, A4, R3, R6 or R7.

Fallbacks: if A1 confirms contact with the CBF on, report it with A2's attribution; the claim is already a
reduction. If A4's paired replay shows no gain after the warm-up, contribution 3 becomes the characterisation of
the gap and the repeatable stretch fit. If the A3 refit does not remove the drift, report the gap as observable and
the margin it requires, with online refitting as future work.

---

## 11. Gaps and future directions

1. **Speed and latency.** The current loop follows natural motion only up to about the median hand speed.
   Reduce the chain: perception age, the twin's 0.15 s delay, the 15 Hz CBF, and the arm's 0.5 s response
   (Cartesian velocity is refused at the grasp pose; joints are capped at 36 deg/s). Forecast the leader's
   motion instead of bounding its acceleration at 0.3 m/s², and run the twin ahead of the measurements rather
   than behind them. Then measure the envelope again.
2. **Clearance against slack.** Tune the weights and priority between stretch resistance and obstacle avoidance
   (guard gain and slack, CBF soft-row weights, strict priority vs a weighted trade-off) to move the system toward
   the outcome wanted in each situation; none of this has been tuned on this setup. Detect an impossible request
   (the person pulling the sheet onto the obstacle) online and tell the person by voice or a cue, rather than
   silently giving up one constraint. Replace the geometric slack limit with measured tension once the F/T gates
   pass, so the trade-off can be set in newtons against the grip's slip force.
3. **Workspace.** Accepted as a limitation of the current setup; a different setup or tuning can broaden it.
   Give the CBF the bridge's box faces as constraints, so it plans inside the reach or reports that no safe
   motion exists. Enlarge the reach: start poses with room in the directions the task needs (up and
   toward the other arm were hit most), Cartesian control at the grasp, avoiding the wrist-singular band that
   cut the boxes, and moving bases (H8).
4. **Online gap correction.** Refit grips during the run when the depth residual grows; feed depth-measured
   clearance near the obstacle to the CBF as a bias; set margins by conformal calibration on audited runs.
5. **Hand input.** Tags that stay visible while pinching, tags on both sides of the hand, a measured
   tag-to-pinch offset, a human-facing camera. Grips were missing a median 29 % of commanded time.
6. **Identifiability.** Hand height with fewer cameras; shear (never excited); soft bending (needs about 1 cm
   cells); damping (Style3D's 0.998 per substep). Joint fits with profile-likelihood intervals.
7. **Force.** Close F/T gates H5/H6 (Blue's ground loop, compensation), then use the wrench for stretch
   identification and for the pull bound.
8. **Independent reference.** A model-free surface estimator from depth (or CDCPD-class tracking) for evaluation
   and dense correction; markers on a sacrificial ply.
9. **Solver.** Convergence within the frame budget (VBD as the candidate); independent per-world solves for the
   ensemble and the bank.
10. **Generality.** Carbon ply (gate H11), heavier fabrics, more operators (human-subjects approval), more and
   moving obstacles, moving bases (H8).
11. **Hardware robustness.** Wrist camera USB cables (Silver dropped repeatedly), Blue's F/T ground loop, the
    Kinova Cartesian fault at the grasp pose, the driver's silent stream-timeout latch.
12. **Learning,** only after the simulator matches: amortised posterior inference, residual dynamics, learned
    human motion forecasts.

---

## 12. Decisions

**Decided on 25 November:**

| Question | Decision |
| --- | --- |
| Framing | The gap-centred paper of §7 |
| CBF-on contact | Report it, with the attribution and the speed envelope |
| Simulation | Re-run the simulation studies with the hardware-era settings (R1–R7) |
| Deep-pull situations | They occur in almost every run. Evaluate them per episode from the logs (the CBF reporting no solution, the workspace wall hit, the stretch limit hit, and contact detected from the twin or from excessive twin − depth or estimate − depth error near the obstacle), not by a list of runs |
| Slack-versus-clearance weights | Mention them as adjustable and not yet tuned on this setup |
| Reach limits | Report reach-limited failures as their own class. Broadening the workspace (another setup or tuning) is future work; the current limit is accepted |

**Still open:**

- [ ] First full draft on 28 November instead of 25 November.
- [ ] Accept one operator, one stand-in sheet and two obstacles as stated limitations; no more lab time.

---

## 13. Sources

Every external source cited in the repository documents, the readiness doc and the 16 November status report,
grouped by use. The tag in brackets says which document cites it.

### 13.1 Direct predecessors and human–robot fabric handling

- B. Aksoy and J. T. Wen, "Collaborative Manipulation of Deformable Objects with Predictive Obstacle Avoidance," ICRA 2024. [arXiv:2401.16560](https://arxiv.org/abs/2401.16560)
- RPI dissertation, 2025: PBD prediction and CBF for human–multi-robot fabric and composite transport. [core.ac.uk](https://core.ac.uk/outputs/664599530)
- D. Kruse, R. J. Radke and J. T. Wen, "Collaborative Human-Robot Manipulation of Highly Deformable Materials," ICRA 2015, pp. 3782–3787. [doi:10.1109/ICRA.2015.7139725](https://doi.org/10.1109/ICRA.2015.7139725), [pdf](https://sites.ecse.rpi.edu/~rjradke/papers/kruse-icra15.pdf)
- S. Makris, E. Kampourakis and D. Andronas, "On deformable object handling: Model-based motion planning for human-robot co-manipulation," CIRP Annals, 2022. [doi:10.1016/j.cirp.2022.04.048](https://doi.org/10.1016/j.cirp.2022.04.048)
- R. Ojanen, J. Fant-Male and R. Pieters, "Human-Guided Co-Manipulation of Carbon Fiber Plies," RO-MAN 2026. [arXiv:2606.11818](https://arxiv.org/abs/2606.11818)
- M. Forouhar et al., "Physics Residual Dynamics and Reduced Order Whole-Body Planning for Obstacle Aware Human Robot Cloth CoTransportation," 2026. [arXiv:2610.06641](https://arxiv.org/abs/2610.06641)
- K. Behnia, V. Kyrki and G. Alcan, "Deformable Object Manipulation under Partial Observability via Real-Time Full-Shape Estimation," 2026. [arXiv:2609.10308](https://arxiv.org/abs/2609.10308)
- Nicola et al., depth-based deformation state for human–robot co-manipulation of soft materials, 2023. [arXiv:2301.05609](https://arxiv.org/abs/2301.05609)
- Review of automated ply handling. [Taylor & Francis](https://www.tandfonline.com/doi/full/10.1080/20550340.2020.1750329)
- DrapeBot project. [profactor.at](https://www.profactor.at/en/project/drapebot/)
- A. Longhini et al., "Unfolding the Literature: A Review of Robotic Cloth Manipulation," Annu. Rev. Control Robot. Auton. Syst., vol. 8, pp. 295–322, 2025. [doi:10.1146/annurev-control-022723-033252](https://doi.org/10.1146/annurev-control-022723-033252)
- IEEE RAS, RA-L special issue "Robot Manipulation of Deformable Objects." [ieee-ras.org](https://www.ieee-ras.org/publications/ra-l/special-issues/current-special-issues/robot-manipulation-of-deformable-objects/)
- IEEE RAS, RA-L FAQ (page limits). [ieee-ras.org](https://www.ieee-ras.org/publications/ra-l/faq)

### 13.2 Cloth state estimation, twins and tracking

- J. Schulman, A. Lee, J. Ho and P. Abbeel, "Tracking Deformable Objects with Point Clouds," ICRA 2013. [pdf](https://rll.berkeley.edu/tracking/paper.pdf)
- CDCPD, Chi & Berenson. [arXiv:2101.00733](https://arxiv.org/abs/2101.00733); CDCPD2, Wang, McConachie & Berenson. [arXiv:2011.00627](https://arxiv.org/abs/2011.00627)
- Al-Zogbi et al., "Differentiable Mesh State Estimation via Factor Graph Inference," 2026. [arXiv:2609.16686](https://arxiv.org/abs/2609.16686)
- PEGS, Physically Embodied Gaussian Splatting. [arXiv:2406.10788](https://arxiv.org/abs/2406.10788)
- GaussTwin. [arXiv:2603.05108](https://arxiv.org/abs/2603.05108)
- H. Jiang et al., PhysTwin, ICCV 2025. [arXiv:2503.17973](https://arxiv.org/abs/2503.17973)
- A. Longhini et al., Cloth-Splatting, CoRL 2024. [arXiv:2501.01715](https://arxiv.org/abs/2501.01715)
- MD-Splatting / DeformGS. [arXiv:2312.00583](https://arxiv.org/abs/2312.00583)
- GarmentTracking, CVPR 2023. [arXiv:2303.13913](https://arxiv.org/abs/2303.13913)
- RaggeDi. [arXiv:2409.11831](https://arxiv.org/abs/2409.11831)
- MEDOR, Huang et al., RSS 2022 (mesh dynamics with occlusion reasoning). [arXiv:2206.02881](https://arxiv.org/abs/2206.02881)
- Action-conditioned reconstruction. [arXiv:2302.09502](https://arxiv.org/abs/2302.09502)
- T. Tian et al., "Diffusion Dynamics Models with Generative State Estimation for Cloth Manipulation," CoRL 2025. [arXiv:2503.11999](https://arxiv.org/abs/2503.11999)
- X. Liu et al., "Enabling Robust Cloth Manipulation via Inference-Time Simulator-in-the-Loop Refinement," 2026. [arXiv:2606.24552](https://arxiv.org/abs/2606.24552)
- W.-C. Li, J. Fang, S. Polisetti, Y. Song and G. Chou, "Robustness without Wrinkles: Parallel Simulation & Robust MPC for Certified Deformable Manipulation," 2026. [arXiv:2606.14188](https://arxiv.org/abs/2606.14188)
- Shape from force and a model, Frontiers 2020. [doi:10.3389/frobt.2020.00073](https://doi.org/10.3389/frobt.2020.00073); Kinect + F/T shape learning. [PMC5470473](https://www.ncbi.nlm.nih.gov/pmc/articles/PMC5470473/); VIRDO++. [arXiv:2210.03701](https://arxiv.org/abs/2210.03701)
- Touch G.O.G. [arXiv:2603.10609](https://arxiv.org/abs/2603.10609); Sunil et al. [arXiv:2212.05108](https://arxiv.org/abs/2212.05108)

### 13.3 Identification, learned dynamics and sim-to-real

- D. Zheng, S. Yao, W. Xu and C. Lu, DiffCP. [arXiv:2311.05141](https://arxiv.org/abs/2311.05141)
- P. Sundaresan, R. Antonova and J. Bohg, DiffCloud. [arXiv:2204.03139](https://arxiv.org/abs/2204.03139)
- DiffCloth. [arXiv:2106.05306](https://arxiv.org/abs/2106.05306)
- R. Antonova et al., "A Bayesian Treatment of Real-to-Sim for Deformable Object Manipulation." [arXiv:2112.05068](https://arxiv.org/abs/2112.05068)
- Y. Ru et al., "Can Real-to-Sim Approaches Capture Dynamic Fabric Behavior for Robotic Fabric Manipulation?" [arXiv:2503.16310](https://arxiv.org/abs/2503.16310)
- D. Blanco-Mulero et al., "Benchmarking the Sim-to-Real Gap in Cloth Manipulation," IEEE RA-L 9(3), 2024. [doi:10.1109/LRA.2024.3360814](https://doi.org/10.1109/LRA.2024.3360814)
- Kruzliak et al., "Interactive Learning of Physical Object Properties," IROS 2024. [arXiv:2404.07344](https://arxiv.org/abs/2404.07344)
- K. Zhang, B. Li, K. Hauser and Y. Li, AdaptiGraph, RSS 2024. [arXiv:2407.07889](https://arxiv.org/abs/2407.07889)
- PGRD. [arXiv:2607.13451](https://arxiv.org/abs/2607.13451); PhysCoRe. [arXiv:2607.20653](https://arxiv.org/abs/2607.20653)
- MeshGraphNets. [arXiv:2010.03409](https://arxiv.org/abs/2010.03409)
- Feng et al., TOG 2022. [doi:10.1145/3550454.3555464](https://doi.org/10.1145/3550454.3555464); Gong, Mao and Wang, CVPR 2024. [arXiv:2402.17664](https://arxiv.org/abs/2402.17664); Clyde et al. [doi:10.1145/3099564.3099577](https://doi.org/10.1145/3099564.3099577)
- Fabric benchmark protocols. [doi:10.1016/j.compositesa.2008.02.016](https://doi.org/10.1016/j.compositesa.2008.02.016); Boisse et al. [doi:10.1016/j.compscitech.2011.01.011](https://doi.org/10.1016/j.compscitech.2011.01.011)
- Osterberger et al., Frontiers in Materials 2023 (fibre angle). [doi:10.3389/fmats.2023.1133788](https://doi.org/10.3389/fmats.2023.1133788); FibreMap. [CORDIS](https://cordis.europa.eu/project/id/608768/reporting/fr)
- Gupta et al., wrinkle and boundary detection on dry fibre. [doi:10.1108/AA-05-2019-0094](https://doi.org/10.1108/AA-05-2019-0094)
- Locking angle and wrinkling discussion. [OSTI](https://www.osti.gov/servlets/purl/1427797)
- Profile-likelihood identifiability analysis. [PubMed 19505944](https://pubmed.ncbi.nlm.nih.gov/19505944/)
- Simulation-based inference, `sbi` documentation. [sbi.readthedocs.io](https://sbi.readthedocs.io/en/latest/)

### 13.4 Safety filters, uncertainty and conformal prediction

- A. D. Ames, X. Xu, J. W. Grizzle and P. Tabuada, "Control Barrier Function Based Quadratic Programs for Safety Critical Systems," IEEE TAC, vol. 62, no. 8, pp. 3861–3876, 2017.
- Yang et al., conformal perception-based CBF. [arXiv:2304.00194](https://arxiv.org/abs/2304.00194)
- Lindemann et al., conformal prediction for safe planning. [arXiv:2210.10254](https://arxiv.org/abs/2210.10254)
- Angelopoulos and Bates, conformal prediction tutorial. [arXiv:2107.07511](https://arxiv.org/abs/2107.07511)
- Adaptive conformal inference. [arXiv:2106.00170](https://arxiv.org/abs/2106.00170)
- Deep ensembles. [arXiv:1612.01474](https://arxiv.org/abs/1612.01474); Guo et al., calibration. [PMLR v70](https://proceedings.mlr.press/v70/guo17a.html); Kendall and Gal. [arXiv:1703.04977](https://arxiv.org/abs/1703.04977)
- Gneiting and Raftery 2007, proper scoring rules. [doi:10.1198/016214506000001437](https://doi.org/10.1198/016214506000001437)

### 13.5 Data assimilation and estimation

- G. Evensen, EnKF, 1994. [doi:10.1029/94JC00572](https://doi.org/10.1029/94JC00572)
- B. R. Hunt, E. J. Kostelich and I. Szunyogh, LETKF, Physica D 230, 2007. [doi:10.1016/j.physd.2006.11.008](https://doi.org/10.1016/j.physd.2006.11.008)
- Emerick and Reynolds 2013, ES-MDA. [doi:10.1016/j.cageo.2012.03.011](https://doi.org/10.1016/j.cageo.2012.03.011)
- Bocquet and Sakov 2013. [NPG](https://npg.copernicus.org/articles/20/803/2013/); Bocquet and Sakov 2014. [doi:10.1002/qj.2236](https://doi.org/10.1002/qj.2236)
- Whitaker and Hamill 2012. [doi:10.1175/MWR-D-11-00276.1](https://doi.org/10.1175/MWR-D-11-00276.1); Anderson 2009. [doi:10.1111/j.1600-0870.2008.00361.x](https://doi.org/10.1111/j.1600-0870.2008.00361.x); Hamill 2001, rank histograms (its link is truncated in the progress report); Fortin et al. 2014. [doi:10.1175/JHM-D-14-0008.1](https://doi.org/10.1175/JHM-D-14-0008.1); DART inflation guide. [docs.dart.ucar.edu](https://docs.dart.ucar.edu/en/latest/guide/inflation.html)
- Abedini and Dubinkina. [arXiv:2304.05858](https://arxiv.org/abs/2304.05858); IEEE CSM 2009 (ensemble Kalman filter). [doi:10.1109/MCS.2009.932223](https://doi.org/10.1109/MCS.2009.932223)
- Ceres nonlinear least squares. [docs](https://ceres-solver.readthedocs.io/latest/nnls_solving.html); SciPy `least_squares`. [docs](https://docs.scipy.org/doc/scipy/reference/generated/scipy.optimize.least_squares.html)

### 13.6 Solvers and simulation

- Chen et al., "Vertex Block Descent." [arXiv:2403.06321](https://arxiv.org/abs/2403.06321)
- Newton physics engine. [overview](https://newton-physics.github.io/newton/stable/guide/overview.html), [1.0.0 installation](https://newton-physics.github.io/newton/1.0.0/guide/installation.html)

### 13.7 Perception: depth, segmentation, tracking, hands

- Azure Kinect DK: [hardware specification](https://learn.microsoft.com/en-us/previous-versions/azure/kinect-dk/hardware-specification), [multi-camera sync](https://learn.microsoft.com/en-us/previous-versions/azure/kinect-dk/multi-camera-sync), [body joints](https://learn.microsoft.com/en-us/previous-versions/azure/kinect-dk/body-joints); evaluations [PMC7827245](https://www.ncbi.nlm.nih.gov/pmc/articles/PMC7827245/), [PMC11436157](https://www.ncbi.nlm.nih.gov/pmc/articles/PMC11436157/); Tölgyessy et al. 2021. [doi:10.3390/s21020413](https://doi.org/10.3390/s21020413)
- Camera Depth Models. [arXiv:2509.02530](https://arxiv.org/abs/2509.02530), [code](https://github.com/ByteDance-Seed/manip-as-in-sim-suite), [Kinect checkpoint](https://huggingface.co/depth-anything/camera-depth-model-kinect/blob/main/README.md); Prompt Depth Anything. [arXiv:2412.14015](https://arxiv.org/abs/2412.14015); FoundationStereo. [arXiv:2501.09898](https://arxiv.org/abs/2501.09898), [code](https://github.com/NVlabs/FoundationStereo)
- SAM 2. [arXiv:2408.00714](https://arxiv.org/abs/2408.00714), [training guide](https://github.com/facebookresearch/sam2/blob/main/training/README.md); SAM 3. [arXiv:2511.16719](https://arxiv.org/abs/2511.16719), [code](https://github.com/facebookresearch/sam3); EfficientTAM. [arXiv:2411.18933](https://arxiv.org/abs/2411.18933); EdgeTAM. [arXiv:2501.07256](https://arxiv.org/abs/2501.07256), [code](https://github.com/facebookresearch/EdgeTAM)
- CoTracker3. [code](https://github.com/facebookresearch/co-tracker); DELTA. [arXiv:2410.24211](https://arxiv.org/abs/2410.24211); DELTAv2. [arXiv:2508.01170](https://arxiv.org/abs/2508.01170); TAPIP3D. [arXiv:2504.14717](https://arxiv.org/abs/2504.14717); SpatialTracker. [arXiv:2404.04319](https://arxiv.org/abs/2404.04319); Track-On. [arXiv:2501.18487](https://arxiv.org/abs/2501.18487)
- WiLoR. [arXiv:2409.12259](https://arxiv.org/abs/2409.12259); HaMeR. [project](https://geopavlakos.github.io/hamer/); MANO. [project](https://mano.is.tue.mpg.de/); multi-view triangulation + MANO IK. [arXiv:2606.06627](https://arxiv.org/abs/2606.06627); ego-exo rig. [arXiv:2510.02601](https://arxiv.org/abs/2510.02601); ErgoHand thesis. [unibo](https://amslaurea.unibo.it/id/eprint/39233/); MC-hands-1M. [arXiv:2210.10428](https://arxiv.org/abs/2210.10428); HAGS. [arXiv:2407.14649](https://arxiv.org/abs/2407.14649)
- ContactOpt. [CVPR 2021](https://openaccess.thecvf.com/content/CVPR2021/papers/Grady_ContactOpt_Optimizing_Contact_To_Improve_Grasps_CVPR_2021_paper.pdf); HACO. [arXiv:2505.11152](https://arxiv.org/abs/2505.11152); HMDO. [arXiv:2301.07652](https://arxiv.org/abs/2301.07652); ViTaM-D. [ICCV 2025](https://openaccess.thecvf.com/content/ICCV2025/html/Yu_Dynamic_Reconstruction_of_Hand-Object_Interaction_with_Distributed_Force-aware_Contact_Representation_ICCV_2025_paper.html)
- OpenCV pose estimation. [solvePnP](https://docs.opencv.org/4.x/d5/d1f/calib3d_solvePnP.html), [DNN 4.6](https://docs.opencv.org/4.6.0/d6/d0f/group__dnn.html)

### 13.8 Learning methods (cited in the learning methods report)

- Sohn et al., conditional VAE, NeurIPS 2015. [proceedings](https://papers.nips.cc/paper_files/paper/2015/hash/8d55a249e6baa5c06772297520da2051-Abstract.html); Ho et al., diffusion models. [arXiv:2006.11239](https://arxiv.org/abs/2006.11239); Diffusion Policy. [arXiv:2303.04137](https://arxiv.org/abs/2303.04137); DAgger. [arXiv:1011.0686](https://arxiv.org/abs/1011.0686); PyTorch ONNX. [docs](https://docs.pytorch.org/docs/2.9/onnx.html)

### 13.9 Hardware capacities and platform

- Kinova Jaco: [product page](https://assistive.kinovarobotics.com/product/jaco-robotic-arm), [2018 specification sheet](https://brussels.autonomia.org/pdf/docs/605/KINO-2018-TechSpecs-07-Jaco6DS-EN-Web.pdf)
- Mathiowetz et al. 1985, pinch strength norms. [PubMed 3970660](https://pubmed.ncbi.nlm.nih.gov/3970660/)
- Assistive-Robotics (lab stack) at eefd049. [GitHub](https://github.com/rpiRobotics/Assistive-Robotics/tree/eefd0498486e6b0c6376941c4b115892d5b9c689)
- ROS REP-103, REP-105, Jazzy QoS, Fast DDS transports: [REP-103](https://github.com/ros-infrastructure/rep/blob/master/rep-0103.rst), [REP-105](https://github.com/ros-infrastructure/rep/blob/master/rep-0105.rst), [QoS](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Concepts/Intermediate/About-Quality-of-Service-Settings.rst), [Fast DDS](https://fast-dds.docs.eprosima.com/en/stable/fastdds/env_vars/env_vars.html#fastdds-builtin-transports)
