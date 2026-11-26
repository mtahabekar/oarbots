# RA-L paper plan after the hardware tests

**Date:** 24 November 2026. **Submission:** RA-L special issue *Robot Manipulation of Deformable Objects*,
1 December 2026.

**What this document is.** The working plan for turning the simulation study (15–16 November) and the hardware
experiments (16–22 November) into the paper. It lists what we have, what we still need, what we claim and on
what evidence, what others have done, and the sources to cite. The live version with charts is the Claude doc
[RA-L paper after the hardware tests](https://claude.ai/artifact/XuazBKJv3xwddp8H8n2rut). The pre-experiment
analysis is in [Fabric twin: RA-L readiness](https://claude.ai/artifact/FqjyiepcbGE5Mr3xgqeQz6).

**Evidence boundary.** Hardware numbers in §5 are a first pass over each run's `audit.json`, `review.txt`, the
twin and CBF logs and `twin.npz`. They have not yet been checked against the camera images. Simulation numbers of
the 15–16 November study come from [the simulation evaluation report](fabric-sim-evaluation-report.md); those of
the clean-bench re-runs (R1, R2, R2d, R3, R6, 25–26 November) from `experiments/sim_eval/results_rerun/`, with
design and log in `experiments/sim_eval/rerun/README.md`. Every number marked *(first pass)* is to be confirmed by
the analyses in §8.

The analysis procedure (data formats, metrics, classification rules, step-by-step analyses) is in
[fabric-analysis-procedure.md](fabric-analysis-procedure.md).

**Audit of 25 November (afternoon).** A scientific audit with the operator's Revision 2
(`docs/GPT_updates/Fabric_Paper_Scientific_Audit_2026-11-25/`) changed the framing and corrected several analyses.
What was accepted, what was not, and the re-run numbers: [audit response](fabric-paper-audit-response-2026-11-25.md).
Moment-level review: [fabric-moment-review-protocol.md](fabric-moment-review-protocol.md). All hardware tests here
are post hoc and exploratory; §1, §5.0, §6 and §7 are current, §5.1–5.7 are the first pass kept for the record.

**Check of 26 November.** Every number in §1, §5.0, §6 and §7 was compared with the output files in
`experiments/hardware/results/paper/` and `experiments/sim_eval/results_rerun/`. Corrections:
- The CBF did not hold the 9.5 cm margin on hardware.
- D5's bending correction is 0.5 mm of robust RMS.
- The simulation warm-up fit lands at nearly the same twin error from any start, so it can worsen a twin that is
  already right.
- The first-pass drift figures and the 50 % approach-rate point are withdrawn. Scripted (`paper a3 trend`), the
  twin's error does not grow with the age of the fit once the obstacle blocks are separated.
- R3 tests the margin, not contact: its CBF-off carries did not touch either.
- Three §5.0 values are updated to the 48-run outputs.
- The twin's missed frames are now measured (`paper a8 deadline`).

Related repository documents: [research proposal](fabric-state-estimation-research.md),
[progress report](fabric-state-estimation-progress-report.md), [learning methods report](fabric-learning-methods-report.md),
[hardware demo plan](fabric-hardware-demo-plan.md), [hardware test guide](fabric-hardware-test-guide.md),
[simulation evaluation](fabric-sim-evaluation-report.md), [platform audit](platform-audit.md),
lab logs in `experiments/hardware/sessions/2026-11-1*_lab_log.md` and `2026-11-2*_lab_log.md`, and the runbook
[scripts/hw/README.md](../scripts/hw/README.md).

---

## 1. Summary

*Rewritten 25 November after the scripted analyses (§5.0) and the audit; corrected 26 November against the output
files. The 24 November summary is in git history (commit 4d9397e).*

1. **The paper presents a system and evaluates its operating envelope on hardware** (framing of the operator's
   Revision 2, 25 Nov): human–robot collaborative manipulation of a sheet with RGB-D estimation, a depth-corrected
   physics twin, effective calibration, CBF obstacle avoidance and a geometric stretch guard. Each moment is judged
   under the conditions present (modules, grasp, tracking, limits, twin error, feasibility evidence). The twin–reality
   gap stays the main measured limitation inside that story.
2. **Avoidance reduced depth-in-box exposure; it did not hold the margin.** E3 frames with depth inside the box: 0 vs
   147 per run (permutation p = 0.00008, stratified by obstacle 0.0003); observed clearance p5 +3.1 vs −11.1 cm
   (Hodges–Lehmann +20.9 cm, 12.1–33.6). Per obstacle, clearance p5 differs on both boxes (p = 0.008, 0.029), frames
   on box_1 (p = 0.008) and not quite on box_2 (p = 0.057, 4 + 4 runs). Over 29 measurement perturbations the frames
   and clearance results hold (p ≤ 0.0008, shift 19–22 cm). Runs with depth inside the box, 4 of 9 vs 9 of 9 (Fisher
   p = 0.029), swing from 3/9 to 7/9 under the same perturbations: report them, do not lead with them. Every CBF-on
   run spent time below the 9.5 cm margin (2–53 % of its frames). The median was 20 % vs 29 % with the CBF off
   (pooled p = 0.09, stratified 0.025): lower on box_1 (20 vs 32 %, p = 0.008), not on box_2 (13 vs 16 %, p = 0.89).
   Reported as depth inside the obstacle prism (decided 25 Nov evening), not visually confirmed contact.
3. **CBF-on contact had two concurrent causes.** At the contact frames of 21 of 29 episodes (321 of 478 frames) a
   robot was at a face of its MoveIt-swept workspace box and the wall blocked the correction the CBF computed; in 2
   the guard limited it, in 2 a robot was at a wall that did not block the correction, in 3 the robots were clear of
   the walls with the person's hands faster than the robots' cap, and 1 (2 frames) is unresolved (`walls/`). In all
   29 the twin also put the sheet too far from the obstacle: by 4–39 cm at the contact frames (median 11.7), more than
   the 9.5 cm margin in 20. These are not CBF failure counts, nor proven infeasibility: a blocked correction does not
   show that no other motion existed.
4. **The guard protected the grasp at the cost of clearance.** Within E4, guard on: no span beyond the sheet's
   length, but more depth-in-box frames (median 91.5 vs 17 per run). Guard off (deliberate over-pull ablations): in all three runs
   the stretch limit was violated (the robot–robot edge beyond the sheet's length by 4–12 cm from 7–17 s on, never in
   the other 45 runs) and a grip was eventually lost on the Blue side, after which the run was stopped within 5–10 s
   (operator). Their depth-in-box frames came mostly before the loss, with the sheet over-stretched but held.
5. **Calibration closes most of the gap; the short warm-up helps only where a mismatch is visible.** Across days the
   calibrated twin beat the 20 Nov nominal in 24 of 24 runs (median |twin − depth| −36.5 mm), a bundle of grip
   model, stretch and self-contact. Directional review of E5: the bending distortion was visible and the fit removed
   59 % of its robust-RMS and 98 % of its p95 mismatch. In absolute terms that is 0.5 of 0.85 mm robust RMS on errors
   near 31 mm (6 of 6 runs, p = 0.031, the smallest a 6-run test can give) and 5.1 of 5.2 mm p95. The fitted twin
   stays 0.4 mm worse than the reference, its |median| error grew by 3.2 mm, and its bias overshot. The ×0.8 stretch
   distortion was not visible
   (no eligible stretch case); hand height failed; combined partly. Refitted from the live twin's state, the still
   hold bounds stretch only to about a decade (still far below nominal): the repeatable ×0.034–0.041 comes from the
   fit's sag start.
6. **The gap is visible online and varies from run to run.** Real-minus-twin clearance follows the twin's depth
   residual (r = 0.84 run medians; 0.82–0.84 with the two from different cameras); not yet a tested warning signal.
   The twin's run-median error on fitted twins ranges from +4 to −64 mm and is already 0 to −28 mm within 10 min of a
   fit (8 runs). It is not shown to grow with the age of the fit (`a3/trend.json`):
   - Pooled over the 23 E3/E4 runs on one fit, Spearman −0.52 (p = 0.013).
   - Within the three obstacle blocks only −0.20 (p = 0.38). The pooled trend is the later blocks (box_2, E4) sitting
     lower than box_1's first runs, and obstacle and run order cannot be separated from the fit's age.
   - Only box_1's first hour shows a trend (−0.66, p = 0.04, one of seven blocks). E5 runs after their fits: −0.12
     (p = 0.76).

   The first pass's "+2 mm after the fit, −20 to −80 mm within 10–50 min" is withdrawn. The 11.7 cm offset from box_1
   frames is empirical, not a conformal guarantee, and rarely covers a whole run elsewhere (box_2 1 of 8, E4 0 of 5,
   E5 11 of 25).
7. **Visual correction gives a small gain in replay** (robust RMS −1.2 mm, 46 of 48 runs; withheld camera 20 of 21),
   conditional on a replay that does not fully reproduce the live twin. Prediction: with causal grip inputs the twin
   beats holding the sheet still by at most 0.5 mm (held grips; constant-velocity grips are worse at 1 s); the
   earlier 1 s gain needed the future grips.
8. **Simulation on a clean bench supports two mechanisms** (exact hands and calibration, no arm limits, violations
   only on purpose). From a twin one decade wrong in the identifiable direction (stretch coefficient ×0.1, bending
   ×10 of the hidden truth), the warm-up's stretch and bending fit lowered the held-out error in all 24
   dataset–case pairs (38–83 % of the mismatch on the twin's own mesh). The fit lands at nearly the same held-out
   error whatever the start: started from a correct twin (R2), the matched mesh with material A went from 0.16 to
   4.25 mm (worse) and the fine plant from 3.65 to 2.77 mm (better). The 24 of 24 gain holds because a one-decade error
   (3.3–8.5 mm) exceeds the fit's own floor (1.0–4.2 mm). The values it returns are biased, so it moves the twin to an
   effective point rather than identifying the material (R2d). On pulls where clearance and slack cannot both hold,
   the guard's priority kept every grip pair short of its rest length in all 14 runs with the guard in charge, while
   without it the sheet was stretched 21–75 %. At the deepest pull the loop kept the sheet off the box only narrowly
   (3 of 3, 0.5–2.8 cm; 4 of 6 single-parameter changes touched it) and not the 9.5 cm margin (R6).
9. **All remaining evidence comes from recorded data, offline replays and simulation re-runs.** No more lab time.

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
| 25–26 Nov | Simulation re-runs on the clean bench: R1, R2, R2d (warm-up from a clearly wrong twin), R3, R6 (guard–CBF priority) | `experiments/sim_eval/rerun/README.md`, `experiments/sim_eval/results_rerun/` |

---

## 3. What others have done, and how we differ

| Topic | Work | What it does | How this paper differs |
| --- | --- | --- | --- |
| Collaborative deformable transport with a CBF | [Aksoy & Wen, ICRA 2024](https://arxiv.org/abs/2401.16560); [RPI dissertation 2025](https://core.ac.uk/outputs/664599530) | PBD prediction of the object and its obstacle distance; CBF for clearance and overstretch. Simulation. | Real arms, real sensing, a human leader, an identified and corrected twin, clearance measured on the real sheet |
| Deformable linear objects: planning, identification, CBF control on hardware | [Aksoy & Wen, arXiv:2503.04007](https://arxiv.org/abs/2503.04007) (T-ASE, [doi](https://doi.org/10.1109/TASE.2025.3635685)) | Global planning plus local PBD-based CBF control with real-to-sim identification; real tent-pole and rope transport with mobile manipulators | The direct lab predecessor *on hardware*: we cannot claim first real-hardware use of a simulation-based CBF for deformables. Ours: a 2D sheet, a human holding half of the boundary, depth-measured clearance, moment-level evaluation |
| Digital-twin cloth manipulation | [Anatoliotakis, Koustoumpardis & Moustakas, JIRS 2025](https://doi.org/10.1007/s10846-025-02317-1) | Image processing plus a genetic algorithm estimate cloth parameters for a twin that plans robot trajectories; real experiments | Online corrected twin in a human–robot loop, used as a safety filter |
| Human–robot co-transport with deformation constraints | [Bonci, Di Biase, Longhi & Kermenov, ETFA 2024](https://doi.org/10.1109/ETFA61755.2024.10711132); [Kermenov et al., Robotics 2025](https://doi.org/10.3390/robotics14020010); Kruse, Radke & Wen, ACC 2017 | Deformability constraints planned into co-transport trajectories; mobile dual-arm sheet handling | Dense twin and obstacle avoidance; span limit enforced reactively |
| Safety filters for deformables | [Li et al., arXiv:2605.01069](https://arxiv.org/abs/2605.01069) | Neural-operator boundary CBF filter, fluids in simulation | Cloth on hardware with a physics twin; not a validated cloth baseline |
| Human–robot sheet handling | [Kruse, Radke & Wen, ICRA 2015](https://doi.org/10.1109/ICRA.2015.7139725); Makris et al., CIRP Annals 2022 ([doi](https://doi.org/10.1016/j.cirp.2022.04.048)); [Nicola et al. 2023](https://arxiv.org/abs/2301.05609); [Ojanen et al., RO-MAN 2026](https://arxiv.org/abs/2606.11818) | Force + vision tension control; model-based co-manipulation planning; depth-learned deformation state; carbon-ply co-manipulation with wrist tracking | A dense physics twin of the whole sheet in the loop, judged against depth |
| Cloth co-transport with learned prediction | [Forouhar et al. 2026](https://arxiv.org/abs/2610.06641); [Behnia et al. 2026](https://arxiv.org/abs/2609.10308) | Physics-residual dynamics with whole-body planning; real-time full-shape estimation under partial observability | Physics twin with measured calibration; safety evaluated on hardware against an independent depth reference |
| Robust deformable MPC | [CORD-SLS, Li et al. 2026](https://arxiv.org/abs/2606.14188) | Parallel simulation and robust MPC with certificates | A much stronger robust construction. We claim no certificate, not even on the twin (linearised coarse prediction; guard, cap and wall change the output); we measure predicted against observed clearance |
| Physics-in-the-loop tracking and twins | [Schulman et al. 2013](https://rll.berkeley.edu/tracking/paper.pdf); [PEGS](https://arxiv.org/abs/2406.10788); [GaussTwin](https://arxiv.org/abs/2603.05108); [PhysTwin](https://arxiv.org/abs/2503.17973); [Cloth-Splatting](https://arxiv.org/abs/2501.01715); [DeformGS](https://arxiv.org/abs/2312.00583) | Simulators corrected by vision; visual forces; video-to-twin | Hardware closed loop with a human; quantified twin–reality gap and its drift |
| Cloth identification | [DiffCP](https://arxiv.org/abs/2311.05141); [DiffCloud](https://arxiv.org/abs/2204.03139); [DiffCloth](https://arxiv.org/abs/2106.05306); [Antonova et al.](https://arxiv.org/abs/2112.05068); [Ru et al.](https://arxiv.org/abs/2503.16310); [Blanco-Mulero et al., RA-L 2024](https://doi.org/10.1109/LRA.2024.3360814) | Differentiable or Bayesian real-to-sim; sim-to-real gap benchmarks | Non-differentiable Style3D; a 40–75 s in-cell fit; tests from deliberately wrong twins; error against raw depth on held-out runs |
| Simulator-in-the-loop cloth control | [Liu et al. 2026](https://arxiv.org/abs/2606.24552); [Tian et al.](https://arxiv.org/abs/2503.11999) | Simulator rollouts or learned dynamics for planning on real cloth | Safety filter rather than task planner; human partner |
| Model-free and factor-graph tracking | [CDCPD](https://arxiv.org/abs/2101.00733); [CDCPD2](https://arxiv.org/abs/2011.00627); [Al-Zogbi et al. 2026](https://arxiv.org/abs/2609.16686) | Geometric tracking under occlusion; mesh state by factor graph | Candidates for the independent reference we still lack |
| Informative excitation | [Kruzliak et al., IROS 2024](https://arxiv.org/abs/2404.07344) | Actions chosen by expected information gain | Our warm-up was designed by simulated identifiability (`warmup-design`) |
| Safety filters and conformal margins | Ames et al., IEEE TAC 2017; [Yang et al.](https://arxiv.org/abs/2304.00194); [Lindemann et al.](https://arxiv.org/abs/2210.10254); [Angelopoulos & Bates](https://arxiv.org/abs/2107.07511); [adaptive conformal inference](https://arxiv.org/abs/2106.00170) | CBF-QP; perception-based and conformal robust margins | An empirical margin from the measured real-minus-twin gap, without their guarantees (too few exchangeable runs) |
| Data assimilation | [Evensen 1994](https://doi.org/10.1029/94JC00572); [Hunt et al. 2007](https://doi.org/10.1016/j.physd.2006.11.008); [Emerick & Reynolds 2013](https://doi.org/10.1016/j.cageo.2012.03.011) | EnKF, LETKF, ES-MDA | Our observer and offline fits use these |
| Solvers | [Vertex Block Descent](https://arxiv.org/abs/2403.06321); [Newton](https://newton-physics.github.io/newton/stable/guide/overview.html) | Convergent GPU cloth solver; the physics engine we use | Style3D non-convergence and coupled worlds are findings of ours |
| Survey | Longhini et al., Annu. Rev. Control Robot. Auton. Syst. 2025 ([doi](https://doi.org/10.1146/annurev-control-022723-033252)) | Review of robotic cloth manipulation | Positioning |

We found no paper that combines a perception-corrected physics twin of a hanging sheet, carried by a person and two
robots, with a CBF on real hardware and clearance measured on the real sheet. A combination is not enough novelty by
itself: state the advance over Aksoy & Wen 2025 (2D sheet, human co-manipulator, measured clearance, moment-level
evaluation of competing limits) and over CORD-SLS, and do not claim "first physics twin plus CBF", "first calibrated
safety margin" or "first real hardware". The literature search is not exhaustive. All five audit additions were
checked to exist on 25 Nov; the audit's 133-URL source inventory lists retrieval failures, and unverified sources
must not carry a claim.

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

The clean-bench re-runs of 25–26 November (§8.2): Isaac and offline data in
`/media/taha/ExtermeLinux/oarbot_simulation/logs/sim_eval/rerun_2026-11/` (`r1/`, `r2/` with R2d's distorted
configurations and fits, `r3/`, `r6/`); tables, figures and provenance in `experiments/sim_eval/results_rerun/`;
code in `experiments/sim_eval/rerun/` (`fabric_run.sh rerun r1|r2|r2d|r3|r6 <step>`). Commits: oarbots cb3c75e,
oarbot_simulation 8744dfd (arm response, workspace walls, ideal grips), fabric_sim_isaacsim_newton 3b943b1.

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
log and definitions in `experiments/hardware/analysis/README.md`. Frozen catalogue: 48 closed-loop runs kept, 39 with
the CBF on (the first pass also used the two excluded E3 runs; live_202451 kept since 26 Nov: its "96 % grip missing"
was idle time after the deadman release). Windows use the bag's deadman edges. Updated after the
audit (25 Nov afternoon); all tests are post hoc. Rows still waiting for the moment review or a GPU re-run say so.

| Quantity | First pass | Scripted (post hoc) | Output |
| --- | --- | --- | --- |
| E3 contact runs (depth inside the box), CBF on / off | 4 of 9 / 9 of 9 | same; Fisher p = 0.029 (4 of 10 vs 9 of 9, p = 0.011, with the excluded live_161421 added); frames inside 0 (0–79) / 147 (67–245), permutation p = 0.00008 (stratified by obstacle 0.0003); observed clearance p5 +3.1 / −11.1 cm, Hodges–Lehmann +20.9 cm (Moses 12.1–33.6), difference of medians +14.2 cm, p = 0.0008 (stratified 0.0001); per obstacle frames box_1 p = 0.008, box_2 p = 0.057, clearance p5 p = 0.008 / 0.029; time below the 9.5 cm margin 20 / 29 % of frames (p = 0.09, stratified 0.025; box_1 20 / 32 %, p = 0.008; box_2 13 / 16 %, p = 0.89), every CBF-on run below it for 2–53 % of its frames; hand speed p95 25.5 / 27.1 cm/s (p = 0.34; not evidence of equal difficulty) | `stats/` |
| Robustness of the E3 result (A1b) | – | 29 perturbations (registration ±1–2 cm, prism top ±1–2 cm, footprint, capsule radius, depth z ±1–2 cm, M2 threshold 1–10, persistence, time offset): direction always holds; frames inside p ≤ 0.0005, clearance p5 p ≤ 0.0008, HL 19.1–21.9 cm. Run counts swing 3/9–7/9 vs 9/9 (Fisher p 0.009–0.47) | `perturb/perturbation.json` |
| Twin − depth without the 0.15 m gate (support check) | – | The gate drops 11 % of sheet points (Blue wrist 17 %, overhead 5 %). Ungated triangle distance: robust RMS +3.3 mm, median −1.6 mm vs gated; p95 97 → 304 mm (far points, mostly Blue's wrist camera; identity unverified). Gap vs residual r = 0.83 ungated (0.85 gated). The gate treats D/F/R equally and favours the nominal model across days (calibration gain conservative) | `support/support.json` |
| Is depth inside the box contact? (A1) | to check | **Decided 25 Nov evening: report depth only** (depth inside the obstacle prism, M2), no visual labels; Claude's provisional labels and their accuracy figures are dropped. Independent depth check: Silver's wrist camera (never used by the estimator or twin) sees depth inside in 23 of 39 flagged frames, 0 of 23 controls. A sheet resting on the box top is not "inside" the prism, so M2 does not count it | `a1/` |
| CBF active, E3 CBF on | 66 % (58–77) | 66.2 % (57.6–78.7) | `a2/aggregate.json` |
| Guard active, E3 CBF on / off | 24 % / 83 % | **13.4 % / 5.6 %**: the first pass counted the 0.15 m/s speed cap applied after the CBF as guard action (all of it with the CBF off). A6 had kept the old value until 25 Nov afternoon: guard off now 0 % (was 28 %), "both" 11.6 % (was 24.7 %) | `a2/`, `a6/` |
| CBF–guard conflict, E3 CBF on | 19 % | **9.0 %** (4.7–17.0) | `a2/` |
| CBF asked for more than the 15 cm/s cap | – | 22.7 % of updates (9.8–43.5), 39 CBF-on runs | `a2/` |
| No solution while guard or wall limiting, CBF-on runs | 24 % (10–52), 40 of 40 | 24.2 % (8.9–50.3), 39 of 39 | `a2/` |
| Wall clip, E3 CBF on / off | 69 % / 64 % | 71.7 % / 66.2 % (grip taken when the command reaches the bridge) | `a2/` |
| Grip missing | 29 % (2–62) | **0.5 % (0–3.6) of the motion**; 29 % reproduces over all enabled time, i.e. the idle tail after the last release | `a2/` |
| Span at full length (twin clamp) | 35 / 27 / 9 % | **0–5 % of commanded updates**; the first pass counted all updates | `a2/` |
| Hand speed p95 | 33 cm/s (24–40) | 26.6 cm/s (20.5–36.5), 48 runs, with the procedure's 0.23 s median filter | `a2/` |
| Robot speed p95; follow lag | 14.8 cm/s; 0.50 s | 14.7 cm/s; 0.5 s (0.47–0.53) | `a2/`, `a8/` |
| What predicts losing the margin | hand speed (first-order 8 cm/s) | **Not hand speed** (below-margin share falls from 41 % to 12 % as hand speed rises). The twin clearance's approach rate does: 11–14 % when not approaching, 31 % at 5–10 cm/s, 39 % at 10–20 cm/s, levelling at 38–41 % up to 30 cm/s (23 frames above). The logistic fit's 50 % point (17.5 cm/s) is an extrapolation, not a measured threshold. The approach rate is the twin clearance's own rate of change, so this describes the episodes rather than explaining them | `a2/speed_clearance.json` |
| Lost-clearance episodes, CBF on (strict classes, log associations) | – | 309: relaxation with another limit 223, measured/twin clearance disagreement 38, speed or acceleration associated 26, workspace clipping 15, unexplained 6, input loss 1 (301 and 216 / 37 before live_202451 was kept). (`class_summary.csv` held the loose column, 229/11/13/45/2/1, until 25 Nov afternoon; it now holds both) | `a2/class_summary.csv` |
| Contact episodes | – | 29: 25 "no solution"; in all 29 the twin's own clearance fell below the margin; at the contact frames the twin still saw 6.0 cm (−0.3 to 11.8) and the real sheet was 11.6 cm further in (4–39): both the CBF's infeasibility and the twin's error were needed | `a2/`, `a2/timeline_*.pdf` |
| Gap vs residual (primary test 3) | r = 0.71, slope 1.3, 49 runs | r = 0.77 (0.64–0.88) with the first-pass definition, n = 48; **r = 0.84 (0.73–0.93), slope 1.6**, n = 48 with commanded frames; residual and gap from different cameras r = 0.82 / 0.84 (E3: 0.88 / 0.93). Shared registration and twin state remain; not a warning test | `a3/gap_vs_residual.json` |
| Drift | 20–80 mm within 10–50 min | theta_drift 45 mm; drift episodes > 1 s in 36 of 48 runs; disconnected corners rare. Run-median error against minutes since the fit (Spearman, 100 000 permutations): all 23 E3/E4 runs on the E1 fit −0.52 (p = 0.013); stratified by block (box_1, box_2, E4) −0.20 (p = 0.38); box_1 −0.66 (p = 0.044), box_2 +0.12, E4 +0.20; E5 after-runs stratified by fit −0.12 (p = 0.76). Runs within 10 min of their fit: 0 to −28 mm (8 runs). Growth with the fit's age is not established; the first-pass figures are not reproduced | `a3/trend.json` |
| Per-run grip refit (A3 step 3) | – | 19 of 48 runs had a 3 s still hold before motion; the refit lowered that hold's error 11.7 → 8.7 mm but not the run's error (robust RMS −0.15 mm, p = 0.09; p95 p = 0.86): the drift is not a start-of-run grip error | `a3/refit_tests.json` |
| Depth-calibrated margin | – | Empirical frame-quantile offset from box_1: +11.7 cm (not conformal: frames are dependent, obstacles differ). Frame coverage box_2 86 %, E4 88 %, E5 96 %; whole runs covered: box_2 1 of 8, E4 0 of 5, E5 10 of 24. Run-level split conformal needs ≥ 19 runs for a finite 95 % bound (box_1 has 10) | `a3/conformal.json` |
| Warm-up, paired replay (primary test 2) | to test | Pooled: fitted vs distorted −0.10 mm (−0.40 to +0.41), 16 of 25 runs, p = 0.75. Pooling four questions; superseded by the directional review below | `a4/paired_tests.json` |
| Warm-up, directional review (4 fits) | – | Eligible = distorted worse than reference in every run. **D5 bending ×30: eligible (6/6)**, fit removed 59 % of the RMS and 98 % of the p95 mismatch. In absolute terms: robust RMS D − R +0.85 mm, F − D −0.5 mm (6 of 6, p = 0.031, the 6-run minimum) on errors near 31 mm, F − R still +0.43 mm; p95 D − R +5.2 mm, F − D −5.1 mm; \|median\| F − D +3.2 mm (worse). Bias −1.1 (R) / +3.5 (D) / −6.7 mm (F, overshoot). **D1 stretch ×0.8: not eligible** (1/5; on the still hold the reference costs 37.0 mm vs 35.8 at the start). D3 hands: worse after the fit; combined: 24 % of the RMS mismatch, bending moved the wrong way (not applied). D1's and D5's bending fits both end near ×0.55 of the strip value | `a4/directional.json` |
| Calibration across days (paired replay) | −50 to −84 mm vs ±14 mm (not paired) | Calibrated model better than the 20 Nov nominal in **24 of 24 runs**: median \|twin − depth\| −36.5 mm (E3, p = 7.6e-6), −52.1 mm (20 Nov runs) | `a4/` |
| D3 failure | cause open | Hand height is informed on the still hold but trades off with stretch (correlation −0.62 in D3, +0.04 in E1): the staged fit, not a missing signal | `a4/d3_sensitivity.json` |
| Stretch fits | 7 of 8 within ×0.034–0.041 | same; CV 7.4 % without D3. **The repeatability comes from the sag start:** refitted from the live twin's state the hold is flat within 1 mm over about a decade in all six fit-apply warm-ups, each range still excluding the nominal 30 000 | `a5/fits.csv`, `a5/starttest.csv` |
| Guard layers (A6) | – | **Within E4** (same obstacle and hour): guard off (3) robot–robot edge p95 +4.0 cm beyond rest (max +7.8), depth-in-box 17 frames, clearance p5 −0.9 cm; guard on (2) −1.9 cm, 91.5 frames, −7.7 cm. Pooled rows (36 "both" runs over E3/E4/E5: +5.7 cm, 0 frames) are confounded. Wrist force change uninformative (12–13 N p95 everywhere, gate H5 open) | `a6/layers.csv` |
| Stretch limit and grip loss (A6 step 5, operator) | – | Span beyond rest + 3 cm for ≥ 0.5 s: 19 episodes, all in the 3 guard-off runs (pair 01 in all three, from 7 / 10 / 17 s); none in the other 45 runs. These are stretch-limit violations, not slip onsets: a Blue-side grip was lost once per run near the end (operator: stopped within 5–10 s; the last robot–robot exceedance came 3–10 s before the deadman release). Reported qualitatively | `a6/slip_candidates.csv`, review form |
| Visual correction on hardware (A7) | – | Corrected vs free twin, 48 runs: robust RMS 33.2 → 31.0 mm (46 of 48, p = 1e-11), p95 111 → 99 mm, real − twin clearance −5.7 → −4.9 cm (47 runs before live_202451: 33.3 → 31.4, −6.2 → −5.2); on the withheld Silver wrist camera better in 20 of 21. The estimator alone on that camera: 17.7 mm RMS, p95 42 mm | `a7/` |
| Prediction (A8, E2) | – | Recorded-future-grip conditional replay (oracle input, starts over the whole recording; re-run 26 Nov on all 48 runs with the leak-fixed code): 1 s 32.3 vs 35.0 mm holding still (medians of each; paired difference −1.4 mm, 42 of 47, p = 3e-7), 0.33 s −0.2 mm, 0.1 s none; the live corrected twin 0.5 mm better at 1 s. In deadman windows: oracle 1 s −2.7 mm (37/40); causal held grips −0.1 / −0.5 / −0.45 mm at 0.1 / 0.33 / 1 s (38 of 40 at 1 s); constant-velocity grips +0.95 mm at 1 s (worse, 5 of 40 better). No useful causal forecast beyond persistence | `a8/prediction_summary*_cmd.json` |
| Timing (A8) | frame p95 11–17 ms | frame p95 15.4 ms (10.9–18.1), CBF 5.8 ms p95. Missed frames (`a8/deadline.json`; per-frame compute times are not logged): the rolling 10 s frame-time p95 exceeded 16.7 ms at some time in 20 of 48 runs (for most of the window in 7, mostly E5); the twin catches up, so its states were a whole frame or more behind schedule in 1.2 % of 60 303 commanded states (0.2–2.3 % per run; lateness beyond the delay p50 13.5 ms, p99 40 ms, max 110–173 ms); one stall (live_164006, 57 frames skipped); hand state age 137 ms, depth age 144–153 ms, estimator 245 ms (p95 405) | `a8/` |

Claims affected: §1 item 3 and §5.2 (failures from latency when the person moved fast) are replaced by the approach
rate and the joint CBF-infeasibility + twin-error mechanism; §1 item 6 and §5.3 (guard 24 %, conflict 19 %) are
corrected above; §5.7 grip missing 29 % is idle time, not motion; §1 item 8 (warm-up) is now tested: no overall gain,
calibration across days a large gain, and per case only the bending distortion was eligible and corrected; §5.3's
"alone, the CBF keeps clearance by stretching" holds only in part: more clearance than with the guard, not all of it.

> **§5.1–5.7 below are the first pass of 24 November, kept for the record.** Their numbers are superseded by the table
> above and their interpretations by §1, §6 and §7.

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
  more clearance by stretching the sheet (not all of it, and a grip was lost in every run). With the CBF off (E3), the guard kept the sheet slack and the sheet lay on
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

D1's first run (live_202451) was left out here as "96 % of grips missing"; that share was idle time after the deadman release, and the run is kept since 26 Nov (this first-pass table is not recomputed: its audit medians cover the whole recording, 29 min of it idle). The fit lowers the error on the warm-up it was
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

*Updated 25 Nov after the audit. "Strong" means strong for this one session, sheet and operator; all hardware tests
are post hoc. No row is a safety guarantee: the CBF's own prediction is a linearised coarse model of the twin, and the
guard, cap and wall change its output.*

| Statement | Evidence | Strength |
| --- | --- | --- |
| The full loop runs live on two Jaco2 arms with a human leader: twin at a nominal 60 Hz, CBF at 15 Hz | 48 closed-loop runs on 21–22 Nov; frame p95 15.4 ms (10.9–18.1); rolling p95 over the 16.7 ms budget at some time in 20 of 48 runs; twin states a whole frame or more behind schedule 1.2 % of the time (0.2–2.3 % per run), one 57-frame stall | Strong |
| Twin-based avoidance reduced depth-in-box exposure on real obstacles, without holding the margin | E3: frames 0 vs 147 (p = 0.00008); clearance p5 +3.1 vs −11.1 cm (both robust to 29 perturbations); runs 4/9 vs 9/9 (Fisher p = 0.029, fragile: 3/9–7/9). Every CBF-on run 2–53 % of frames below 9.5 cm (20 vs 29 %, pooled p = 0.09; box_1 p = 0.008, box_2 p = 0.89) | Moderate: one session, interleaved not randomised, depth inside the prism, not visually confirmed; box_2 alone (4 + 4 runs) is weaker |
| The guard keeps the grasp intact under over-pull, at a cost in clearance | E4 guard off: stretch limit violated and a Blue-side grip lost in 3/3 (operator; spans beyond rest + 3 cm in 3/3, 0/2 guard on, 0 of 45 other runs); guard on had more depth-in-box frames (91.5 vs 17) | Moderate (n = 3 + 2; grip loss operator-assessed, time not located) |
| CBF-on contact co-occurs with competing limits and with twin error | At the contact frames the workspace wall blocked the CBF's correction in 21/29 episodes (321 of 478 frames), the guard in 2, a wall without blocking in 2, hands above the robot cap with the robots clear of the walls in 3, 1 unresolved; twin 4–39 cm (median 11.7) too far out | Moderate (limits measured from the logs; unavoidability not proven) |
| In simulation the CBF holds the margin where the pull allows it, and kept the sheet off the box on deeper pulls | Clean bench, hands ≤ 0.15 m/s. R3: true minimum 7.4–12.9 cm in 21 CBF-on carries against 4.9–5.4 cm with the guard alone; no contact either way, so R3 tests the margin, not contact. R6: feasible 0.50 m pull 12.9 cm vs 5.4 cm without the CBF; on the 0.65 and 0.80 m pulls no contact (4.9 cm; 0.5–2.8 cm in 3 of 3) against 14.7 and 8.6 s of contact without it (one run each), but 9–17 s below the margin. 16 Nov (old plant, S4/S5): contact in every no-CBF run | Strong for the margin (R3); moderate for contact (one CBF-off run per pull depth, 0.5 cm at the closest). Plant and twin share the solver; one run per R6 setting except the system at 0.80 m |
| With guard priority, the stretch guard protects the sheet when clearance and slack conflict | R6 (ideal grips, material S): in all 14 runs with the guard in charge no grip pair reached its rest length (largest −1.7 to −4.7 %), true pull p95 3–28 N. With clearance priority or the guard off: 21–75 % beyond rest length (the elastic plant then reports 350–3100 N p95; these are not real-sheet forces, so report the stretch). Giving up the guard bought clearance once (0.65 m, guard off: 8.1 vs 4.9 cm, at 36 % stretch); otherwise none (0.50 m: 11.5–11.6 vs 12.9 cm; 0.80 m clearance first: 0.3 cm) or contact (0.65 m clearance first 0.75 s; 0.80 m guard off 1.7 s). The 16 Nov pinned-grip figures (59–1146 vs 4–7 N) are superseded | Strong in simulation (elastic-plant pull, not hardware force); on hardware spans, not force or strain |
| The twin–reality gap is set by solver convergence, grip model and effective stretch, not by bend or shear | 20 Nov factorial and replays: bend/shear move the twin 2–14 mm against a 97 mm gap; point grips 27.7 mm vs 3 cm patch 35.3 mm and 6 cm patch 42.6 mm; stretch fit took −50…−84 mm to ±14 mm | Strong (one sheet) |
| The effective stretch at this solver is far below nominal | Calibrated twin better than nominal in 24/24 runs (bundle); the still hold excludes the nominal from either start | Moderate. Its precise value is not identified: from the twin start the hold is flat over about a decade; ×0.034–0.041 is set by the sag start |
| A twin too stiff in bending is detected and partly corrected by the warm-up | D5: mismatch visible in 6/6 runs, 59 % RMS / 98 % p95 removed on held-out runs: 0.5 of 0.85 mm robust RMS on errors near 31 mm (p = 0.031, the 6-run minimum), 5.1 of 5.2 mm p95; the fitted twin stays 0.4 mm worse than the reference, its \|median\| error grew 3.2 mm, bias overshoot; D1 and D5 sag-start fits agree near ×0.55 of the strip value | Weak to moderate: one eligible case and a sub-millimetre effect; the fit finds it only from the sag start (twin start: upper bound only), so the evidence is the held-out motion, not identifiability |
| A twin clearly too extensible or too stiff in bending is detected and largely corrected by the warm-up (simulation, known truth) | R2d: twin one decade wrong (stretch ×0.1, bending ×10 of the truth; alone and together), stretch and bending fitted with the grips held, R2's 8 datasets: visible in 24 of 24, held-out error lower in 24 of 24. Twin's own mesh: A 6.1–8.5 → 3.7–4.2 mm, S 4.0–5.9 → 1.0–1.1 mm (true values 0.1–0.2 mm); fine plant 3.3–6.2 → 1.1–2.8 mm, below the true-value twin (3.6 / 1.3 mm). Bending from ×10 returns to ×0.9–1.05 (A) and ×2.2–2.7 (S) of the truth; stretch moves part of the way, from ×0.1 to ×0.22 (A) and ×0.50 (S) alone, ×0.40 and ×1.5 with bending also wrong (34–83 % of the log distance) | Strong for the twin's error (simulation); the values are effective and biased by the sag start, not identification. The fit lands at nearly the same held-out error from any start: from a correct twin (R2) the matched mesh with material A went 0.16 → 4.25 mm (worse), the fine plant 3.65 → 2.77 mm, so it can worsen a twin that is already right. From the twin start the fit fails once bending is wrong (stretch runs to the search edge) |
| The twin's error varies from run to run, already minutes after a fit | Run-median twin − depth on fitted twins +4 to −64 mm; 0 to −28 mm in the 8 runs within 10 min of their fit; excursions above 45 mm for > 1 s in 36 of 48 runs (`a3/trend.json`, `drift_summary.json`) | Moderate (one session). Growth with the fit's age is not established (§6.2) |
| The clearance gap is observable from the depth residual | r = 0.84, 48 runs (run medians); 0.82–0.84 across cameras | Moderate (in-sample association; warning performance untested) |
| The robots lag the human by about 0.5 s and saturate at 15 cm/s; the person moved at p95 26.6 cm/s | A2, A8, 48 runs | Strong |
| The CBF and the stretch guard act often and sometimes oppose each other | CBF active 66 % of E3 CBF-on updates, guard 13 %, opposing 9 % (A2) | Moderate |
| Without the guard the CBF over-stretched the sheet and kept more clearance, but not all; the guard alone kept slack and let the sheet touch | E4 guard off: stretch limit violated from 7–17 s, 3–35 depth-in-box frames, mostly before the grip loss; E3 CBF off: 147 frames | Moderate (n = 3; CBF-off on other obstacles) |
| The arms spent much of the commanded time at their workspace walls, and the CBF plans without them | Outward command clipped in a median 66–72 % of E3 updates (A2); no workspace terms in the twin or CBF code | Moderate |
| Self-contact makes the twin irreproducible | Identical runs 21–44 mm apart with it, 0.2 mm without | Strong |
| Style3D's batched worlds are coupled | One world 10× softer moved its neighbour 50 mm | Strong |
| With the twin's grip model matched to the plant, calibration matters more than visual correction | Clean bench R2 (material S, matched mesh): the wrong twin 5.2 mm on the held-out motion, correction alone 3.8 mm, identification 1.2–1.5 mm; R2d: 38–83 % of a one-decade mismatch removed by the fit. With point grips on the 3 cm patch plant (R1) neither fitted nor true coefficients help (13 mm floor) and correction gives −0.3 mm. 16 Nov: true coefficients −52 %, correction −15 % | Strong (simulation), conditional on the grip model |
| Vision halves the observer's error | Isaac S1b | Strong (simulation) |
| Online adaptation is inert | Isaac: 0–4 moves in 62 updates | Strong (simulation) |

### 6.2 Not yet proven

*Status updated 25 Nov after the audit.*

| Statement | What is missing | Analysis |
| --- | --- | --- |
| Visually confirmed contact | Not pursued (decided 25 Nov evening): the paper reports depth inside the obstacle prism | A1 |
| The CBF holds the 9.5 cm margin on hardware | Not supported: every CBF-on E3 run spent 2–53 % of its frames below it; less time than with the CBF off on box_1 (p = 0.008), not on box_2 (p = 0.89) | Limitation (C2) |
| The warm-up fit cannot harm a twin that is already right | Not supported: from a correct twin on the matched mesh it raised the held-out error 0.16 → 4.25 mm (R2, material A); on hardware every fitted E5 twin stayed worse than the reference (+0.6 mm, 5 of 25 runs better) | R2, A4 |
| The twin's error grows with the age of the fit | Not supported (`a3/trend.json`): pooled over 23 E3/E4 runs −0.52 (p = 0.013), but within the obstacle blocks −0.20 (p = 0.38); only box_1's first hour (−0.66, p = 0.04, one of seven blocks); E5 after-runs −0.12. Fit age, obstacle and run order coincide in this session | A3 (done) |
| Which CBF-on contacts the robots could not have avoided | The wall blocked the CBF's correction in 21 of 29 (measured, `walls/`), which does not exclude another admissible motion; a feasibility check with walls and spans needs the CBF rows, which were not logged. 1 episode (2 frames) unresolved; twin error stays a concurrent cause | Moment review |
| When the Blue-side grip was lost in each guard-off run | Not located and not needed: reported qualitatively (operator: run stopped within 5–10 s of the loss) | – |
| The loop is safe below a measurable leader speed | Not supported: losing the margin follows the approach rate, not hand speed; a warning feature must be causal and held-out | A2 (R3 keeps the hands within the robots' cap, so it cannot test this) |
| A CBF that knows the workspace, or a larger workspace, would have avoided the reach-limited contacts | Counterfactual (R7 dropped from the clean-bench re-runs) | Future work |
| Retuned weights between slack and clearance give a better trade-off | Not supported in simulation: at the 0.80 m pull, single changes around the system's setting gave contact of 1.5–3.1 s in 4 of 6 (guard gain 4 /s, slack 2 or 5 cm, barrier rate 4 /s), none with the slower guard (3.7 cm) or slower barrier (1.2 cm), against 0.5–2.8 cm for the system in 3 of 3; one run each; a weighted single-QP combination was not tried. Not tried on hardware | R6 (done, single runs) |
| The warm-up corrects a stretch mismatch on hardware | No eligible hardware case (D1 ×0.8 invisible); the hold bounds stretch only to about a decade from a twin start (A5 starttest). In simulation a one-decade too-extensible twin (×0.1) was visible and moved 34–83 % of the log distance toward the truth, with the held-out error lower in every case (R2d); a too-stiff stretch cannot be identified (lower bound only) | Not supported on hardware; partial in simulation (R2d) |
| Which part of the across-days gain is stretch, grip model or self-contact | One-factor replays on the same recordings | A4 (not yet scripted) |
| Hand height is identifiable from the warm-up | D3 and combined failed; joint profile with several starts | A4 (no simulation test: R2 and R2d distort only stretch and bending) |
| The twin predicts the sheet better than holding still, causally | Tested 25 Nov: ≤ 0.5 mm with held grips, worse with constant-velocity grips. Not supported; a hand-motion forecast would be needed | A8 (done) |
| A depth-calibrated margin or an online refit would have prevented contact | Counterfactual; the run-level margin needs ≥ 19 calibration runs | A3 (no simulation counterfactual: R4 dropped) |
| Visual correction improves the twin on hardware | Shown in replay (−1.2 mm, 46/48); the replay does not reproduce the live twin to a few mm | A7 |
| The estimator is accurate against an independent reference | Withheld Silver camera: 17.7 mm RMS, p95 42 mm, 21 runs; one camera, shared registration | A7 |
| The guard bounds pull on the real sheet | Force analysis; F/T gates H5/H6 never closed | A6 |
| The twin comparisons hold on common, ungated depth points | Live twin done (support check); the replay comparisons (A4, A7) need replays that keep their states | GPU (not done) |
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
| "E3: 4/9 vs 9/9 runs, p < 0.001 per run" | This plan §6.1 (24 Nov) | Fisher p = 0.029 for the run counts; p < 0.001 belongs to the frame counts (permutation p = 0.00008) |
| A split-conformal 11.7 cm margin | This plan §5.0, procedure A3 | An empirical frame-quantile offset; covers 1 of 8 box_2 runs completely; no conformal guarantee |
| Guard active 28 % with the guard off | `a6/layers.csv` before 25 Nov afternoon | Stale M7 (speed cap); 0 % |
| "Alone, the CBF keeps clearance by stretching" | This plan §5.3, §6.1 | In part: more clearance than with the guard (17 vs 91.5 frames), not all (3–35 frames), mostly while the over-stretched grasp still held. The 25 Nov afternoon reading ("only until the grasp slipped") took the first span exceedance as the slip; the operator places the loss near the end of each run |
| The warm-up recovers stretch (D1 28 %) | This plan §5.6, A4 params | One line-search step; the ×0.8 distortion was not visible to the fit's objective or on the runs |
| Contacts in no-solution episodes are not failures of perception or prediction | This plan §7 "do not claim" (24 Nov) | The twin error at those frames exceeded the margin: perception/model error contributed in every contact episode |
| Moses interval of the Hodges–Lehmann shift (12.2–33.2 cm) | `stats_primary.py` before 25 Nov | One step too narrow (coverage 94.9 % in simulation); 12.1–33.6 cm |
| Calibration outweighs visual correction (true coefficients −52 %, correction −15 %) | Sim report S3; this plan §6.1 (24 Nov) | Holds when the twin's grip model matches the plant (R2, R2d). With point grips on the 3 cm patch plant (R1) true coefficients change nothing: the grip model sets a 13 mm floor |
| The guard bounds pull to 4–7 N p95, 59–1146 N without it | Sim report S4; this plan §6.1 (24 Nov) | Old pinned-grip plant. With ideal grips (R6) the guard in charge keeps every pair short of rest length (3–28 N p95); without it 21–75 % stretch |
| Twin − depth +2 mm after the fit, −20 to −80 mm within 10–50 min | This plan §5.5, §6.1 (24–25 Nov) | Not produced by any script. Scripted (`a3/trend.json`): no trend with the fit's age within the obstacle blocks (−0.20, p = 0.38); runs within 10 min of a fit already 0 to −28 mm |
| Losing the margin reaches 50 % at a 17 cm/s approach rate | This plan §5.0 (25 Nov) | The logistic fit's extrapolation: the measured share levels at 38–41 % from 10 to 30 cm/s (23 frames above). Report the bins |
| R3 shows that the CBF keeps the sheet off the obstacle | This plan §6.1 (26 Nov morning) | R3's CBF-off carries did not touch either (4.9–5.4 cm): R3 shows the margin, not contact prevention. Contact without the CBF comes from R6 (one run per pull depth) and the 16 Nov study |
| D5: the warm-up removed 59 % / 98 % of the bending mismatch (as a headline) | This plan §1, §6.1, §7 (25 Nov) | True, but 0.5 mm robust RMS on errors near 31 mm; the fitted twin stays worse than the reference. Give the absolute numbers with the percentages |

---

## 7. Claims and contributions for the paper

**Framing (operator's Revision 2, 25 November afternoon; replaces the gap-centred framing decided that morning):**
an integrated system for human–robot collaborative manipulation of a 2D deformable sheet, evaluated moment by moment
over its operating envelope. The twin–reality gap is kept as the main measured limitation, not dropped.

**Working title:** *Human–Robot Collaborative Sheet Manipulation with Twin Calibration, Obstacle Avoidance and
Stretch Limitation.* (The audit proposed "Material Calibration"; the fitted values are effective coefficients for one
solver and mesh, the largest calibration gain is a bundle that includes the grip model, and stretch has no eligible
directional test, so "twin calibration" claims less. Use "effective calibration" in the methods.)

**Contributions.**

1. **System.** RGB-D estimation and a depth-corrected physics twin of the whole sheet, carried by a person and two
   Jaco2 arms, with a clearance CBF and a measured-grip stretch guard; actual rates and the latency chain stated
   (twin nominal 60 Hz with deadline misses, CBF 15 Hz, about 0.6 s from hand to robot).
2. **Time-resolved hardware evaluation of avoidance and stretch limitation.** Each moment labelled with module state,
   grasp, tracking, human motion, robot authority, competing limits, twin error and the evidence for infeasibility.
   Results: avoidance reduced depth-in-box exposure but did not hold the margin (E3); CBF-on contacts co-occur with competing limits (mostly a
   robot held at its workspace wall) and with twin error; the guard keeps the grasp at a cost in clearance, and
   without it the stretch limit was violated and a grip lost in every run (E4). Intentional ablations and supported infeasible intervals are reported apart from
   nominal control, never removed from the time accounting.
3. **Calibration judged by error against depth, directionally.** The calibrated twin beats the nominal one in 24 of
   24 runs across days (bundle effect; factor split pending). From deliberately wrong twins, the warm-up's chosen
   bending improves held-out motion after a visible bending error (D5, by 0.5 mm robust RMS; the fitted twin stays
   slightly worse than the reference) and the fit does not correct hand height (D3);
   a ×0.8 stretch error is below what the warm-up can see. The still hold bounds stretch only to about a decade
   (twin-start refits): report the effective stretch as "far below nominal", not as a precise, repeatable value.
4. **The gap is visible online** (residual vs clearance error, across cameras) and varies from run to run, already
   minutes after a fit; the offset it implies is an empirical, not certified, margin that rarely covers a whole run
   on another obstacle.
5. **Supporting simulation on a clean bench** (exact hands and calibration, violations only on purpose; known
   truth): the warm-up fit lands at nearly the same twin error from any start, which lowers the error of a twin one
   decade wrong in the identifiable direction in every case (R2d) but raised it for a correct twin on the matched
   mesh (R2), with biased values; with guard priority the stretch guard protects the sheet on pulls where clearance
   and slack cannot both hold, and the loop narrowly keeps the sheet off the box (0.5–2.8 cm) but not the margin
   (R6); a wrong twin overstates its clearance at the closest approach by 1.3–1.7 cm (R3).

**Claims and their status.**

| Claim in the paper | Evidence | Status |
| --- | --- | --- |
| C1 The loop runs live with a human; stated rates and latencies | Timing logs, `a8/deadline.json` | Ready: twin a whole frame or more behind schedule in 1.2 % of commanded states (0.2–2.3 % per run), rolling p95 over budget at some time in 20 of 48 runs, one 57-frame stall |
| C2 Avoidance reduces depth-in-box exposure on real obstacles | E3, A1b | Ready as depth inside the obstacle prism (decided 25 Nov evening), led by frames and clearance, which are robust to the measurement definitions (the run count is not). State that the margin was not held: every CBF-on run spent 2–53 % of its frames below 9.5 cm |
| C3 CBF-on contacts co-occur with competing limits (guard, walls) and with twin error | A2 episodes, timelines, `walls/` | Ready: per-interval limits from the logs (review form); unavoidability not proven |
| C4 Without the guard the stretch limit is violated and the grasp lost; with it, clearance is given up when both cannot hold | E4 spans, A6, operator | Ready as a description: 3 guard-off vs 2 guard-on runs, no test; grip loss qualitative (operator) |
| C5 Calibration closes most of the gap (bundle) | A4 across days | Ready; the factor split is open |
| C6 The warm-up partly corrects a visible bending error | A4 directional (D5); R2d and R2 (simulation, known truth) | Ready only narrowed. Hardware: one eligible case, on held-out motion, 0.5 mm robust RMS on errors near 31 mm (6 of 6, p = 0.031), the fitted twin still 0.4 mm worse than the reference; give the absolute numbers beside the percentages, D1/D3/combined beside it, and the start-state dependence of the fit (A5 starttest). Simulation: held-out error lower in 24 of 24 from a one-decade-wrong twin (R2d), but the fit lands at nearly the same error from any start and raised it from a correct twin on the matched mesh (R2): say it moves the twin to an effective point, not that it corrects it |
| C7 The gap is visible online and sets an empirical margin | A3 | Ready as an association (r = 0.84); no warning test, no guarantee. The offset rarely covers a whole run elsewhere (box_2 1 of 8, E4 0 of 5, E5 11 of 25). Say the gap varies from run to run, not that it grows with the fit's age (`a3/trend.json`) |
| C8 Visual correction helps a little | A7 | Ready as conditional replay |
| C9 Clearance and slack conflict; the priority decides | E3, E4, A2, A6; R6 (sim) | Ready on hardware and in simulation. R6: guard priority protected the sheet in every run and narrowly kept it off the box at the deepest pull (0.5–2.8 cm, not the margin; 4 of 6 single-parameter changes touched); without it 21–75 % stretch for at most 3.2 cm more clearance; no single retuning did better (one run each). Report the stretch, not the elastic plant's forces. The R6 figure needs a paper version |

**Do not claim:** a safety guarantee of any kind, on the real sheet or the twin; that the CBF held the 9.5 cm margin
on hardware; confirmed physical contact without independent labels; that any CBF-on contact was proven unavoidable (at most log-consistent or operator-assessed);
that contacts in relaxation episodes owe nothing to perception or the model; material identification or a material
modulus; a precise or repeatable stretch value (it is set by the fit's start state); stretch recovery from a
too-extensible start on hardware (in simulation it is partial and biased, R2d); that the warm-up fit cannot harm a
twin that is already right (R2); that the twin's error grows with the age of the fit; recovery of a too-stiff stretch or a too-soft bend (not identifiable); a
margin-loss threshold in approach rate (the 50 % point is an extrapolation); contact prevention from R3 (its CBF-off
carries did not touch either); the simulated elastic sheet's forces as real tear or slip forces; shear or hand-height identification; a conformal or
certified margin; a useful causal forecast of the sheet (≤ 0.5 mm over persistence); a safe hand speed; a pull or force bound on hardware; online adaptation; generality beyond one
sheet, one operator and two obstacles; that the slack–clearance weights are tuned; "first" physics twin plus CBF,
calibrated margin or real-hardware deployment.

---

## 8. What we need: the analyses

Freeze the run list first (`runs.csv` regenerated, exclusions from the lab log) and produce every table from one
script. The run is the statistical unit; the moment, labelled with its conditions, is the unit of evaluation
([moment-review protocol](fabric-moment-review-protocol.md)). Report per obstacle and pooled, with exact permutation tests and
bootstrap intervals.

### 8.1 Hardware analyses

| # | Question | Data | Method and tool | Output | Effort |
| --- | --- | --- | --- | --- | --- |
| A1 | Did the sheet touch the box? | Bags of every run with depth inside the box; overhead preview | Extract flagged frames; label contact blind to condition; validate the third-closest-point proxy | Contact counts per condition; validated proxy | 0.5 day |
| A2 | Why did CBF-on runs come close? | Per-frame audit clearance; `twin.npz` grips; `twin.cbf.jsonl.gz`; `twin.status.jsonl`; review.txt | New script, per frame inside the margin (below): twin error, latency and speed, authority, input loss; plus clearance against hand speed and acceleration | Attribution per condition; speed–clearance curve; the speed limit of the current loop | 1 day |
| A2b | When did the CBF act, when did the guard act, and when did they fight? | `twin.cbf.jsonl.gz` (nominal, CBF and final velocity, status, guard pairs), bag grips (TF, hand states), depth near each grip, wrist force | Timeline per run (protocol below); robust spans from raw grips; feasibility test per update; grip-loss detection | Seconds and episodes of CBF action, guard action and conflict per run; contact and over-stretch split into avoidable and conflict cases | 1 day |
| A3 | What drives the drift, and can depth correct it? | All 21–22 Nov runs | (i) residual over time, with drift episodes defined as in A2b step 4; (ii) refit grips on each run's first still seconds, keep stretch, replay, re-audit; (iii) regress the clearance gap on the residual near the obstacle; empirical margin offset trained on box_1, tested on box_2 (not conformal, see §5.0) | Drift figure; gap after refit; margin and its frame and whole-run coverage | 1.5 days |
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
7. *Single-layer baselines:* report the guard-off runs (E4) as the CBF acting alone, which keeps more clearance by
   stretching (not all of it) until a grip is lost, and the CBF-off runs (E3) as the guard acting alone, which keeps slack and lets the sheet touch.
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

### 8.2 Simulation re-runs on the clean bench

*Rewritten 26 November. The re-runs first planned here copied the hardware's settings and limitations (arm lag,
workspace walls, natural hand speed). On 25 November the user redefined them as a clean, isolated bench: the
simulation tests the loop and its safety layers with known truth, not a copy of the hardware. Design, settings and
log: `experiments/sim_eval/rerun/README.md`; procedure §9.*

| Setting | Clean bench |
| --- | --- |
| Plant | Isaac fabric cell, carbon sheet with a hidden material: A (the twin's nominal) or S (stretch ×0.5, bending ×3); the twin's own 28 × 28 mesh ("matched": exact truth in the twin's coordinates) or a fine 56 × 56 mesh |
| Hands | Exact (the plant's hand positions), scripted, peak at most 0.15 m/s (the robots' cap) |
| Arms | The plant's own servo, no added lag, full delivery, no workspace walls; R6 with ideal grips (the cloth's robot grips integrate the commands exactly) |
| Twin | 28 × 28, 8 substeps × 6 iterations, 3 cm patch grips (matching the plant), self-contact off, margin 9.5 cm, 0.15 m/s, guard slack 3.5 cm, delay 0.15 s, estimator feedback on, no online adaptation |
| Warm-up and calibration | The hardware's 194 s, 24-hold warm-up with the simulated person reacting to the cues; stretch and bending fitted with the grips held at their exact measurements, never the grip stage (25 Nov evening) |
| Violations | Only on purpose: pulls with no solution, the guard against clearance |

| # | Question | Status and main result | Output |
| --- | --- | --- | --- |
| R1 | Replay decomposition (S3) with the hardware's point grips on the 16 Nov patch-clamp datasets | Done. Not a warm-up test (the twin started near the truth). With the grip model wrong, neither fitted nor true coefficients help (13 mm floor); correction −0.3 mm | `results_rerun/r1/` |
| R2 | Identification with known truth from a twin at the nominal (A: no error; S: stretch ×0.5, bending ×3) | Done. Bending identified from the person's cue moves; stretch only bounded below from the twin start and biased soft (×0.22) from the sag start; identification cuts the held-out error on S from 5.2 to 1.2–1.5 mm (matched mesh) | `results_rerun/r2/` |
| R2d | The warm-up from a twin one decade wrong in the identifiable direction (stretch ×0.1, bending ×10 of the truth; alone and together), offline on R2's 8 datasets | Done 26 Nov. Visible and improved in 24 of 24; 38–83 % of the mismatch removed on the twin's own mesh; values biased (§6.1). The fit lands at nearly the same held-out error as from a correct twin (R2), so the gain is the distortion exceeding the fit's own floor. The twin-start variant fails once bending is wrong; a faithful twin-start test would need Isaac recordings with the wrong twin running live (not run) | `results_rerun/r2d/` |
| R3 | Closed-loop carries with the wrong (nominal), identified and true twin at 0.05–0.15 m/s; CBF off | Done. No contact with the CBF on (21 carries, true minimum 7.4–12.9 cm), nor with it off (2 carries, 4.9–5.4 cm): R3 tests the margin, not contact; the wrong twin overstates its clearance at the closest approach by 1.3–1.7 cm, the identified ~0.9 cm, the true ~0.25 cm | `results_rerun/r3/` |
| R6 | Controlled conflicts: descents of 0.50 m (feasible), 0.65 and 0.80 m (hands 7 cm below the box top) at 0.10 m/s; system (guard priority), clearance priority, guard off, CBF off; at 0.80 m the guard gain, slack and barrier rate one at a time; the system at 0.80 m three times | Done 25 Nov with ideal grips (the first set, in which the arms could not reach the CBF's 45–50 cm moves, is withdrawn). Guard priority protects the sheet in every run; without it 21–75 % stretch; the loop as built kept the sheet off the box at 0.80 m (3 of 3) but not the margin; no single change did better (§6.1, §6.2) | `results_rerun/r6/runs.csv`, `tradeoff.pdf` |
| R4, R5, R7 | Real hand paths, injected-error attribution, workspace walls | Dropped with the clean bench: they reproduce setup errors the bench excludes | – |

Open for the paper: the R6 figure in paper form; task progress beside clearance in R3 and R6 (audit: a controller
must not look safe by doing little); R2d from the twin start with Isaac recordings, if wanted. The plant and the twin
share the solver, so simulation truth is not an independent physical validation.

---

## 9. Paper structure and figures

Eight RA-L pages (six plus two paid).

| Section | Pages | Content | Figure or table | From |
| --- | --- | --- | --- | --- |
| I. Introduction | 0.75 | Human-led sheet manipulation; a twin-based system and why its operating envelope must be judged moment by moment | – | – |
| II. Related work | 0.5 | §3 of this plan | – | §3 |
| III. System | 1.25 | Observer, twin, clearance CBF, stretch guard, bridges, latency chain | Fig. 1: cell and loop; Table I: timing per stage | A8 |
| IV. Twin–reality gap and calibration | 1.25 | What sets the gap; the still-hold fit; wrong-twin tests judged directionally (eligible cases first, robustness cases apart) | Fig. 2: residual over the sheet, 20 vs 21 Nov; Fig. 3: per-case paired error D/F/R; Table II: eligibility and identifiability | A4, A5, R2, R2d |
| V. Online gap monitoring | 0.75 | Residual predicts clearance error; drift; measured margin | Fig. 4: gap vs residual and drift | A3 |
| VI. Operating-envelope evaluation on hardware | 1.25 | CBF on vs off; time in each condition (nominal, competing limits, authority limits, degraded input, ablation); guard on vs off within E4 | Fig. 5: per-run observed clearance; Fig. 6: condition timeline of one contact episode and one guard-off run; Table III: time and outcomes per condition, with evidence levels | A1, A2, A6, moment review |
| VII. Simulation | 0.75 | Clean bench with known truth: the warm-up from a clearly wrong twin (R2d); the guard–CBF priority on pulls with no solution (R6); the cost of a wrong twin near the obstacle (R3) | Table IV: R2d visibility, held-out error and recovered values; Fig. 7: R6 trade-off, true minimum clearance against the largest stretch beyond rest length | R2d, R6, R3 |
| VIII. Limitations, future work, conclusion | 0.5 | §6.2, §11 | – | – |

Video: box_1 with the CBF on and off, side by side from the bag's overhead preview, plus phone footage if any.

---

## 10. Schedule to 1 December

1. **Wed 25 Nov.** Housekeeping (§4.4); A1; A5; start A4 paired replays overnight.
2. **Thu 26 Nov.** A2 attribution and speed–clearance; A2b CBF–guard timeline and conflicts; A3 drift and per-run
   refit; A8. Start R1 and R2 overnight.
3. **Fri 27 Nov.** A3 margin; A6. Start A7 overnight. Write III and IV. (R1, R2, R3 and R6 ran on 25 Nov, R2d on
   26 Nov; R7 dropped.)
4. **Sat 28 Nov.** Write V–VII from frozen figures. First full draft to Prof. Wen.
5. **Sun 29 Nov.** Video. (R4 and R5 dropped.)
6. **Mon 30 Nov.** Revisions; PaperCept check.
7. **Tue 1 Dec.** Submit.

Cut in this order if time runs short: A7, R1 (R4, R5 and R7 were dropped with the clean bench on 25 Nov). Do not
cut A1, A2, A2b, A3, A4, R2d, R3 or R6.

Fallbacks: if A1 confirms contact with the CBF on, report it with A2's attribution; the claim is already a
reduction. If A4's paired replay shows no gain after the warm-up, contribution 3 becomes the characterisation of
the gap and the repeatable stretch fit. If the A3 refit does not remove the drift, report the gap as observable and
the margin it requires, with online refitting as future work. (25 Nov: the last two happened.) If no person labels
the A1 crops, the paper reports the depth proxy only. If the moment review is not finished, Table III reports the
log-derived conditions with their evidence level (`log_consistent`, geometric) and says so. The audit's advice: decide
on the 1 December submission after its P0 checks, not from the deadline alone.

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
| Framing | The gap-centred paper (superseded the same afternoon, see below) |
| CBF-on contact | Report it, with the attribution and the speed envelope |
| Simulation | Re-run the simulation studies with the hardware-era settings (R1–R7); superseded the same day by the clean bench (below) |
| Deep-pull situations | They occur in almost every run. Evaluate them per episode from the logs (the CBF reporting no solution, the workspace wall hit, the stretch limit hit, and contact detected from the twin or from excessive twin − depth or estimate − depth error near the obstacle), not by a list of runs |
| Slack-versus-clearance weights | Mention them as adjustable and not yet tuned on this setup |
| Reach limits | Report reach-limited failures as their own class. Broadening the workspace (another setup or tuning) is future work; the current limit is accepted |

**Decided on 25 November, afternoon (operator's Revision 2 of the audit; consequences checked against the logs in the
[audit response](fabric-paper-audit-response-2026-11-25.md)):**

| Question | Decision |
| --- | --- |
| Framing | Integrated collaborative 2D manipulation system with an operating-envelope evaluation (§7); replaces the gap-centred framing |
| CBF-on contact | Not by itself a CBF failure: evaluate each moment under its active modules, grasp, tracking and authority; grade infeasibility evidence; keep twin error as a concurrent cause |
| Guard-off runs | Intentional over-pull ablations, reported qualitatively: the stretch limit was violated and a Blue-side grip lost in every run, stopped within 5–10 s (operator, 25 Nov evening); the loss time is not located. The intent is the operator's account: the 20 Nov plan (10 + 10 interleaved runs, "the person lets go if it tightens") and the lab log record only GUARD=off, so the paper should say the guard-off runs were pushed past the stretch limit, not that over-pull was the pre-planned protocol |
| Contact measure (25 Nov evening) | Depth inside the obstacle prism only; no visual labels; Claude's provisional labels and accuracy figures dropped |
| CBF-on contact limits (25 Nov evening) | From the robot grips against the MoveIt-swept workspace boxes at the contact frames (operator's rule, `paper walls`) |
| Calibration | Directional: distortions count as identification tests only when visible before the fit; hand height and combined are robustness cases; shear outside scope |
| Bending terminology | "More bending" = more deformation = a lower bending coefficient |
| Evaluation unit | Every recorded moment, with documented exclusions (`experiments/hardware/review/`) |
| Simulation design (25 Nov) | A clean, isolated bench, not a copy of the hardware: exact hands and calibration, hand speed within the robots' cap, no arm lag or workspace walls, the default box, the carbon sheet with a hidden material; violations only on purpose. R4, R5 and R7 dropped (§8.2) |
| Simulation calibration test (25 Nov evening) | Stretch and bending only, with the grips held at their exact measurements (`--no-grips`); no grip fit in simulation. R1 and R2 report only these fits; the grip-fitted ones are kept as a record |
| Warm-up tests (25 Nov evening) | Only from a twin clearly wrong, about one decade, in the identifiable direction: more stretch and less bending (stretch coefficient ×0.1, bending ×10). A warm-up on a twin that already fits is not a test; R1 and R2's calibration rows are therefore not warm-up tests. R2d is the test |

**Still open:**

- [ ] First full draft on 28 November instead of 25 November.
- [ ] Accept one operator, one stand-in sheet and two obstacles as stated limitations; no more lab time.
- [ ] Moment review (`experiments/hardware/review/`): guard-off and contact rows, the coverage of all 73 catalogued
  recordings from the logs (`paper coverage`, Table III's time per condition) and the configuration check against
  the lab records (`paper config`, 0 mismatches), done 25 Nov evening; exclusions and calibration cases open.
- [x] A1: depth only (25 Nov evening).
- [x] Scripted the two quick checks of 26 Nov: `paper a3 trend` (no growth with the fit's age within blocks; C7) and
  `paper a8 deadline` (1.2 % of twin states a frame or more behind schedule; C1).
- [ ] Submit on 1 December or later, after the P0 checks of the audit response.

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

### 13.10 Added after the audit (25 November; existence checked)

- Aksoy & Wen, *Planning and Control for Deformable Linear Object Manipulation*, [arXiv:2503.04007](https://arxiv.org/abs/2503.04007), IEEE T-ASE ([doi](https://doi.org/10.1109/TASE.2025.3635685)). Direct lab predecessor with real tent-pole and rope transport.
- Anatoliotakis, Koustoumpardis & Moustakas, *A Framework for Digital Twin-based Robotic Cloth Manipulation*, J. Intell. Robot. Syst. 111:120, 2025. [doi](https://doi.org/10.1007/s10846-025-02317-1)
- Bonci, Di Biase, Longhi & Kermenov, *Human-Robot Co-Transport of Flexible Materials Using Deformation Constraints*, ETFA 2024. [doi](https://doi.org/10.1109/ETFA61755.2024.10711132)
- Kermenov et al., *Near Time-Optimal Trajectories with ISO Standard Constraints for Human–Robot Collaboration in Fabric Co-Transportation*, Robotics 14(2):10, 2025. [doi](https://doi.org/10.3390/robotics14020010)
- Li, Hu, Wang, Nakahira & Liu, *Online Safety Filter for Deformable Object Manipulation with Horizon Agnostic Neural Operators*, [arXiv:2605.01069](https://arxiv.org/abs/2605.01069) (fluids in simulation).
- Kruse, Radke & Wen, human–robot collaborative handling of a deformable material with a mobile dual-arm robot, ACC 2017 (exact title and DOI to take from IEEE Xplore before citing).
