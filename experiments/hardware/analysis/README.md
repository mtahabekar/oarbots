# RA-L hardware analyses

Scripts for [docs/fabric-analysis-procedure.md](../../../docs/fabric-analysis-procedure.md). Run everything through
`scripts/hw/fabric_run.sh paper <step> [options]`; outputs go to `experiments/hardware/results/paper/<step>/` with a
`provenance.json`, working files to `/media/taha/ExtermeLinux/claude-1000/-home-taha-ros2-colcon-ws-src-oarbots/paper/`.

| File | Contents |
| --- | --- |
| `catalog.py` | Frozen run list (§5): experiment, obstacle, condition, distortion, phase, fit used, exclusions; `check()` re-checks every run against its `condition.txt` and `cell/obstacle.yaml` |
| `hwdata.py` | Loaders: run cell snapshot, CBF log, status log, twin and depth, bag signals (cached), deadman windows from the bag, overhead camera projection, filters |
| `metrics.py` | Per depth frame (M1, M2, M3, M3c, M19, M22) and per CBF update (M5–M12, M14–M17) tables, cached per run; run summaries |
| `housekeeping.py` | `paper verify` (manifests), `paper reaudit` (twin_audit on every run), `paper catalog` |
| `a1_contact.py` | A1: `extract`, `sheet`, `silver`, `score` |
| `a4_warmup.py` | A4: `params`, `insample`, `asrun`, `replay` (GPU), `sensitivity` (GPU), `report` |
| `a5_fits.py` | A5: `gripcheck` (GPU), `table` (`refit` optional) |
| `a2_attribution.py` | A2: `tables`, `episodes`, `speed` |
| `a3_drift.py` | A3: `series`, `drift`, `gap`, `conformal` |
| `a6_guard.py` | A6: `run` |
| `a8_timing.py` | A8: `timing`, `prediction` (GPU) |
| `a7_correction.py` | A7: `replay` (GPU, free / corrected / live, Silver withheld), `report` |
| `stats_primary.py` | Primary test (1), `paper stats` |
| `perturb_contact.py` | `paper perturb run`: E3 primary test (1) under a fixed grid of measurement perturbations (audit P0) |
| `support_residuals.py` | `paper support run|selftest`: twin − depth on all recorded sheet points, ungated, exact point-to-triangle (audit P0) |
| `walls_contact.py` | `paper walls run|apply`: workspace walls (MoveIt-swept `bridge.yaml` boxes), guard and speed at the CBF-on contact frames; `apply` fills the `seed_contact_*` review rows still `log_seed` |
| `coverage_timeline.py` | `paper coverage run|apply`: every condition axis as intervals on the CBF update grid for the 51 closed-loop runs (deadman, enabled, grip fault, hand absent, CBF acting/relaxed/over cap, guard acting/limited/opposing, robot at a box face, wall clip/block, span, depth in box, clearances); time per condition by precedence; `apply` fills the per-recording coverage rows |
| `config_check.py` | `paper config run`: intended (catalogue) vs recorded (condition.txt, the run's cell/twin.yaml and fusion.yaml) vs runtime (guard state and CBF changes in twin.cbf.jsonl) vs the 21 Nov lab log (filing, phase by time against each E5 warm-up, the fitted values it records) for every 21-22 Nov run |
| `review_forms.py` | Moment-review forms: `paper review seed` (copy and seed from the logs, never over existing forms), `paper review status` |
| `queue_audit_gpu.sh` | GPU re-runs of the 25 Nov audit (A8 causal prediction, A5 twin-start refits), started after the Isaac queue |
| `hw2_timeline.py` | `paper hw2 run|report|figure`: session 2 (7–9 Dec) as one recording: every CBF update labelled with its configuration and active state, measured outcomes (depth clearance, wrist load since the press in the world frame, raw spans), incidents with the system's state over [start − 0.7 s, end], groups, readings, timeline figures |
| `provenance.py` | `provenance.json` (latest) and `provenance_<step>.json` writer, with source and cell-config hashes |

## Log

### 2026-11-25

**Housekeeping (§2).** Cell restored (`cell-restore`; twin/fusion/calibration equal to the committed 15:57 fit). Data
of 21–22 Nov committed (2bac977). Lab log: box_2 runs filed under box_2, end of session added. `twin_audit.py`:
`clearance_moving.seconds` clips each deadman interval to the recording at both ends (live_164441: −82.8 → 129.0 s).
Every run re-audited (`paper reaudit`): on 21–22 Nov only live_164441 changed, and only `seconds`; every other
closed-loop audit reproduced exactly. The 20 Nov runs and live_140423 were upgraded from an older audit version.
`paper verify`: all 73 data folders match their manifests. Catalogue frozen (hash in each provenance file): 73 runs,
66 kept; 47 closed-loop runs kept, 38 with the CBF on (the first pass's 40 included live_161421 and live_162228).
`results_table.py`: DISTORT with several terms was cut at the first space (fixed).

**Definitions checked against the first pass (live_164441).** CBF active, guard active and conflict reproduce
(64.7/28.0/26.9 % vs 64.7/27.9/26.9 %). Differences are definitional: the first pass used `auto_start.log` windows
(1 s) and the grip at twin time t for walls; the scripts use the bag's deadman edges and the grip at t + delay (when
the command reaches the bridge), wall clip 72.2 % vs 68.8 %. Hand speed: the §6.2 median filter (0.23 s) lowers p50
from 7.4 to 6.5 cm/s and p95 from 23.7 to 22.2 cm/s on this run; samples while a grip is missing are dropped (the twin
freezes that corner). M12 (span at the reach clamp) is computed over commanded updates: 0 % on live_164441, while
41 % of all updates had pair 02 at the clamp — the first pass's 27–35 % likely counted all frames (to check in A2).

**A1 (contact).** 255 overhead preview crops (117 flagged frames with ≥ 3 depth points inside the prism, 90 controls
with nothing inside and real clearance < 5 cm, 48 twin-contact-only), shuffled and anonymised. Flagged-frame counts
reproduce the first pass exactly (CBF off: median 147, 67–245; CBF on: 4 of 9 runs, 0–79). Provisional blind labels by
Claude (a person should label the same form): flagged 34 contact / 1 no contact / 82 cannot tell; controls 12 / 4 /
74. Decidable flagged frames are contact in 34 of 35. On the low red box (box_2, visible lid) 25 of 28 flagged and 4
of 7 controls look like contact: a sheet resting on the lid stays above the prism top and is not "inside", so M2
counts are a lower bound on contact. The tall box (box_1) is mostly undecidable from above (184 of 220 crops).
Independent check with Silver's wrist camera (never used by the estimator or twin): depth inside the prism in 23 of 39
flagged frames with a Silver frame within 0.25 s, 0 of 23 controls.

**A5 (fits).** 8 fits: 7 within ×0.034–×0.041 of nominal stretch (CV 7.4 %, log10 sd 0.031 without D3); D3 ×0.132.
The 14:05 still-hold fits are `static_fit_8x6_point` in the two morning warm-ups. Held-out hand-cue error (grip-check,
each against the cell the fit saw) improves 0.9–1.8 mm in 4 of 5 fits; the combined-distortion fit is worse on its
own still hold in the check (13.6 → 20.1 mm) although its in-sample grip cost fell 13.9 → 10.9 mm: to explain.

**A4 (warm-up).** Recovery against the reference cell: D1 stretch 28 %; D5 bending fully (overshoot to 0.55 × the
strip value); D3 hands not recovered (+2.9/+3.1 cm left), stretch ×3.2 instead; combined: stretch 76 %, bending and
hands not. Fitted − distorted hand offsets equal the fit's own values (the paired-replay basis is consistent).
Free-run replays: 10 s each. The procedure's pre-check (replay of the as-run twin reproduces the live twin) fails:
mean particle distance 12–95 mm. Cause: the live twin was corrected toward the estimate (feedback on: 25 s⁻²,
integral up to 5 m/s²); the mismatch follows the live twin−estimate disagreement (Spearman 0.83) and correction force
(0.66), not obstacle contact (−0.35). The free-run replays are therefore a model-only comparison (what the fit
changes); the corrected replay (A7 step 1) is the check that should reproduce the live twin.

**A2 (attribution).** Run shares reproduce the first pass where the definitions match (CBF active 66.2 %, 57.6–78.7;
no solution with guard or wall 24.1 %, 8.9–50.3, in 38 of 38 CBF-on runs; wall clip 71.7 / 66.2 %; robot p95
14.7 cm/s; follow lag 0.5 s). Corrections to the first pass:
- M7 as defined (any change after the CBF) also counts the 0.15 m/s speed cap applied after the CBF: 40–60 % of it in
  guard-on runs and all of it in guard-off runs. M7 is now the guard's own logged change (`change_mps`); the old one is
  `m7_post`, and M24 marks the CBF asking for more than the cap. Guard active E3 CBF on / off: 13.4 % / 5.6 % (first
  pass 24 / 83 %, nearly all speed cap); conflict 9.0 % (4.7–17.0; first pass 19 %); CBF above the cap 22.5 % (9.8–43.5).
- Grip missing (M17) is 0.5 % (0–3.6 %) of the deadman window; the first pass's 29 % (2–62 %) is reproduced exactly
  over all enabled time, i.e. mostly the idle tail after the last release.
- Span at full length (M12) is 0–5 % of commanded updates; the first pass's 27–35 % was over all updates.
- Twin contact (M21): 12 of 38 CBF-on runs during commanded updates, 24 of 38 over all updates.
Episodes (CBF-on runs, real clearance below the 9.5 cm margin or M2, merge 0.5 s, tau 0.7 s, activity share 0.25):
301; strict classes (guard opposing the CBF, wall clipping the CBF's own correction): no solution 216, avoidable twin
error 37, avoidable latency and speed 26, reach-limited 15, unexplained 6, input loss 1 (sensitivity at shares 0.1
and 0.5 in episodes_share_sensitivity.csv). Contact episodes (29): 25 no solution; in all 29 the twin's own clearance
fell below the margin (median minimum 4.0 cm): the twin saw every contact coming, the CBF relaxed, and the guard or a
wall opposed it. The A2 step-4 offline re-solve is not possible: the CBF log keeps no rows (`total_rows` 0).
Speed: losing the margin does not rise with hand speed (41 % of frames below 5 cm/s, 12 % at 55–60 cm/s; the person
is slow when pulling the sheet down onto the box). It rises with the twin clearance's approach rate: 11–14 % when not
approaching, 31 % at 5–10 cm/s, 39 % at 10–20 cm/s; logistic 50 % at 17 cm/s, near the 15 cm/s robot cap.

**A3 (drift, gap).** Primary test (3): real − twin clearance against twin − depth, run medians: first-pass definition
r = 0.77 (CI 0.64–0.88), n = 48 (first pass 0.71, 49 runs); this script's commanded frames r = 0.84 (0.72–0.93),
slope 1.6 mm per mm, n = 47; against the contact-region residual M3c r = 0.55; per frame r = 0.53 (run bootstrap
0.44–0.61). theta_drift (p95 of |M3| in the first 60 s after each fit) = 45 mm (24 mm from the E3 fit alone); drift
episodes > 1 s in 36 of 47 runs (median 9.5 % of the window); disconnected corners rare (Blue 14, Silver 3 runs at
1 s). Split-conformal margin from E3 box_1 frames: +11.7 cm on the twin's clearance; coverage box_2 86 %, E4 88 %,
E5 96 %; conditioning on M3c does not help (box_2 66 %). Per-run refit (step 3) not yet run (GPU).

**A6 (guard).** Raw robot-hand spans (bag hands, TF robots) agree with the twin's to 0.0 mm (−0.1 to +0.5) where the
twin did not clamp. CBF only (E4 guard off, 3 runs): span p95 −2.7/−3.3 cm from rest (inside the 3.5 cm slack), real
clearance p5 −0.9 cm, 17 M2 frames; both (35): −7.7/−8.5 cm, +5.6 cm, 0; guard only (E3 CBF off, 9): −9.3 cm,
−11.1 cm, 147. Wrist force change p95 is 12–13 N in every layer: not informative while gate H5 is open.

**A8 (timing).** Twin frame p50 4.8 ms, p95 15.5 ms (10.9–18.1; budget 16.7); CBF compute p95 5.8 ms, QP 0.8 ms;
hand state age 137 ms (p95 176); depth age 144–153 ms; estimator latency 245 ms (p95 405); twin delay 150 ms; CBF
period 67 ms; hand-to-robot follow lag 0.47–0.53 s. tau = lag + hand-state age = 0.64 s (0.7 used).

**A4 paired replay, final (49 runs, `paired_replay.csv`, `paired_tests.json`).** Primary test (2), E5 fitted vs
distorted cell (robust RMS, tanh 50 mm): median −0.12 mm (CI −0.40 to +0.19), 16 of 24 runs better, Wilcoxon p = 0.62:
no overall gain. By distortion: D1 −0.10 mm (4/5), D5 −0.50 mm (6/6, p = 0.031), combined −0.43 mm (6/6, p = 0.031),
D3 +0.94 mm worse (0/7, p = 0.016; p95 +10 mm): the D3 fit stiffened stretch ×3.2 instead of lowering the hands, which
helped the still hold and hurt the motion. Fitted cells stay worse than the reference (+0.65 mm, 5/24, p = 0.0005). The
distortions are small against the free-run floor (p95 62–110 mm). Across days (step 5), same recorded grips: the
calibrated model (point grips, fitted stretch, strip bending, self-contact off) against the 20 Nov nominal model
(3 cm patches, nominal stretch, self-contact on): E3 runs 18 of 18 better, median |twin − depth| −36.5 mm (CI −43.9 to
−32.2), p95 −41.8 mm, p = 7.6e-6; 20 Nov runs 6 of 6 better, median −52.1 mm, p95 −41.2 mm, p = 0.031. Calibration
closes most of the gap; the short warm-up from a small distortion does not measurably add to it.

### 2026-11-25 (morning)

**A4 step 6 (identifiability, `d3_sensitivity.json`).** On the still hold, with 20 mm independent noise per point,
stretch, hand height and bending are all locally informed in both warm-ups (hand height 18.6 mm of residual per 2 cm
in D3, 7.5 mm in E1). The difference is coupling: hand height and stretch correlate −0.62 in D3, +0.04 in E1. The D3
failure is therefore more likely the staged fit (the grip stage is corner-weighted, far points at 0.1, and left the
hands almost unchanged; the stretch stage then absorbed the hand-height error as ×3.2) than a missing signal. Test in
R2 with known truth (joint grip + stretch stage, or whole-sheet weighting).

**A2 step 6 (timelines, `timeline_<class>.pdf`).** One episode per strict class. In the contact episodes the two
causes act together: at the frames with depth inside the box the twin's clearance was a median 6.0 cm (−0.3 to 11.8;
above the margin in 3 of 29) and the real sheet a further 11.6 cm in (4 to 39 cm, against the capsule, which is larger
than the box). The CBF could not hold the margin (no solution, with the guard, a wall or the speed cap against it), and
the twin's error turned the remaining 6 cm into contact. The class order (no solution before twin error) must not be
read as "twin error played no part".

**Primary test (1): contact, E3 CBF on vs off (`stats_primary.py`, `results/paper/stats/`).** Runs with depth inside
the box: on 4 of 9, off 9 of 9, Fisher p = 0.029. Frames inside: on median 0 (0–79), off 147 (67–245), exact
Mann–Whitney p = 0.0001, Hodges–Lehmann shift −133 frames (−161 to −82). Real clearance p5: on +3.1 cm, off −11.1 cm,
p = 0.0008, shift +20.9 cm (12.2 to 33.2). Per obstacle: box_1 p = 0.008 (frames, p5), box_2 p = 0.057 (frames),
0.029 (p5). Hand speed p95 did not differ (25.5 vs 27.1 cm/s, p = 0.34). Contact counts are lower bounds (A1).

**A7 (correction, withheld camera; `a7/correction.csv`, `withheld.csv`, `tests.json`).** Each run's commanded window
replayed from the live twin's recorded state with the run's configuration and obstacle: free, corrected (recorded
estimates through `Nudger`, applied at max(measurement, received − delay) against the twin state at the measurement
time, as the live node does), and the live record. Replay check: corrected vs live mean particle distance median
8.5 mm (max 30), free vs live 21 mm; corrected and live do not differ against depth (p = 0.63). Correction vs free
(47 runs): robust RMS −1.2 mm (33.3 → 31.4), better in 45, p = 3e-11; p95 −5.8 mm (112 → 102), 44 of 47; bias −28.3 →
−19.4 mm; real − twin clearance −6.2 → −5.2 cm. On Silver's wrist camera (withheld, 21 runs): corrected better in 20
of 21 (−1.2 mm, p = 5e-6). The estimator itself on that camera: RMS 17.7 mm, median +8.6 mm, p95 42 mm, far closer
than the corrected twin (31.3 mm, p95 97 mm): the correction transfers a small part of what the estimator knows.

**A8 prediction (`a8/prediction.csv`, `prediction_summary.json`; `prediction-eval` on all 47 runs).** Robust RMS
against raw depth, medians over runs, at 0.1 / 0.33 / 1 s: twin free-run prediction 33.3 / 32.8 / 32.3 mm, holding the
start state 33.4 / 33.1 / 34.4 mm, the live corrected twin at the later time 33.3 / 32.7 / 31.6 mm. The model beats
holding still at 1 s by 1.45 mm (41 of 46 runs, p = 3e-7) and at 0.33 s by 0.2 mm (p = 0.007), not at 0.1 s; it trails
the live corrected twin by 0.5 mm at 1 s (3 of 46 better). Prediction error is dominated by the static gap, not the
dynamics.

**A3 step 3 (per-run refit, `a3/refit.csv`, `refit_tests.json`).** No run had a 3 s still segment before its first
command by hand speed (glove jitter); by position (both hands within 2 cm, p95, of their median for 3 s) 18 of 47
did. static-fit on that window (grips; stretch held within ±0.01 decade; `identify_replay` window `held:A:B`) lowered
the hold's own error 11.7 → 8.8 mm (median; offsets median 1.2 cm, p95 5.7 cm). Over the run's commanded motion
(free-run replay, recorded vs refitted grips): robust RMS −0.16 mm (13 of 18, p = 0.09), p95 −0.28 mm (p = 0.73),
|median| −0.38 mm (p = 0.83). A grip refit at the start does not remove the drift: report the gap as observable with
the margin it requires, online refitting as future work (plan §10 fallback). M4 for the refit was not computed (the
free-run replay keeps no positions).

### 2026-11-25 (afternoon): scientific audit, Revision 2

Audit package `docs/GPT_updates/Fabric_Paper_Scientific_Audit_2026-11-25/` (by the user with GPT; Revision 2 adds
the operator's account). Point-by-point verdicts in `docs/fabric-paper-audit-response-2026-11-25.md`; moment-level
protocol `docs/fabric-moment-review-protocol.md`. The audit's patch was applied for the code only (and then corrected);
its document hunks were merged by hand because they deleted the §7 episode rules and §10 statistics of the procedure
and the §6/§7 tables of the plan.

**Code.** `stats_primary.py`: exhaustive label permutation with average ranks (ties), pooled and stratified by
obstacle; Moses interval kept (the audit's bootstrap is weaker at n = 9) and an off-by-one fixed (the interval was one
order statistic too narrow: 94.9 % simulated coverage, now 96 %); difference of medians; inclusion sensitivity.
`a2_attribution.py`: `class_summary.csv` reports both class columns (it had summarised the loose `primary` while the
text quoted `primary_strict`) with publication names. `a1_contact.py`: decidable-sample precision/recall, provisional
flag. `a3_drift.py`: the margin is an empirical frame-quantile offset; whole-run coverage; run-level split-conformal
check; cross-camera gap. `a6_guard.py`: reruns on the current M7 (guard's own change); within-E4 comparison; grasp-slip
candidates (span > rest + 3 cm for ≥ 0.5 s, all pairs including 01) with pre/post split. `a4_warmup.py directional`.
`a5_fits.py refit-twinstart|starttest`. `prediction_eval.py`: `--future-grips recorded|hold|constant_velocity`
(the twin's grip targets were also set from the first future sample: fixed), `--intervals`; `a8_timing.py prediction
--future-grips ... --commanded`. `provenance.py`: per-step files with source and cell hashes.

**Re-run (CPU).** `paper stats`: frames inside p = 0.00008 (stratified 0.0003), clearance p5 p = 0.0008 (stratified
0.0001), HL +20.9 cm (Moses 12.1–33.6), difference of medians +14.2 cm; with live_161421 added 4 of 10 vs 9 of 9,
Fisher p = 0.011 (live_162228, live_183749 have no usable window). Margin-share below the margin: pooled p = 0.09,
stratified 0.025. `paper a2 episodes`: strict 216/37/26/15/6/1 (loose 229/11/13/45/2/1); E4 guard on 14 strict
no-solution episodes (46.7 % of commanded time, 6 with contact). `paper a1 score`: unchanged counts (fp = 1 of 35
decidable flagged: M2 is not a strict lower bound). `paper a3 conformal`: whole runs covered by +11.7 cm: box_2 1/8,
E4 0/5, E5 10/24; run-level 95 % bound infinite (10 runs, rank 11); 90 % illustrative 25.3 cm. `paper a3 gap`:
cross-camera r = 0.82 / 0.84 (E3 0.88 / 0.93). `paper a6 run`: guard active with the guard off 0 % (was 28 %),
"both" 11.6 % (was 24.7 %); within E4 guard off vs on: depth-in-box 17 vs 91.5 frames, p5 −0.9 vs −7.7 cm, edge 01
p95 +4.0 vs −1.9 cm. Slip candidates: 19, all in the three guard-off runs (pair 01 in each, first at 7.2 / 10.1 /
16.7 s after the first deadman press; 03 in each, 13 once), none in the other 44 runs; guard-off depth-in-box frames
0 before the first candidate, 35 / 3 / 17 after. `paper a4 directional`: D1 not eligible (D worse in 1/5; hold cost
reference 37.0 > start 35.8 mm), D5 eligible (6/6; removed 59 % RMS, 98 % p95; bias −1.1 / +3.5 / −6.7 mm), D3 7/7
mismatch but worse after the fit, combined 6/6 and 24 % removed (bending moved to ×100, lower bound only, not applied).
D1's bending stage (bending never distorted) and D5's both ended near ×0.55 of the strip value; the E1 fit gave an
upper bound only. `paper review seed`: forms in `experiments/hardware/review/` (90 inventory rows, 7 ledger rows,
138 interval rows of which 48 log seeds, 4 calibration cases).

**Queued (GPU; `queue_audit_gpu.sh`, log `WORK/audit_gpu.log`).** A8 prediction in deadman windows with recorded,
held and constant-velocity grips; A5 twin-start refits of the six fit-apply warm-ups and `starttest`. First start at
14:41 overlapped the simulation session's R6 carries from 14:42 to 14:58 (it had waited only for `queue_isaac.sh`;
killing one `prediction_eval` child left the `a8_timing.py` loop running, which finished all 47 recorded-grip runs);
the simulation session was told and treats those carries as contaminated. The script now waits for 5 quiet minutes with no Isaac or re-run process, and is started
only when that session reports the GPU free. Three `prediction_eval_cmd.json` files (live_162658, 164441, 170719) were
written and kept: offline replays, values independent of contention. live_164441 has no 1 s horizon in either the old
or the new run (no depth frame matched; pre-existing). Twin-start caveat (simulation: the twin settles to < 1 mm only
after about 60 s): the hardware twin had run 36 s (warmup_1_1_135705), 71, 57, 64, 54 and 54 s before each still
window; treat 135705's twin-start result as unsettled, and a flat stretch cost from a twin start as a lower bound.

**A5 start-state check (`paper a5 refit-twinstart`, `starttest`; GPU 16:39–16:49, after the simulation session
released it).** The six fit-apply warm-ups refitted with fit-apply's cell, numerics and stages but `--start-from twin`
(`a5/starttest.csv`; log10 relative to each warm-up's starting cell, sag start → twin start; [range within 1 mm of
the best]): E1 135705 +0.03 [0, 0.03] → −0.40 [−0.7, +0.4] (twin had run only 36 s: unsettled); E1 155730 +0.05
[0, 0.2] → −0.22 [−0.7, +0.2]; D1 +0.03 [0.03] → +0.62 [+0.3, +0.83]; D5 −0.06 [−0.1, −0.06] → −0.16 [−0.5, +0.7];
D3 +0.51 [+0.52, +0.57] → −0.28 [−0.46, +0.7]; combined +0.07 [+0.03, +0.57] → −0.25 [−0.9, +0.3]. From the twin start
the still hold leaves stretch flat over about a decade (as in simulation R2); the narrow, repeatable hardware values
(×0.034–0.041, CV 7 %) come from the sag start, not from the data. Every twin-start range still excludes the nominal
30 000 (+1.4 decades): the hold says "much softer than nominal" and no more. Bending from the twin start: D5 upper
bound only near its ×30 start (the sag start found −1.73 decades), D1 "identified" at +1.7, E1, D3 and combined not
identifiable or upper bound only. So the bending fit is start-dependent; D5's correction rests on the held-out motion
replays (A4: the sag-start fitted cell better than the distorted one in 6 of 6 runs), not on the fit's objective.

**A8 (recorded grips, deadman windows; ran 14:41–14:58 beside the simulation session's R6, offline values
unaffected).** `a8/prediction_summary_cmd.json`: model vs holding still 0.1 s −0.1 mm (17/31), 0.33 s −0.3 mm (23/32),
1 s −2.8 mm (34/37, p = 6e-7); the live corrected twin 0.1–0.7 mm better than the model. 31–37 of 47 runs have starts
whose horizon fits a deadman window. Causal runs (17:42–18:07, GPU released by the simulation session; `prediction_summary_hold_cmd.json`,
`_constant_velocity_cmd.json`): Robust RMS against raw depth in deadman windows, median over runs; "persistence" = the start state compared with the later depth. Recorded future grips (oracle): the twin beats persistence by 0.1 / 0.3 / 2.8 mm at 0.1 / 0.33 / 1 s (34 of 37 runs at 1 s). Held grips (causal): 0.1 / 0.5 / 0.4 mm (37 of 39 at 1 s, p < 1e-6). Constant-velocity grips (causal): 0.1 mm better, 0.1 mm worse (n.s.), 0.9 mm worse at 1 s (better in 5 of 39). The live corrected twin at the later time is 0.7 (oracle) to 2.5 mm (held) better than the model at 1 s. Most of the oracle model's 1 s gain comes from knowing the hands'
future; with causal inputs the twin's dynamics add at most 0.5 mm over persistence, and extrapolating the gloves
makes it worse. The twin is not a useful causal forecaster at these horizons; the error is the static gap.

**P0 checks (CPU, 25 Nov ~17:10).**
`paper perturb run` (`results/paper/perturb/`; grid fixed in the script before running; the baseline reproduces
`stats/` exactly): over 29 perturbations (obstacle ±1–2 cm in x and y, prism top ±1–2 cm, footprint ±1 cm, capsule
radius ±1 cm, depth z ±1–2 cm, M2 threshold 1/5/10 points, persistence 2/3 frames, time offset ±0.1/0.25 s) the
direction always holds, frames inside p ≤ 0.0005 and clearance p5 p ≤ 0.0008, Hodges–Lehmann 19.1–21.9 cm. The
run-level binary endpoint is fragile: prism top +1 or +2 cm (equivalently depth −1 or −2 cm) gives 6/9 vs 9/9
(Fisher p = 0.21), threshold 1 point 7/9 (p = 0.47); top −2 cm or depth +2 cm or threshold 10 gives 3/9 (p = 0.009).
Time offsets move 1–2 window frames and change nothing. Lead with exposure (frames) and clearance, not "4 of 9 runs".
`paper support run` (`results/paper/support/`; 47 runs, every 2nd window frame, ≤ 256 points; exact triangle distance
checked against brute force, `selftest`): the 0.15 m gate drops a median 11 % of the sheet points (4–42 %), 17 % on
Blue's wrist camera and 5 % on the overhead; those points are far (ungated p95 382 vs 146 mm by camera), whether
segmentation leakage or sheet outside the twin is not established. Run medians: gated M3 −20.9 mm, ungated triangle
−26.1 mm; robust RMS 31.2 → 33.7 mm (+3.3, range +1.8 to +6.2 per run); p95 |r| 97 → 304 mm. Nearest-particle
approximation on gated points −0.3 mm (p95 1.4 mm). Gap vs residual: r = 0.85 (gated), 0.82 (ungated vertex), 0.83
(ungated triangle). Gate retention by replay hypothesis (A4): equal across D/F/R in every E5 case (within 0.004);
across days the nominal model keeps fewer points (E3 0.89 vs 0.93, 20 Nov 0.78 vs 0.92), so the gate favours the
nominal model and the −36 / −52 mm calibration gain is conservative. Re-scoring the replays themselves on common
points needs replays that keep their states (GPU, not done).

### 2026-11-25 (evening): operator decisions, guard-off and contact rows

**Guard-off runs (operator).** In every guard-off run the stretch limit was violated and a Blue-side grip was lost;
the run was stopped within 5–10 s of the loss; the time is not located (reported qualitatively). Logs agree: the last
robot–robot exceedance came 8 / 10 / 3 s before the deadman release (69.0 / 68.2 / 79.0 s after the first press), and
18 of the 19 exceedances include Blue's corner (01 or 03; one 13). So the exceedances from 7 / 10 / 17 s are
stretch-limit violations with the grasp held, not slip onsets; the afternoon reading (first candidate = latest
onset; guard-off contact all after the slip) is withdrawn, and most guard-off depth-in-box frames came before the
loss. No script output changes (the headline A6 rows use whole runs; only the pre/post-candidate M2 split used the
first exceedance). Review rows `seed_slip_*` and the three coverage rows filled as `operator_assessed`.

**Contact rows from the workspace walls (`paper walls run`, operator's rule).** At the M2 frames of the 29 CBF-on
contact episodes: wall blocked the CBF's correction (M10c ≥ 0.5) in 21 (321 of 478 frames); guard-limited 2 (81);
at a wall without blocking 2 (11); robots clear of the walls with hands above the 0.15 m/s cap 3 (63); unresolved 1
(live_222651 ep 2, 2 frames, hands 12.5 cm/s, twin 4.6 cm too far out). Of the four episodes without a competing
limit in A2, only live_005849 ep 0 had robots at a wall (both at their inner x faces; blocking 25 %). Twin minus
real clearance at the contact frames: median 11.7 cm (4.0–39.5), positive in 29, above the 9.5 cm margin in 20
(reproduces A2 step 6's 11.6). `paper walls apply` filled the 29 `seed_contact_*` rows; evidence for "unavoidable"
stays `log_consistent` (a blocked correction does not exclude another motion).

**A1 (operator).** Contact is reported from depth only (M2, depth inside the obstacle prism); the provisional visual
labels and their accuracy figures are dropped.

**Coverage from the logs (`paper coverage run`, user: "we know when anything was triggered").** 51 closed-loop runs
(4 excluded, flagged), 15 718 intervals over 22 signals (`coverage/intervals.csv`, times from the first deadman press,
twin time; deadman at the send time t + delay). Time per condition, one per update by precedence (deadman released >
commands disabled > input degraded > competing limits > CBF relaxed > authority limited > guard acting > CBF acting >
nominal), share of the commanded window, kept runs: E3 CBF on 6.5 / 18.4 / 3.9 / 50.0 / 1.7 / 12.2 / 7.2 % (input,
competing, relaxed, authority, guard, CBF, nominal), depth in box 17.8 s of which 12.4 s competing; E4 guard on
competing 35.7 % (16.9 of 21.1 s depth in box); E4 guard off 21.3 % (5.3 of 6.7 s); E5 23.5 %; E3 CBF off authority
85.4 % (wall or command above the cap; with the CBF off "above the cap" is the nominal command). Span over rest + 3 cm
for ≥ 0.5 s inside the commanded window: only the three guard-off runs and the excluded live_161421, as A6; outside
it (deadman released, the person handling the sheet) in most runs. `paper coverage apply` filled 48 coverage rows
(log_derived; the three guard-off rows stay operator-reviewed). Not covered: 13 warm-ups, 7 runs of 20 Nov, 2 other,
17 development recordings (outside the catalogue).

**Configuration against the lab records (`paper config run`, user: "check the hardware experiment log files").** 66
runs of 21-22 Nov, 0 mismatches: CBF and guard agree between the catalogue, condition.txt, the run's twin.yaml
(`controller: none`, `stretch_guard.enabled`, the "# Run condition" header) and the runtime log (guard disabled in 0 %
of every guard-on run's window, enabled in 0 % of every guard-off run's; the CBF never changed the command in a CBF-off
run); every E5 run's stretch, bending and hand grip z equal the values the lab log records for its group (lines 438,
479, 484, 489, 498), and its before/after phase matches the time order against its warm-up; the lab log files every
E3/E4 run under the catalogue's condition (its run lists wrap over lines). The guard reported "missing grips" (no
hand position, command zero) in up to 12 % of a run's window (median 0.7 %); now a coverage signal.
**Intent is not in the written records.** The lab log says only "E4 e4_box_1 ...: GUARD=off live_185038, 191632,
192103; guard on live_185508, 190001" and "E4 is 4 runs" (user decision). The readiness doc's plan (claude.ai artifact
FqjyiepcbGE5Mr3xgqeQz6, "E4 Stretch guard on vs off with an obstacle") planned 10 + 10 interleaved runs plus 5 guard-on
runs "held less slack", measuring force and grip-pair extension, and said "Guard off can pull the sheet taut: the
person lets go if it tightens, and the deadman stops the arms". The deliberate over-pull until a grip is lost is the
operator's account of 25 Nov only.

**Coverage extended (user: "do it"; "it also blocked the guard sometimes").** `paper coverage run` now covers all 73
catalogued recordings (E3/E4/E5, 20 Nov, warm-ups, shadow; 19 693 intervals, none failed), with three more signals:
the wall blocking the guard's own correction (the guard caps the CBF output, corrects it and caps again, so its
correction is final − cap(cbf_out); counted while the guard acted), the guard reporting "missing grips" (command
zero; in input_degraded), and each input camera silent for > 1 s. Wall blocked the guard in 0–5 % of the commanded
window by configuration (E4 guard on 5.4 %), but at the contact frames of live_190001 episode 2 (73 frames) in 55 %
(`walls/contact_walls.csv` column `wall_block_guard`). Silver's wrist camera was not an input on 21–22 Nov (fusion
and estimator read Blue's wrist and the overhead; its gloves/observations are absent from the bags), so it is never
"down". Input cameras down inside the commanded window: live_220422 Blue 41 % (lab log 22:04–22:05), live_003324
Blue 28.5 % (lab log 00:35), live_181141 Blue 25 % (not in the lab log). `paper coverage apply` filled all 90 coverage
rows: 73 from the signals (the three operator-reviewed guard-off rows keep their values; only their blank/unknown
fields were filled), 17 run-level rows for the development recordings outside the catalogue. Closed-loop condition
shares unchanged.

### 2026-11-26 (00:00-00:45): live_202451 kept, everything re-run, forms resolved

**live_202451 kept** (catalogue 8add966). Its 25 Nov exclusion ("a grip measurement missing 96 % of the time") was
review.txt's share of the twin's *enabled* time, which ran 29 min after the deadman release (auto_start.log
20:26-20:55); in its 63 s of motion the grips were present (input degraded 5 %), and the lab log lists it as a kept D1
run. Rule: judge input loss on the commanded window, never on enabled time. Kept closed-loop runs 48 (39 CBF on, E5 25).

**Re-run.** CPU (da85b88): a2 tables/episodes/speed/timeline, a3 series/drift/gap/conformal (conformal was also stale:
a3_drift.py changed 20 s after its 25 Nov run), a6, a8 timing, support, config, coverage, walls. GPU (the simulation
session's GPU free by message): a4 replay, a7 replay, a3 refit for live_202451; a8 prediction in deadman windows (this
also filled runs whose `prediction_eval_cmd.json` was missing) and the whole-recording variant with `--force` (its
per-run files were from 25 Nov 07:59, before the future-grip leak fix). An MPS restart was needed after the
simulation's run ("Failed to acquire primary context"). `a4 report` and `a7 report` read the per-step provenance file
as a run (KeyError 'run'): they now skip every `provenance*` file.
Changes: strict lost-clearance classes 223/38/26/15/6/1 of 309 (was 216/37/26/15/6/1 of 301); contact episodes still
29 (25/2/2), walls groups unchanged; gap vs residual r = 0.84 (0.73-0.93), n = 48; drift episodes 36 of 48; E5 runs
fully covered by the empirical offset 11/25; refit: 19 of 48 runs with a still hold, 11.7 -> 8.7 mm, run error
-0.15 mm (p = 0.09); A4 pooled F - D -0.10 mm (16 of 25, p = 0.75); D1 still not eligible (D worse than R in 1 of 6);
D5 unchanged (6/6, 59 % / 98 % removed); A7 corrected - free -1.2 mm, 46 of 48 (33.2 -> 31.0 mm; without
live_202451 the old 33.3 -> 31.4 returns exactly); frame p95 15.4 ms (10.9-18.1). No new contact or slip in live_202451.
A8, now all on the leak-fixed code: whole recording 1 s 32.3 vs 35.0 mm holding still (42 of 47, p = 3e-7), 0.33 s
-0.2 mm, 0.1 s none, live 0.5 mm better; deadman windows oracle 1 s -2.7 mm (37 of 40), causal held grips -0.1 / -0.5 /
-0.45 mm at 0.1 / 0.33 / 1 s (38 of 40 at 1 s), constant velocity +0.95 mm (5 of 40 better). Conclusion unchanged: no
useful causal forecast beyond persistence.

**Forms resolved** (`paper review resolve`): exclusion ledger from the lab log and protocol §6 with each record's
commanded exposure (161421 excluded, in the sensitivity set; 162228 restarted; 183749 no motion; 221008 incomplete;
133341 shadow; 20 Nov 113618 7 s; 202451 included); calibration cases (D1 not eligible, D5 eligible, D3 and combined
robustness cases); run inventory (66 included, 17 development recordings outside the paper's scope). Status: every
row of every form is reviewed or log-derived.

### 2026-11-26: claims checked against the outputs; two steps scripted

Every number in the plan's §1, §5.0, §6 and §7 was compared with the output files; the corrections are listed at the
top of `docs/fabric-ral-paper-plan.md` ("Check of 26 November"). Two checks that the plan needed were made into
steps (CPU):

- `paper a3 trend` (`a3/trend.json`): run-median M3 against minutes since the fit the twin used, for runs whose cell is
  the fit itself (E5 before-runs left out: their cell was distorted on purpose). Spearman, 100 000 permutations.
  Pooled over the 23 E3/E4 runs on the E1 fit −0.52 (p = 0.013), but stratified by block (box_1, box_2, E4; minutes
  permuted within blocks) −0.20 (p = 0.38): the pooled trend is the later blocks sitting lower than box_1's first
  runs. Box_1 alone −0.66 (p = 0.044, one of seven blocks), box_2 +0.12, E4 +0.20; E5 after-runs stratified by fit
  −0.12 (p = 0.76). The 8 runs within 10 min of their fit: 0 to −28 mm. Growth of the error with the fit's age is
  not established; fit age, obstacle and run order coincide in this session.
- `paper a8 deadline` (`a8/deadline.csv`, `deadline.json`): per-frame compute times are not logged (the status log
  keeps a rolling p95 of the last 600 frames every 0.5 s). Lateness of each recorded twin state (recorder receive −
  stamp − delay) in the commanded window: p50 13.5 ms, p99 40 ms, max 110–173 ms per run; a whole frame or more
  behind schedule (> 33.3 ms) in 1.2 % of 60 303 states (0.2–2.3 % per run). The rolling p95 exceeded 16.7 ms at
  some time in 20 of 48 runs (for most of the window in 7, mostly E5 D3/D5/combined). One stall: live_164006 skipped
  57 frames. The share over one frame (16.7 ms) is not a miss measure: on schedule the lateness already spans one
  frame plus compute, and several runs sit at 17–19 ms throughout.

### Open items (next session)

- Confirm (or overrule) the log-derived decisions: the 17 development recordings outside scope, the exclusion ledger.
- Coverage limits: a fused hand coasting on stale camera data is not detected (source stamps not cached).
- Results of the queued GPU re-runs (A8 causal prediction; A5 starttest); then the plan's §5.0 rows.
- Not yet scripted (audit P1): one-factor split of the across-days gain; replays that keep states for common-support
  scoring of A4/A7; held-out warning test of the residual monitor; what the gate-rejected points
  on Blue's wrist camera are (overlay a few frames).

### 2026-12-06: hardware session 2 preparation (docs/fabric_hardware2_prep.md)

Outputs in `results/paper/hw2/`. Read only; nothing in the paper analyses above changed.

- `mismatch_hw2.py` (`paper mismatch`): twin vs estimate per region over 48 runs. Corners agree (p50 0.25 mm); edge
  band 5.4 cm and interior 6.0 cm p50, with the estimate 3.3 cm below the twin in the interior; EnKF σ does not rank
  the error (r 0.15–0.23); `degraded` 100 % (the estimator's latency rule, removed 6 Dec).
- `force_hw2.py` (`paper force`): twin model pull (CBF debug `tension`) vs measured wrist-force change since arming,
  both robots. Spearman ~0 unfiltered and with a 1 s mean. The November carries never loaded the grips above about
  1 N; motion vibration is 5 N p50 unfiltered. Not a test of the force claim; that needs the pull staircase.
- `pull_identify.py` (`paper pull <run> [--replay]`): force-based stretch identification from a pull-staircase run.
  Synthetic check recovers ×3 (replay; first-order ×2.45).
- `nudge_hw2.py` (`paper nudge replay|report`): free / legacy / gated / gated_k25 nudging replays of 48 runs, per
  region, plus edge kinking and strain.
  - Interior RMS vs free (paired median): legacy −2.3 mm, gated_k25 −0.5 mm, gated −0.2 mm; all p < 0.002.
  - Legacy raises edge strain p95 (35/48 runs, p 0.03).
  - The gated variants do not raise edge strain; gated_k25 slightly reduces edge kinking (p 0.009).
  - The cell keeps `gated`; hardware block G2 decides gated vs gated_k25.

### 2026-12-11: hardware session 2 moment review

Outputs in `results/paper/hw2_timeline/` (`REPORT.md`). 44 recordings, 108 196 CBF updates, 1149 incidents, 51.4 min
of carries. User decisions (11 Dec): keep live_105834/111152, the unlogged sheet-A runs (143041, 171523, 183235,
200456 + warm-up 195153) and the sheet-B failures (005409, 100703); exclude every deleted recording, the FT=on design
and short or aborted runs; load is the world-frame wrist force minus its median over the 0.7 s after each press,
against 3.5/7 N on both sheets.

- Contact: CBF off 1032 depth-in-box frames in 3 of 3 runs; CBF on 17 frames in 2 of 30, both while strain rows were
  infeasible (relaxed hard, twin clearance below 0).
- The twin's clearance tracks depth (Spearman 0.66–0.91); its grip force does not track the measured load (≤ 0.25).
  133 of 171 load incidents in sheet-A force-row runs had the twin under the limit.
- Load over the limit: force rows 6.0–6.6 %, distance guard 9.4 % (8 Dec) and 22 % (7 Dec, up to 22 N), strain rows
  9–15 %, CBF off 4.1 %. Trajectories differ between runs.
- Sheet B tore at ~20–24 N on both wrists with spans 9 cm inside the sheet's size (the guard did not act); the nominal
  B twin gave forces of 100–7000 N.
- Distorted cell (stretch ×0.1, bend ×10): the warm-up fit closed ~85 % of the log distance for both.

