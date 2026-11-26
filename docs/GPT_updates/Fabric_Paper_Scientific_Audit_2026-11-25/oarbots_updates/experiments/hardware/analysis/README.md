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
| `provenance.py` | `provenance.json` writer |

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

### Open items (next session)

- A1 second (human) labeller on `results/paper/a1/labels.csv`.
- R1–R7 simulation re-runs (not started).


## Independent scientific audit - 25 November 2026

Read `docs/fabric-paper-audit-claims-2026-11-25.md` and `docs/fabric-paper-audit-protocol-2026-11-25.md`. Historical outputs require regeneration after the attached code corrections. A6 retained stale M7 values in all 47 rows; the disabled-guard value becomes zero. The A2 aggregate previously summarized primary, while the paper quoted primary_strict. E5 has four fitted cases and 24 replay trajectories. Future-grip prediction is conditional replay. The frame quantile is empirical, not a conformal guarantee.

Operator-context revision: follow `docs/moment_review_protocol.md`. Review all recorded time, including intentional guard-off slip, post-slip intervals, human-imposed infeasibility, workspace/span/speed restrictions and tracking state. Use D1/D5 as candidate directional material-calibration cases after pre-fit checks; D3/combined are separate robustness cases. No shear identification claim. Do not reassign old counts before the review.
