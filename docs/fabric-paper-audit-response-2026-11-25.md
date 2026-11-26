# Response to the scientific audit of 25 November (Revision 2)

**25 November 2026.** Audit package: `docs/GPT_updates/Fabric_Paper_Scientific_Audit_2026-11-25/` (report also at
`docs/REPORT_required_updates_and_GPT_62sol_findings.md`). Every point below was checked against the code, the outputs
and, where possible, recomputed. Scripts and numbers: `experiments/hardware/analysis/README.md`, log of 25 Nov
(afternoon).

## Conclusions

1. **Most measurement and statistics corrections are right, and are applied.** Three code findings were confirmed
   (A2 summarised the wrong class column; A6 kept the old guard metric; prediction used future grips). Two more
   errors turned up while applying them: the Hodges–Lehmann interval was one order statistic too narrow, and the
   prediction rollout also took the grip targets from a future sample.
2. **The patch was not applied as written.** Its code was applied and then corrected. Its document hunks would have
   deleted the episode-classification rules (§7) and the statistics rules (§10) of the procedure, and the evidence,
   claims and do-not-claim tables of the plan, and pasted the same text twice. The content was merged by hand.
3. **The operator's account of the guard-off runs is supported by the logs.** All 19 span exceedances are in the
   three guard-off runs, none in the other 45 (44 before live_202451 was kept). *Evening update:* the operator places the Blue-side grip loss near the
   end of each run (stopped within 5–10 s; the last exceedance came 3–10 s before the deadman release), so the
   earlier exceedances are stretch-limit violations with the grasp held, and most guard-off contact came before the
   loss.
4. **The operator's account of CBF-on contact is half of the mechanism.** 25 of 29 contact episodes show the CBF
   relaxing while the guard or a wall limited it (log-consistent with an unavoidable pull). *Evening update*
   (`paper walls`): at the contact frames the workspace wall blocked the CBF's correction in 21 of 29. In all 29 the
   twin also put the sheet farther from the box than it was (4–39 cm, median 11.7, more than the margin in 20). Twin
   error cannot be assigned away; it stays a concurrent label.
5. **Directional calibration holds for bending only, and on held-out motion rather than the fit's objective.** D5
   (bending ×30) was visible before the fit and corrected on the held-out runs; from the live twin's state the fit
   objective no longer finds it, so identification depends on the start state. The repeatable stretch value
   (×0.034–0.041) is also a property of the sag start: from the twin start the hold bounds stretch only to about a
   decade.
   D1 (stretch ×0.8) was not visible to the fit or on the runs, so the hardware holds no eligible stretch test. The
   large stretch effect on hardware goes the other way: from a too-stiff nominal twin to ×0.036, bundled with the
   grip model and self-contact.
6. **The framing is adopted** (system plus operating-envelope evaluation), with contribution 3 narrowed and the title
   changed from "material calibration" to "twin calibration".

## Audit findings, point by point

| # | Audit point | Verdict | Evidence (25 Nov) | Action |
| --- | --- | --- | --- | --- |
| 1 | Whole-run contact counts are not CBF failure rates | Agree | – | Plan §1, §7; procedure header |
| 2 | 4/9 vs 9/9 is Fisher p = 0.029, not "p < 0.001" | Agree | Plan §6.1 row was wrong | Fixed; listed in §6.3 |
| 3 | Use a tie-aware permutation (5 of 9 CBF-on frame counts are zero) | Agree; little change | Frames p 0.0001 → 0.00008; clearance 0.0008 → 0.00078; stratified by obstacle 0.0003 / 0.0001 | `stats_primary.py` |
| 4 | Replace the Hodges–Lehmann interval by a percentile bootstrap | **Disagree** | With n = 9 per group the bootstrap is the weaker interval. The Moses interval is exact for continuous data (clearance); it is labelled approximate for the tied counts. While checking it, an off-by-one was found: simulated coverage 94.9 % → 96.0 % after the fix | Moses kept, fixed: +20.9 cm (12.1–33.6); difference of medians +14.2 cm added |
| 5 | Inclusion sensitivity | Agree | live_161421 added: 4/10 vs 9/9, p = 0.011 | In `stats/` |
| 6 | M1 is observed capsule clearance; M2 is not a strict lower bound | Agree | A1's own labels contain one flagged frame without contact | Renamed in the procedure |
| 7 | A1 labels are provisional; case-control sample gives no population accuracy | Agree | – | Keys renamed in `a1/summary.json`; human labels open |
| 8 | `class_summary.csv` used `primary` (229) while the text quoted `primary_strict` (216) | **Confirmed** | 229/11/13/45/2/1 vs 216/37/26/15/6/1 | Both columns, strict first; publication names |
| 9 | "No solution" does not prove infeasibility | Agree | The CBF log keeps no rows: no re-solve possible | Evidence level `log_consistent` |
| 10 | A6 kept the old M7 in all 47 rows | **Confirmed** | Guard-off "guard active" 28 % → 0 %; "both" 24.7 % → 11.6 % | A6 re-run |
| 11 | Compare layers within E4, not E4 against 35 pooled runs | Agree, and it changes the picture | Guard on vs off: 91.5 vs 17 depth-in-box frames, p5 −7.7 vs −0.9 cm; the pooled "both" looked contact-free | `a6/layers.csv` both comparisons |
| 12 | The 11.7 cm margin is an empirical offset, not split conformal | Agree | Whole runs covered: box_2 1/8, E4 0/5, E5 10/24 (11/25 with live_202451, 26 Nov); run-level 95 % bound needs ≥ 19 runs (10 available) | `a3/conformal.json` |
| 13 | Cross-camera check of the gap–residual relation | Reproduced | r = 0.82 / 0.84 (E3 0.88 / 0.93) | `a3/gap_cross_camera.csv`; not a warning test |
| 14 | A8 prediction used future grips over whole recordings | **Confirmed**, plus one more leak | The grip targets were set from the first future sample | Fixed; causal runs queued (GPU) |
| 15 | Corrected replay does not reproduce the live twin (8.5 mm) | Agree | – | A7 reported as conditional replay |
| 16 | Across-days gain is a bundle | Agree | Grip model, stretch, self-contact changed together | Factor split open |
| 17 | E5 is four fits, not 24 | Agree | – | A4 `directional` reports per fit |
| 18 | Local sensitivity is not identifiability | Agree | – | Profile with several starts open |
| 19 | Spans are not strain or force | Agree | Spans do suffice for slip geometry (row R1 below) | Procedure A6 limits |
| 20 | No guarantee, even on the twin | Agree | Linearised coarse prediction; guard, cap and wall change the output | Plan "do not claim" |
| 21 | 60 Hz is not certified | Agree | Frame p95 15.5 ms (10.9–18.1); 15.4 ms over the 48 runs (26 Nov) | Deadline-miss share open |
| 22 | Missing literature | Agree | All five additions exist (searched 25 Nov). Aksoy & Wen 2025 ran a PBD-based CBF on real deformable objects, so "first real hardware" is out | Plan §3, §13.10 |
| 23 | Speed descriptors use future samples; no safe speed | Agree | – | Procedure A2 |
| 24 | Provenance per step with source hashes | Agree | – | `provenance.py` |
| 25 | Deadman exposure vs non-zero-command denominator | Minor | The audit's own table differs by < 0.1 % | Not changed |
| 26 | Advice for the simulation re-runs (prioritise R3 and R7) | Partly superseded | You chose the clean bench and dropped R7. Still relevant: completion and progress beside clearance, R6 as a trade-off, and R2 lacking the directional cases | Procedure §9 note |

## Revision 2 (the operator's account)

| # | Point | Verdict | Evidence |
| --- | --- | --- | --- |
| R1 | Guard-off runs deliberately over-pulled until a corner slipped | **Supported by the logs** | The robot–robot edge (01, TF only) was measured 3.8–11.8 cm longer than the sheet, 19 times for 0.6–5 s, in all three guard-off runs, first at 7, 10 and 17 s; zero in the 44 other runs (45 with live_202451). *Evening (operator):* a Blue-side grip was lost in every run and the run stopped within 5–10 s; the last exceedance came 3–10 s before the deadman release. The earlier exceedances are stretch-limit violations with the grasp held, not slip onsets (the afternoon "latest possible onset" is withdrawn). Reported qualitatively; no video review |
| R2 | CBF-on contacts came from pulls the robots could not counter, or from competing limits | **Partly supported; twin error is concurrent** | 25 of 29 contact episodes: relaxation while the guard opposed or a wall clipped (log-consistent). E4 guard on: 14 such episodes, 47 % of commanded time, 6 with contact. But at the contact frames the twin saw 6.0 cm (−0.3 to 11.8) and the sheet was 11.6 cm (4–39) further in, more than the 9.5 cm margin at the median. Feasibility judged in the twin does not transfer when the twin is off by more than the margin. The 24 Nov "do not claim that no-solution contacts are perception failures" is withdrawn |
| R3 | Calibration should be judged directionally; D1 and D5 are the primary cases | **D5 yes, D1 no** | Rule fixed before looking at the fit: D must score worse than R in every paired run. D5: 6/6; fit removed 59 % of the RMS and 98 % of the p95 mismatch; bias −1.1 (R), +3.5 (D), −6.7 mm (F, overshoot). D1: 1/5. On D1's own still hold the reference costs 37.0 mm against 35.8 at the distorted start, so the "28 % stretch recovery" is one line-search step. D3 got worse; combined improved 24 % and moved bending the wrong way |
| R4 | A nearly inextensible reference; a stiff stretch plateau is a control | **Needs correction** | The reference stretch (×0.041 of nominal) is an effective value that compensates the solver. On 20 Nov the stiff nominal left the twin 50–84 mm high: on hardware the stiff side was the informative one. The twin-start refits (16:49) settle the rest: from the live twin's state the still hold bounds stretch only to about a decade (and excludes the nominal); the repeatable ×0.034–0.041 is a property of the sag start. The stretch value is supported by held-out motion (the across-days replay), not by the fit's precision |
| R5 | "Increase bending" means lower bending stiffness | Agree | D5 raised the coefficient ×30 and the twin sat 5.6 mm higher (less sag), as the convention predicts. D1's and D5's bending fits both end near ×0.55 of the strip value, from starts ×1 and ×30. Measured against the strip value D5 overshoots; measured against those two fits it converges |
| R6 | Shear outside scope | Agree | Consistent with the 21 Nov decision |
| R7 | Review all 90 data folders | Agree | The 17 outside the catalogue are 18–20 Nov development recordings, seeded as outside scope pending confirmation |
| R8 | Framing: system plus operating envelope | Adopted, narrowed | See the plan §7. "Twin calibration" in the title; contribution 3 claims bending and the across-days bundle, not stretch recovery |

## What was changed

- **Code** (`experiments/hardware/analysis/`, `scripts/hw/prediction_eval.py`): see the analysis README log.
  `fabric_run.sh` was not touched (the Isaac queue uses it); `paper review` and the new steps dispatch by file name.
- **Documents:** [plan](fabric-ral-paper-plan.md) §1, §3, §5.0, §6, §7, §9, §10, §12, §13.10; [procedure](fabric-analysis-procedure.md)
  header, ground rule 3, §5, §6, §7, §8, §9, §10, §11, §12; new [moment-review protocol](fabric-moment-review-protocol.md);
  historical notices on the simulation, research, progress and learning reports. The audit's separate "claims" and
  "protocol" documents were folded into the plan and the procedure instead of adding two more override documents.
- **Review forms:** `experiments/hardware/review/`, seeded from the logs (`log_seed` marks every pre-filled value).

## Re-run

| Step | Status |
| --- | --- |
| `paper stats`, `a1 score`, `a2 episodes`, `a3 conformal`, `a3 gap`, `a4 directional`, `a6 run`, `review seed` | Done (CPU) |
| `a8 prediction` in deadman windows | Recorded grips done (ran 14:41–14:58, overlapping the simulation session's R6, which it has withdrawn): at 1 s the model beats holding still by 2.8 mm (34 of 37 runs), twice the whole-recording figure. Causal (17:42–18:07): held grips beat persistence by ≤ 0.5 mm (0.4 mm at 1 s, 37 of 39); constant-velocity grips are 0.9 mm worse at 1 s. The 1 s gain needs the future grips; no useful causal forecast. *26 Nov, with live_202451 and the runs whose window files were missing:* oracle −2.7 mm (37 of 40), held grips −0.45 mm (38 of 40), constant velocity +0.95 mm; the whole-recording variant re-run on the leak-fixed code: 1 s 32.3 vs 35.0 mm (42 of 47) |
| `a5 refit-twinstart` and `a5 starttest` (is the hardware stretch fit biased soft?) | **Done (16:49).** From the live twin's state the still hold leaves stretch flat within 1 mm over about a decade in every fit (e.g. E1 155730: −0.7 to +0.2 decades); the narrow ×0.034–0.041 values come from the sag start. Every range still excludes the nominal stretch (+1.4 decades). Bending from the twin start is not identified consistently (D5: upper bound only near its ×30 start). warmup_1_1_135705's twin had run only 36 s (unsettled) |

## Still open (not done today)

| Priority | Work | Who |
| --- | --- | --- |
| P0 | ~~Moment review~~ **Done 25-26 Nov:** contact intervals from the walls (`paper walls`), guard-off runs (operator: Blue side, not located), coverage of every recording from the logs (`paper coverage`), configuration against the lab records (`paper config`, 0 mismatches), exclusions and calibration cases (`paper review resolve`); live_202451 kept (its exclusion counted idle time) and the analyses re-run | – |
| P0 | ~~Independent contact labels, or report the depth proxy only~~ **Decided:** depth only | – |
| P0 | ~~Perturb prism/capsule registration, prism top, time offset and the M2 count threshold~~ **Done** (`paper perturb`): frames and clearance robust in all 29 perturbations; the run-level count is not (6/9 vs 9/9 at prism top +1 cm) | – |
| P0 | ~~Ungated residuals on common depth points~~ **Done for the live twin** (`paper support`): the gate drops 11 % of points, robust RMS +3.3 mm without it, gap correlation unchanged (0.83); E5 hypotheses gated equally, the nominal favoured across days. Replay comparisons need replays that keep states | GPU |
| P1 | One-factor split of the across-days calibration gain (grip model, stretch, self-contact) | GPU replays to script |
| P1 | Joint hand-height/stretch profile with several starts (D3) | GPU |
| P1 | Held-out warning test of the residual monitor (lead time, misses, false alarms); ~~deadline-miss share~~ done 26 Nov (`paper a8 deadline`) | CPU |
| – | Submission on 1 December | Decide after the P0 items, as the audit advises |
