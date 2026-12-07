# Paper figures

Figures for Sections III–V of `paper_claude/v4`, all at IEEE text width (7.16 in): vector PDF plus 400 dpi PNG in
[figures/](figures/), the numbers behind every figure in [data/](data/), suggested captions in [captions.tex](captions.tex),
code in [src/](src/). `./run.sh plots` redraws everything; `./run.sh` lists the other steps. Caches and renders are on the
external drive (`figures_work/`).

Every result pools all recordings of a kind at the level of single points, frames or updates. Frames within a carry are
not independent, so pooled rates in `data/` carry intervals from resampling whole carries (cluster bootstrap).

| Figure | Question it answers | Data pooled |
| --- | --- | --- |
| `system_A/B/C` | What is the system? (C is Fig. 1 of v4, made there by `make_system_figure.py`) | One recorded instant (21 Nov live_162658, 20.68 s), the predictor re-run on it, and the author's setup photo and RViz view |
| `fig2_runtime` | Is it fast enough? | 88 952 filter updates with per-stage times, 14 946 twin status records, observer updates of ten carries timed offline, 0.6 s of recorded message times |
| `fig3_safety` | Do the force, strain and clearance limits hold? | New: 75 randomised full-state cases × 3 controllers (67 500 frames) |
| `fig4_barriers` | When do the CBF filter and the separation safeguard act, and what do they keep? | 44 315 filter-on updates; 280 727 + 15 010 grasp-pair samples |
| `fig5_avoidance` | Does obstacle avoidance work on the real sheet? | 4.54 M depth points, 17 733 frames (nine carries off, nine on); all 39 filter-on carries dashed |
| `fig6_identification` | Do parameter identification and the grasp fit work? | 24 wrong starts in simulation (16 488 held-out frames per line), 24 hardware carries (1.2 M points per model), 8 grasp fits |
| `fig7_nudging` | Do the visual correction forces work? | 48 carries replayed with and without (8.0 M points, 36 400 frames), withheld camera (21 carries), 9 simulated carries |

## Main numbers

| | Without / before | With / after |
| --- | --- | --- |
| Filter compute, p50 / p95 / max | – | 4.4 / 5.9 / 10.3 ms of a 66.7 ms period (n = 88 952) |
| Observer update, p50 / p95 | – | 37.2 / 46.2 ms of a 100 ms period (n = 2 322, ten carries) |
| Twin step, 10 s median / 95th percentile | – | 4.7 / 15.1 ms of a 16.7 ms frame (medians over 14 946 records) |
| Full-state simulation, cases over 20 N / over 2 % / below 5 cm (of 75) | nominal 50 / 50 / 40; clearance-only CBF 75 / 75 / 2 | 12 / 0 / 5 |
| same, worst force, extension, clearance | nominal 611 N, 33.8 %, −1.1 cm; clearance-only 607 N, 33.9 %, 4.7 cm | 22.5 N, 1.96 %, 4.84 cm |
| Grasp-pair samples past the rest length (hardware) | safeguard off 5.24 % (robot–robot pair 20.5 %, up to 11.7 cm) | on 0.08 % (0.25 %, up to 1.4 cm) |
| Depth frames in collision (hardware) | filter off 14.7 % (12.0–17.6) | on 1.8 % (0.2–4.0); all 39 filter-on carries 1.8 % (0.7–3.0) |
| Depth points inside the obstacle | 1.11 % | 0.08 % |
| Simulated twin error, held-out frames, median | wrong start 4.8 mm | identified 1.7 mm (true coefficients 0.5 mm); 24 of 24 cases lower |
| Hardware depth residual, median abs. | 20 Nov model 50 mm (signed −50) | calibrated 26 mm (signed −2) |
| Grasp-fit cost | – | lower in 8 of 8 fits, held-out motion 5 of 6 |
| Nudging, median abs. residual | 34.5 mm; withheld camera 33.5 mm | 30.5 mm; 30.5 mm; 79 % of 36 400 frames improve |

The filter's 12 force exceedances are brief and small (0.5 % of frames, at most 2.5 N over the limit), all but one in
approach + over-pull; its clearance shortfalls are at most 0.17 cm.

## Grasp-distance baseline (29 Nov, for paper_claude/v5)

`run.sh mc-baseline` runs the same 75 cases with the clearance rows plus a grasp-distance CBF (settings fixed in
`src/mc_fullstate.py` before the batch; 450 runs, all complete, in `figures_work/mc_baseline`). The analysis is
`paper_claude/v5/baseline_table.py`. Cases over a force, extension or shear limit: proposed 12 (force only), grasp distance
in the QP 5 / 0 / 15 / 29 for reserves 0 / 1 / 2 / 3.5 cm, second projection 0 / 29 for 0 / 3.5 cm (clearance 3.75 cm at
reserve 0). The two approaches are comparable. `figures_work/mc_repro` repeats case 000 of the first batch (same results).

## What to know before using them

- **Hardware avoidance (fig. 5) is in tension with the v4 text.** v4 says the setup precaution modified commands in every
  carry, so hardware is not used as a controlled comparison of avoidance. The figure pools all moments, precaution included.
  Counting only frames whose command the precaution did not clip, collisions are 9.9 % (filter off, 2 810 frames) and 2.5 %
  (on, 2 528 frames). That subset is not independent of earlier clipped commands. Either adapt the v4 sentence or use the
  figure as a description of what was observed.
- The desired clearance (9.5 cm) was not held on hardware: 18 % of filter-on frames are below it (27 % off), measured to the
  reference surface. Fig. 5d shows clearance to the obstacle itself.
- Fig. 4c is three deliberate over-pull carries; 4d is all 45 safeguard-on carries. The controlled comparison is the five
  over-pull carries (3 off, 2 on) in `experiments/hardware/results/paper/a6`.
- **Fig. 3 is a new simulation (28 Nov)** on the unchanged `capsule_cbf` code (fabric_sim 3b943b1), with ranges fixed before
  the batch. The published study used a clearance reference surface of radius scale 1.0; today's `config.json` has 2.0, so
  1.0 is pinned and the three published scenarios are reproduced first (nominal −2.22 vs −2.23 cm, filtered 5.00 vs 5.01 cm;
  `mc/*_check_*.npz`). A first batch at 2.0 and a smoke test that mostly missed the obstacle were discarded.
- Fig. 6a's minimum is not at the truth: the fit returns effective coefficients, as the paper says. Fig. 6d compares a
  bundle (grasp model, stretch, bending, self-contact), not identification alone; the small paired gains of the E5
  wrong-model tests, including the hand-offset case that got worse, are in `data/identification.json` (`hw_distortions`).
- Fig. 6f uses the archived fit costs. The combined-distortion fit (bending ×30) is unstable to replay: in two repeats the
  fitted-grasp simulation lost the sheet in a different window each time. Its archived costs (13.9 → 10.9 fitted,
  29.2 → 30.1 held out) are drawn, so its held-out rise is the one orange line.
- Fig. 7: this replay gives lower `J` in 48 of 48 carries; the archived A7 analysis gives 46 of 48 (same median change,
  −1.3 vs −1.2 mm; withheld camera 20 of 21 in both). Keep citing 46 of 48 in the text.
- Twin step times are rolling 10 s medians and 95th percentiles (per-frame times were not logged). The 95th percentile
  exceeds the 16.7 ms frame in part of the records; 1.2 % of twin states were a frame or more late (`a8/deadline.json`).
- The observer row of fig. 2 is measured offline with the GPU otherwise idle; live it shares the GPU, and capture to
  estimate takes 252 ms (p50).
