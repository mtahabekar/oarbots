# Hardware session 2 (7–9 Dec 2026): moment review

Script: `experiments/hardware/analysis/hw2_timeline.py` (`fabric_run.sh paper hw2 run|report|figure`). Method:
[docs/fabric-moment-review-protocol.md](../../../../../docs/fabric-moment-review-protocol.md), as for 21–22 Nov.
Written 11 Dec 2026. Every number below comes from the files in this folder.

## 1. What was analysed

All included recordings are read as **one long recording whose settings switch between runs**. Every CBF update
(15 Hz, 108 196 updates) is labelled with what was configured (sheet, fit, CBF, distance guard, force rows and
limits, strain rows, nudging, shape input, obstacle) and what was active at that moment (deadman, commands, input
loss, settling, CBF acting / relaxed soft / relaxed hard, which rows were violated, guard acting / limited), and with
what was measured then (real clearance from depth, depth inside the box, wrist load, raw grip spans, twin–depth
residual, hand speed). Incidents are built from the measured outcomes, and each carries the labels of
[start − 0.7 s, end]: what the twin saw, what the controller did and what limited it.

**Run set (user decisions, 11 Dec).** 44 recordings, 73.4 min with commands on and the deadman pressed:
37 carries (51.4 min), 6 warm-ups, 1 pull staircase.
- Added to the carries: live_143041 (force rows 3.5/7 N, not in the lab log's claim-2 list), live_171523 and
  live_183235 (strain rows, judged like 190133/190921), live_200456 with warm-up 195153 (distorted cell, then fit).
- Kept as adverse incidents in their own configurations: live_005409 (sheet B tore), live_100703 (force rows on the
  nominal B twin).
- Kept although the run check failed: the sheet-B twin-only runs live_105834 and live_111152. Glove gaps are
  accepted throughout.
- Excluded: every run whose recording was deleted (21 runs, including the FT=on and pre-settle-fix runs), the FT=on
  run live_125135 (withdrawn design), short or aborted runs (10), unsaved launches (13). List: `summary.json`.

**Measured load** (user decision, 11 Dec): calibrated wrist force rotated into the world frame by the bag TF, with a
trailing 0.5 s per-axis median (the node's `measured_pull_change`), **minus its median over the 0.7 s after the
deadman press** (arms still while the twin rebuilds; equal to the 2 s before the press within 0.1 N). This is how the
7 Dec slip force was measured, so it is compared with the same limits: Blue 3.5 N, Silver 7.0 N (half the slip),
on both sheets. The absolute force is kept in the tables. It reproduces the 8 Dec review: live_105548 absolute p95
4.11 / 3.79 N against 4.09 / 3.78 N. The twin force is the model's absolute grip force, the quantity its rows
limited.

## 2. Time accounting (share of the commanded window; one condition per update by precedence)

Precedence: input degraded > settling > relaxed hard > relaxed soft > guard limited > guard acting > CBF acting > nominal.

| Group (runs, min) | Input degraded | Settling | Relaxed hard | Relaxed soft | Guard | CBF acting | Nominal |
|---|---|---|---|---|---|---|---|
| A CBF + distance guard, 7 Dec G2 (9, 13.2) | 13.6 % | 0 | 0 | 21.2 % | 10.4 % | 35.7 % | 19.0 % |
| A CBF + distance guard, 8 Dec (7, 10.2) | 1.9 % | 1.2 % | 0 | 23.9 % | 4.6 % | 51.8 % | 16.6 % |
| A CBF + force rows 5.5/11.1 N + strain 2 % (4, 6.9) | 0.3 % | 0 | **99.7 %** | 0 | – | 0 | 0 |
| A CBF + force rows 3.5/7 N (4, 5.1) | 2.0 % | 2.6 % | 20.4 % | 13.1 % | – | 54.0 % | 7.9 % |
| A CBF + force rows 5.5/11 N (1, 1.2) | 4.7 % | 2.6 % | 2.6 % | 15.4 % | – | 52.3 % | 22.3 % |
| A CBF + force rows 3.5/7 N + strain 7 % (4, 5.6) | 5.0 % | 2.1 % | **92.1 %** | 0.3 % | – | 0.4 % | 0 |
| A guard only, CBF off (3, 3.6) | 2.4 % | 0 | – | – | 2.6 % | – | 95.0 % |
| A force rows 3.5/7 N, distorted+refit (1, 1.2) | 2.0 % | 2.5 % | 48.4 % | 7.9 % | – | 38.2 % | 0.9 % |
| B distance guard, tear (live_005409, 0.24) | 34.7 % | 38.8 % | 0 | 11.8 % | 1.4 % | 12.8 % | 0.5 % |
| B force rows, nominal twin (live_100703, 0.55) | 15.5 % | 18.8 % | 63.5 % | 0.2 % | – | 2.1 % | 0 |
| B twin only, distance guard (live_105834, 1.55) | 29.9 % | 2.0 % | 0 | 20.9 % | 4.4 % | 30.3 % | 12.5 % |
| B twin only, force rows (live_111152, 2.09) | 2.8 % | 1.4 % | 92.5 % | 0.4 % | – | 2.9 % | 0 |

The 7 Dec input loss is mostly the wrist-camera drops in the lab log: in 91 % of those updates a wrist camera was down (Blue 48 %, Silver 43 %); glove gaps make up the rest.

## 3. Incidents and how the system reacted

### 3.1 Obstacle clearance (claim 1), sheet A

| Group | Clearance below 9.5 cm | Depth inside the box | Real clearance p5 (run median) | Lowest real clearance |
|---|---|---|---|---|
| CBF off (3 runs) | 65.6 % of the time | **1032 frames, 3 of 3 runs** | −8.9 cm | −10.6 cm |
| CBF on, all configurations (30 runs) | 7.3–16.7 % | **17 frames, 2 of 30 runs** | 5.7–9.0 cm | −9.0 cm |

- With the CBF off, the sheet was in the margin 65.6 % of the time and inside the box in every run. With it on,
  depth entered the box in two incidents.
- **Both CBF-on contacts happened while strain rows were infeasible**: live_101532 at 80.8 s (10:16:54, the lab
  log's t+46 s; strain limit 2 %) and live_171523 at 19.6 s (strain limit 7 %). In both, the twin's own clearance
  fell below zero (−1.3 / −1.6 cm), the CBF was `relaxed_hard` on 100 % of the incident's updates, and the strain row
  was violated on every update (force rows on 91–100 %). The person moved at 17 / 24 cm/s (p95). These are
  clearance–strain conflicts. Neither was a twin miss.
- In runs without strain rows, every CBF-on incident in the margin stopped above the box. Readings
  (`readings.csv`):
  - distance-guard runs (7 and 8 Dec, 130 incidents): the twin's clearance stayed above the margin in 43 (33 %,
    twin error); the twin saw it and the hands were faster than the 15 cm/s robot cap in 39 (30 %); the CBF was
    relaxed with another limit active in 32 (25 %); relaxed with no other limit in 14 (11 %); settling in 2;
  - force rows 3.5/7 N: in 17 of 19 incidents the CBF was relaxed with another limit active.
- **The twin's clearance follows the real one**: Spearman 0.66–0.91 per group. The real sheet sat a median 0.1–1.6 cm
  closer to the box than the twin believed (3.5 cm with the CBF off).
- Most time lost inside the margin came while the clearance rows were relaxed (soft): 52.8 of 79.3 s in the 8 Dec
  distance runs, 56.5 of 107.5 s on 7 Dec. With strain rows, it came under hard relaxation (51.0 of 55.7 s with the 7 %
  limit, 42.9 of 43.5 s with the 2 % limit).

### 3.2 Wrist load (claim 2), sheet A

| Group | Load over 3.5/7 N | Blue p95 / max (N) | Silver p95 / max (N) | Twin over the limit |
|---|---|---|---|---|
| Distance guard, 7 Dec G2 | 22.2 % | 5.19 / **17.5** | 3.37 / **22.3** | 1.2 % |
| Distance guard, 8 Dec | 9.4 % | 4.02 / 7.45 | 2.80 / 5.10 | 1.7 % |
| Force rows 5.5/11.1 N + strain 2 % | 9.0 % | 3.83 / 7.93 | 2.93 / 5.85 | 4.1 % |
| Force rows 3.5/7 N | **6.6 %** | 3.33 / 7.54 | 3.54 / 6.08 | 0.4 % |
| Force rows 5.5/11 N | 6.0 % | 3.58 / 4.94 | 2.80 / 5.61 | 0.2 % |
| Force rows 3.5/7 N + strain 7 % | 15.2 % | 4.30 / 9.66 | 3.37 / 7.22 | 2.4 % |
| CBF off (guard only) | 4.1 % | 3.51 / 7.00 | 2.59 / 4.85 | 0.7 % |
| Force rows, distorted+refit | 6.6 % | 3.68 / 5.05 | 3.26 / 4.84 | 3.1 % |

p95 values are run medians, max values are group maxima; trajectories differ between runs.

- **The twin did not see the measured overloads.** Twin grip force against measured load: Spearman −0.05 to 0.25 in
  every group (the twin's clearance: 0.66–0.91). Of the 171 incidents over the limit in force-row runs on sheet A,
  133 had the twin's force under the limit the whole time ("twin under-predicted"). In the other 38 the twin saw
  it but the force rows were relaxed (infeasible with the other rows): 36 of them in strain-row runs. In none of them
  did the twin see the overload with the CBF feasible.
- Force rows without strain rows had the lowest load shares among CBF-on runs: 6.6 % at 3.5/7 N (4 runs) and 6.0 %
  at 5.5/11 N (1 run), against 9.4 % for the distance guard on 8 Dec (Blue p95 3.33 against 4.02 N). Because the twin
  did not see the load, this is not evidence of enforcement: the difference may come from the trajectories. The CBF-off
  runs were lower still (4.1 %).
- Adding strain rows (7 %) raised the load share to 15.2 %. The rows were relaxed hard 92 % of the time, so the
  commands were least-violation commands.
- The largest loads on sheet A were on 7 Dec, distance guard on, with the twin at about 2 N: Silver 22.3 N
  (live_213953, 58 s), Blue 17.5 N (live_213953, 24 s, hands at 81 cm/s, guard acting 55 %), Silver 14–15 N in
  220747 and 222036. They are above Silver's 13.9 N slip force; no slip was recorded on 7 Dec.

### 3.3 Grip spans (distance guard)

Raw spans beyond the sheet's size + 3 cm for at least 0.5 s (share of the window):
- force rows + strain 2 %: 2.0 %;
- force rows + strain 7 %: 0.3 %;
- distorted+refit: 2.8 %;
- live_100703 on sheet B (no guard): 22 %;
- live_005409 on sheet B (guard on): 10 %, all after the tear.

There were none in any guard-on run on sheet A, and none in the force-row runs at 3.5/7 N or 5.5/11 N without strain. The load
overloads in §3.2 happened with the spans shorter than the sheet: a span limit does not see them.

### 3.4 Sheet B

- **Tear, live_005409** (distance guard, SAM, 16 s). At 13 s both wrists jumped together to 19.7 N (Blue) and
  24.0 N (Silver), measured from the press (absolute 22.2 / 24.5 N). Before that the load never exceeded 5.3 N.
  - The grip spans were 9 cm shorter than the sheet at the peak. The guard was not acting in that second (10 % of
    the 0.7 s before), and the twin was settling after a re-placement.
  - Afterwards the spans grew to 8.6–12.6 cm beyond the sheet's size: the sheet no longer held them together. The
    guard then acted 40–50 % of the time.
  - The twin was re-placed 7 times in 17 s (settling 39 % of the window); the stiff nominal B twin reached
    650–690 N in settling at 6–7 s. Hand speed p95 0.8 m/s, peaks 1.3 m/s.
  - This is B's only failure datum: about 20–24 N at both wrists.
- **Force rows on the nominal B twin, live_100703.** The twin's grip force had p95 101/119 N (Blue/Silver), with
  spikes of ~7000 N at 17 s and ~970 N at 28 s around its re-placements (3). Rows were relaxed hard 63.5 % of the
  time.
  - In 15 updates the commanded motion exceeded 5 cm/s while the person's command was below 1 cm/s.
  - Measured load reached 11.2 N (Silver), and the spans went 17–18 cm beyond the sheet's size.
  - The force rows acted on a wrong model: the run used B's nominal material (stretch 30 000 / 30 000 / 6000, bend
    2.6e-3), not a fitted one.
- **Twin-only runs (no SAM, no nudging), live_105834 and live_111152.** Measured load over the limit 5.6 % (distance
  guard) and 11.5 % (force rows). No span incident.
  - The twin's force was above the limit 31–33 % of the time (p95 9/10 N in 105834, 6/19 N in 111152), so with
    force rows the CBF was relaxed hard 92.5 % of the time. On B the twin over-predicted; on A it under-predicted.
  - Blue's F/T stream is missing for 8 % (105834) and 17 % (111152) of the window; those moments have no Blue load.
  - No physical obstacle; the twin's clearance is not scored against depth (no depth recorded).

### 3.5 Warm-up fits (claim 8)

| Warm-up | Grip cost (mm) | Stretch | Bending |
|---|---|---|---|
| 7 Dec 182524 (A) | 9.0 → 8.4 | ×0.76 (1231 → 930) | upper bound only |
| 7 Dec 202925 (A, after the camera fix) | 10.1 → 9.2 | ×1.00 (repeat) | upper bound only |
| 8 Dec 103110 (A) | 13.3 → 11.7 | ×0.82 (931 → 767) | identified, ×5.1 |
| **8 Dec 195153 (A, distorted stretch ×0.1, bend ×10)** | 25.1 → 24.8 | 77 → 1124 (×1.46 of the reference); cost 48.1 → 25.5 | 7.2e-4 → 9.9e-5 (×1.38 of the reference); upper bound only |
| 9 Dec 002302 (B, five repeat fits) | 16.1 → 12.2–14.1 | ×0.10 median (log10 −0.91 to −1.66), outside the acceptance: not applied | identified in each fit but spread (log10 −0.37 to +0.13, median ×0.59) |
| 9 Dec 094331 (B) | 14.0 → 8.6 | ×0.65 | at the search bound (×100): reverted |

The distortion case corrects the visible mismatch in the right direction for both parameters, closing about 85 % of
the log distance (stretch 1.0 → 0.17 decades, bending 1.0 → 0.14 decades from the reference). The stretch fit was
sharp (sd 0.09 decades); the bending was moved back from a start the data excluded but is bounded only from above. Unlike November's D1,
this distortion was large enough to be visible (still-hold cost 48 mm against 25 mm). One fit, one carry
(live_200456): measured load 6.6 % over the limit, no contact, spans over 2.8 %.

### 3.6 Nudging (G2, 7 Dec)

Twin–depth median residual (signed, run medians): off −4.2 to −5.4 mm, gated −1.2 to −15.9 mm, gated_k25 −3.7 to
−7.1 mm. Per-region scoring is in `results/nudging_2026-12-07/` (8 Dec review): interior median absolute error
lower with gated, mixed at the edges, three carries per variant.

## 4. Limits

- The sheet-A configurations ran on different human trajectories, hours and fits. The comparisons are descriptive;
  the uncertainty unit is the run (3–9 per group), and the frames inside a run are not independent.
- The incident readings are associations in the logs (protocol §4), not causes. "Relaxed" does not prove that no
  admissible command existed.
- Load is measured from the rest value just after each press. If the sheet was already loaded at the press, the
  incident is under-counted by that amount (1–3 N absolute at the press). The 0.5 s median does not remove motion
  vibration fully (8 Dec filter study).
- Sheet B's limits are sheet A's: B's slip force was never measured.
- Depth inside the box is a lower bound on contact (a sheet resting on the lid is missed).

## 5. Files

`updates.csv.gz` (aligned time table), `episodes.csv` (1149 incidents with labels and readings), `runs.csv`,
`condition_time.csv`, `config_time.csv`, `groups.csv`, `readings.csv`, `summary.json` (run set, exclusions,
parameters), `timeline_01–06.png` (all carries end to end: configuration, controller states, clearance, load, span,
incidents shaded), `provenance*.json`.
