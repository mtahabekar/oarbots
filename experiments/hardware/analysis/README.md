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
