# Paper direction, hardware needs and the nudging problem (6 Dec 2026)

This answers four questions:

1. Is the force part needed, and what can the work done so far support without it?
2. Is more hardware needed, and if so, which tests exactly?
3. Can the claims work on hardware, or is the evidence getting closer to falsifying them?
4. Nudging: test it on and off, and change it so it helps instead of distorting the twin.

Every number below comes from a file in this repository or the paper folders, named next to it. Where something is my
reading rather than a measurement, it says so.

---

## Short answers

| Question | Answer |
| --- | --- |
| 1. Do we need force? | **No.** A clearance-safety paper without force is supported, and it is stronger if the controller uses the EnKF estimate for clearance instead of the twin. Reviewers ask for hardware force only because v8c makes force contribution 1 and shows it only in simulation. |
| 2. More hardware? | **Yes, but not for force.** One focused session (about 2 days) testing **estimate-anchored clearance** against the twin-anchored filter and filter off. It should be designed to remove the four weaknesses a reviewer will raise: workspace walls, controlled hand height, one operator who is an author, and a metric defined after the runs. |
| 3. Can it work on hardware? | **The clearance claim: yes,** within a measurable speed envelope. **"The nudged twin is the safety model": the evidence is turning against it.** **Model-predicted force as a physical safety quantity: closer to falsified** than proven on this setup. |
| 4. Nudging | All 48 closed-loop runs had it on, so no hardware on/off exists. The offline on/off replay shows a small whole-sheet benefit, but **edges were never measured separately**, so your observation is neither confirmed nor ruled out. The uncertainty weighting exists but is practically uniform. There is no edge taper. Fix plan in §4. |

---

## 1. Do we really need the force part?

### Why the reviews ask for it

v8c's contribution 1 is "a multi-step predictive CBF safety filter that adds local warp/weft/shear limits, and priority
of force and deformation". The abstract says the filter limits grasp force and deformation "in simulation", and the
force-limit result is "on recorded hardware motions with simulated sheets". A reviewer reads this as: the lead
contribution was never run on the robot. Any version that keeps force as contribution 1 will get the same request.
A version that does not claim force will not.

### What the work supports without force

Taken together, the project has evidence at three levels: closed loop on hardware, replays of the 48 recorded carries,
and closed-loop simulation on the recorded hand motions. The claims below need no force sensing.

| Candidate claim | Evidence now | Source | Strength |
| --- | --- | --- | --- |
| **C1. Closed-loop obstacle avoidance with a person-held sheet, using the sensed full shape of the sheet.** In the closest prior work (Aksoy 2025, Aksoy & Wen 2024) the fabric is only simulated, neither sensed nor identified. | Filter on vs off at equal hand height, 9+9 interleaved carries: collision frames 12.8 % → 2.5 %, permutation p = 1.1e-4. Leaving out workspace-limit moments: 3.5 % → 1.4 % (p = 0.022). | paper-v6 notes; `results/paper/p1hw` | Real but modest: one session, one operator |
| **C2. Online full-shape estimation of a human-held sheet is accurate enough for clearance safety.** | EnKF near the obstacle: median \|error\| 1.0 cm, p95 3.3 cm. Causal (estimate age 204 ms): 1.6 / 4.4 cm. On the withheld Silver camera: 1.4 / 4.1 cm. All are inside the 9.5 cm margin. 1σ coverage 0.83–0.90, so not overconfident. | `results/paper/p1twin/summary.json` | **Strong.** This is the best result in the project and is under-used |
| **C3. The twin–reality gap on hardware is measured and mostly closed by identification.** | Clearance error near the obstacle: nominal twin 11.1 cm median → identified twin 5.7 cm (23 of 23 carries better). The 5–8 cm float of 20 Nov was fixed by fitting stretch (twin vs depth within ±14 mm). | `p1twin`; twin-reality-gap notes | Strong for the "measured and reduced" wording; not "closed" |
| **C4. A reduced implicit predictor with analytic sensitivities runs in real time.** | CBF 5.8 ms p95. Input-driven predictor 0.66 cm error vs 3.1 cm for the as-run free-motion predictor. Sensitivity directions agree with finite differences (cosine 0.77–0.93); magnitudes are off by 67–78 %. | `p1pred`; paper1 REVIEW_v2 | Medium: the version that ran on hardware is not the good one |
| **C5. An operating-envelope account of where the system fails and why.** | Contacts: the wall blocked the correction in 21 of 29. Hand speed p95 33 cm/s vs the 15 cm/s robot cap. Command-to-motion 50 ms dead time + 100 ms lag. Twin error above the margin at 20 of 29 contacts. | paper-audit notes; `walls/` | Strong as a description; reviewers value it |
| C6. Generality across materials (span limit is material-blind, a physical limit carries over) | Simulation only. On the real sheet the identified stretch is an *effective* solver value (x0.036 of nominal). | v4b, v7 | Needs force to be physical; **belongs in P2** |

My recommended direction, as a reading of the evidence: **safety from the observed shape, with the model used for
prediction only.**

The project's strongest measured result is that the EnKF knows where the sheet is (C2). Its weakest is that the twin
the controller actually used does not (+5.7 cm optimistic near the obstacle, even nudged). A paper built on "the
estimate gives the current clearance, the identified model predicts how it changes with the command" uses C1–C5,
turns the twin's weakness into a design argument, and drops the need for force.

P1 v2 already measures this but stops at the diagnosis (REVIEW_v2 item 2: "the suggested remedy is not tested"). That
is very likely why it doesn't feel like it represents the real potential: its hardware result comes from the weaker of
the two shape sources.

What this direction cannot claim: force or strain safety, material generality, or a guarantee. Those stay in P2.

---

## 2. What hardware is really needed

### Is the current work enough for RA-L?

P1 v2 as it stands is a plausible RA-L submission. The expected outcome is major revision (REVIEW_v2). The hardware
effect is modest and comes with four standard objections:

1. the workspace-limit moments are excluded after the fact (28–34 % of frames kept);
2. one session, one operator who is an author and knew the condition;
3. the collision measure was defined after the runs;
4. the predictor that ran is not the one the paper recommends.

RA-L allows one R&R round of 30 days with no extensions. New hardware cannot be collected reliably inside that window.
So hardware done **before** submission is what moves the odds. My reading is that one well-designed session would
move a likely major revision with a risk of rejection on weak hardware evidence to a solid major or minor revision.

### The tests, in order

**Before the lab (offline, no robot; about 3–4 days):**

| # | What | Why | Tool |
| --- | --- | --- | --- |
| O1 | Implement estimate-anchored clearance in the CBF: c(t+h) = c_EnKF(now) + [c_twin(t+h) − c_twin(now)], with the twin giving sensitivities. Fall back to the twin when the estimate is stale (> 0.5 s). | This is the change to test | `fabric_twin` CBF + node |
| O2 | Run it closed loop on the 23 recorded hand motions against the current twin-anchored filter | Check it before spending lab time | `fabric_run.sh paper closed` variants |
| O3 | Switch the hardware predictor to the input-driven form | Answers objection 4 | p1pred code |
| O4 | Nudging analysis and variants (§4) | Decide which twin goes to the lab | new `paper nudge` step |
| O5 | Choose the obstacle placement and height so the needed correction fits inside the bridge boxes (x ±15, y ±12, z −33/+9 cm), or widen the boxes where MoveIt allows | Removes the wall moments by design instead of excluding them afterwards | `bridge.yaml`, `walls_contact.py` to check on recorded motions |
| O6 | Write the protocol and metric down and commit it before the session: M2 depth-based collision frames, clearance p5, carries per cell, exclusion rules | Pre-registration answers objection 3 | protocol doc |

**In the lab (about 2 days, after the usual `cell_up` bring-up):**

| # | Test | Design | Approx. time |
| --- | --- | --- | --- |
| H0 | Shadow run: the EST filter computes but does not command | Frame time, estimate age, fallback rate | 1 h |
| H1 | **Main experiment: OFF / TWIN / EST** | 2 obstacle positions × 3 conditions × ≥12 carries = 72 carries. Randomised blocks of three; condition set by the second person, operator blind; a physical marker fixes hand height and path. Two operators if possible, at least one not an author. | ~1.5 days at ~3 min per carry incl. reset |
| H2 | Nudging on/off, as a block inside TWIN | Only if O4 cannot answer it offline (a replay of the new bags usually can, since replays match live within 8 mm) | 0.5 day, optional |
| H3 | A few deliberately fast or impossible carries | To show the envelope edge (C5) on purpose, reported apart | 30 min |

**Not needed for this paper:** H5/H6 force-sensor qualification, the §3.4 capacity measurements, force-on/off runs.
Do them only for P2 (see the previous note on why force was skipped in November).

The repeatability day (a second session on a different day, re-fitted) would strengthen C3. I'd add it only if the
lab time is cheap.

---

## 3. Can the claims work on hardware, or are we closer to falsifying them?

| Claim | Verdict | Evidence |
| --- | --- | --- |
| A filter on the sensed shape reduces sheet–obstacle contact | **Works**, with a modest effect so far | 12.8 → 2.5 % (p = 1e-4); 3.5 → 1.4 % without wall moments |
| The estimate is accurate enough for the margin | **Works** | EnKF p95 3.3–4.4 cm < 9.5 cm margin, also on a withheld camera |
| The controller avoids contact when it has a correct shape | **Likely, not yet shown on hardware.** Closed loop on recorded motions: 7.4 % → 0.54 % | P1 v2 results log |
| Full avoidance at natural human speed | **Not with this hardware.** The robot cap (15 cm/s) is below the hand p95 (33 cm/s); total latency ~150 ms arm + ~200 ms estimate. That is an envelope, not a falsification | A8, v6 notes |
| The nudged twin is a reliable safety model | **The evidence is turning against it.** Still +5.7 cm optimistic near the obstacle after identification and nudging; nudging transfers only a small part of what the estimator knows (A7: "the correction transfers a small part") | `p1twin`, A7 |
| Model-predicted force/strain bounds the real pull | **Closer to falsified than proven.** Wrist F/T does not corroborate the twin's force. On recorded motions the force/strain rows were worse than the separation safeguard (over a limit 6.0 vs 3.4 %). The reduced predictor overpredicts force ×4.6 on a slack sheet. The identified stretch is an effective solver value, not a material constant | v6 findings (3), (6) |

In short, the clearance claim is supported and should get stronger with estimate anchoring. The force claim, in its
current form (force predicted by the model), has more evidence against it than for it on this setup. It could only be
rescued by measured force (a calibrated F/T sensor) or a model validated against that sensor, which is a P2-sized
project.

---

## 4. Nudging

### How it works now

`src/fabric_twin/fabric_twin/feedback.py`, settings in `twin.yaml` (identical in every 21–22 Nov run):

- The error is formed at the estimator's 8×8 vertices: estimate minus the twin sampled there. It is lifted bilinearly
  to the twin's 28×28 particles.
- Spring–damper: 25 /s² per metre of error, 6 /s on velocity error.
- Integral term: 150 /s³, capped at 5 m/s² (half of gravity), leaking over 5 s.
- Total acceleration capped at 20 m/s².
- Every free particle gets the force. Only the pinned grip particles are skipped; nothing tapers it near edges or
  corners.
- Weight per estimator vertex: σ_t² / (σ_t² + var), with σ_t = 2 cm, multiplied by a visibility weight (observed 1,
  inferred 0.5, stale 0.25).

### What is measured, and what isn't

- **No hardware on/off.** `enabled: false` exists but was never used in a recorded run.
- **Offline on/off (A7, 48 runs, replays from the recorded twin state):** the corrected twin beats the free twin in
  46 of 48, but only by 1.2 mm robust RMS (33.3 → 31.4 mm). p95 improves by 5.9 mm. Near the obstacle the
  improvement is 0.8 cm median (18 of 23 carries). These are **whole-sheet scores against depth**. Depth sees the
  interior well and the edges badly, so a twisted edge barely moves these numbers. **Your observation that it twists
  the edges was never tested.**
- **The weighting is nearly uniform in practice.** The EnKF σ near the obstacle has a median of 1.8 cm, so the weight
  is about 0.55 almost everywhere. σ hardly tracks the actual error (r = 0.08, `coverage_near` in
  `p1twin/summary.json`), so it cannot single out the bad vertices.

### Why the edges plausibly twist (my reading of the code; to confirm with O4)

1. **The estimate is weakest at the edges.** There are at most 24 boundary observations per camera. Edges curl and
   are hidden by hands and grippers. At 8×8 the estimator's vertices are 12 cm apart.
2. **The corners disagree.** The twin's corners are pinned at the fused grip positions (with the fitted −4.3 cm
   tag-to-pinch offset). The estimator prescribes its own corner positions. Any difference becomes an error on the
   vertex next to the corner. The lift spreads it over a 12 cm patch right beside a pinned particle, which is exactly
   where a twist would appear.
3. **The integral term learns systematic edge errors as a steady force field** of up to half of gravity, with 5 s of
   memory. So a twist persists after the cause has passed.
4. **The correction is in 3D**, including in-plane components. Depth mainly constrains the out-of-plane position, so
   the in-plane push comes from the weakest information and is what shears and twists the cloth.

### Plan

**Step 1. Measure it (offline, GPU, about 1 day; coordinate GPU use with the simulation session first).** Re-run the
A7 replays (free vs corrected) and keep the particle states. Score three regions separately against depth and against
the EnKF:

- interior (more than 15 cm from any edge),
- free edges (within 6 cm),
- corner zones (within 10 cm of a grip).

Add a twist metric: edge-tangent rotation along each free edge and shear angle per cell, compared with the free twin.
This confirms or rejects your observation with numbers.

**Step 2. Variants, scored on the same replays:**

| Variant | Change | Addresses |
| --- | --- | --- |
| V1 off | `enabled: false` | baseline |
| V2 taper (your point c) | Weight × smooth mask: 0 within 6 cm of free edges and 10 cm of grips, rising to 1 by 15 cm in | edges, corners |
| V3 normal-only | Apply only the component along the twin's surface normal; drop the in-plane part | twisting/shear |
| V4 support weight (your point b) | Replace the σ weight with observation support: the number of depth points that hit that vertex's cell in the last update, zero if none (inferred/stale get 0, not 0.5/0.25) | the weight that does not track error |
| V5 integral off or interior-only | Integral only where V2's mask is 1 | persistent twist |
| V6 = V2+V3+V4+V5 | combined | |
| V7 corner agreement | Estimator corners = the twin's fused grip positions | cause 2 |

Decision rule, fixed before running: keep the variant that is not worse than V1 on edges and corners (twist and depth
error) and improves interior and near-obstacle clearance error. If none beats V1 near the obstacle, nudging stays off
for safety. Estimate anchoring (§2 O1) makes the twin's absolute position matter much less anyway.

**Step 3. Higher resolution (your point a).** Possible, but probably not the lever.

- The 8×8 / 16-member estimator already gives 1.0–1.6 cm median near the obstacle.
- Resolution is limited by the observations: 64 depth + 24 boundary points per camera per update. A 12×12 mesh has
  2.25× the unknowns with the same data.
- Latency is already 245 ms median, 405 ms p95.
- Style3D's global solve couples ensemble members, so a bigger ensemble isn't free either.

If tried, raise the observation budget together with it (e.g. 12×12 with max_depth 128). Replay it on recorded bags,
scoring edge error and update time. Adopt it only if the edge error drops without the estimate age rising. A cheaper
alternative for the edges: lift with the twin's own shape as the interpolant (warp the twin by the estimate's vertex
displacement) instead of bilinear, so the 12 cm spacing doesn't flatten curls.

---

## Recommended order

1. Decide the direction with the advisor: a clearance paper built on the observed shape (force goes to P2), or keep
   force and plan P2's F/T work first.
2. Offline: nudging measurement and variants (§4), O1–O3 estimate anchoring and predictor, O5 obstacle placement,
   O6 written protocol.
3. Lab: H0 shadow, H1 main experiment, H3 envelope carries. H2 only if the offline nudging result is unclear.
4. Analysis with the existing `fabric_run.sh paper` steps; P1 text updated on the new evidence.

Sources: `experiments/hardware/results/paper/{p1twin,a7,shadow}`, `experiments/hardware/analysis/README.md`,
`docs/fabric-ral-paper-plan.md`, `docs/fabric-hardware-test-guide.md` §3,
`/media/taha/ExtermeLinux/paper/paper1/REVIEW_v2.md`, `paper_claude/v8c/main.tex`,
`src/fabric_twin/fabric_twin/feedback.py`, run configs in `experiments/hardware/sessions/2026-11-21_fabric_run/*/cell/`.
