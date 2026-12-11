# Sheet B vision: literature, captured evidence, and model choice

Reviewed 8 December 2026. Target: the **visible region and boundary of the actual dry woven carbon ply** during
human–robot carrying, with hands, grippers, folds, reflections and background clutter. Microscopic fibre/tow
segmentation and defect inspection are different tasks and do not establish performance for this one.

**Recommendation:** continue with pretrained, prompted **SAM 2.1 Tiny**. It has now produced promising still-image
and recorded-video results on B; next validate live acquisition-to-publication latency and shared compute.
Train a compact task-specific model if tracking, background rejection or compute sharing requires it.
Depth sensing remains a separate measurement problem: a good RGB mask cannot create missing measured depth.

## Evidence from our cell

The existing camera profiles mention dark carbon, but `perception_workspace.yaml` is explicitly a Sheet A profile
and overrides their HSV values. Active value cutoffs were overhead 90 and wrists 150. Sheet B appears grey and
bright with direction-dependent weave highlights. Raising thresholds alone selected background and clothing.

Records are under `experiments/hardware/sessions/2026-12-08_sheet_B_vision/`:

- `initial_204640`: sheet hanging, before the operator opened it.
- `hold_204824`: four RGB/registered-depth pairs per view, holding B in the carrying shape. Capture-time camera
  poses are saved where TF was available. Frames without the required pose are excluded from workspace analysis.
- `hold_204824/current`, `candidate_hsv`, `candidate_rgb`: masks and contact sheets for the current profile,
  brighter thresholds with the depth workspace, and a diagnostic RGB-only candidate. None of the candidates was
  deployed. Removing the depth crop recovers cloth RGB but also admits large areas of background.
- `hold_204824/probes.json` and `probe_metrics.json`: manually selected interior/background rectangles and their
  statistics. On the sampled cloth interiors, overhead raw-depth availability varied about 6–21%; wrist samples
  had almost no returns. These are local samples, not whole-ply coverage or a calibrated error estimate. Range,
  reflectance, incidence and emitter interactions remain possible contributors.

### Pretrained experiment actually run

`scripts/hw/sam2_cloth_probe.py` ran the official **SAM 2.1 Hiera Tiny** checkpoint on all 12 held-sheet RGB frames.
Each camera received a supplied box and three positive/three negative points, held fixed across its four frames.
No custom training, depth input or robot commands were involved. Code commit, checkpoint hash, prompts and
per-frame results are recorded in `hold_204824/sam2_source_commit.txt` and `sam2_tiny/report.json`.

Visual inspection of `hold_204824/sam2_tiny/contact.jpg` showed substantially cleaner visible-ply masks in all three
views, separating the cloth from the operator and most background. Warmed image embedding plus mask prediction
took approximately 31–41 ms per frame on this RTX 5070 Laptop GPU; the first call took 531 ms. Peak PyTorch
allocated memory was 503 MiB. File decoding, ROS transfer, video-memory updates, estimation and control were not
included in those timings. This is a **prompted static demonstration**, not a tracking benchmark. The model's
predicted-IoU score is not measured IoU and must not be reported as segmentation accuracy.

## Relevant literature

| Source | What it demonstrates | What transfers to this cell |
|---|---|---|
| [Nicola et al., RO-MAN 2023: depth-based deformation estimation](https://www.drapebot.eu/wp-content/uploads/2023/12/20230403_RoMan_CNR.pdf) | Carbon-ply co-manipulation with an Azure Kinect and a task-trained U-Net separating ply, people and background before deformation estimation. A fixture/marker procedure generates training data. | Closest application precedent for training our own segmenter. Its useful depth input does not establish that our particular ply, distances and angles provide adequate depth. |
| [Nicola et al., RO-MAN 2022: soft-material co-manipulation](https://www.drapebot.eu/wp-content/uploads/2022/12/ROMAN2022_Flexible_Materials_Manipulation.pdf) | Carbon-ply depth preprocessing using geometric/depth thresholds and marker/HSV cues. | A baseline when acquisition and scene contrast cooperate; our captured failures show why threshold transfer needs testing. |
| [Gupta et al., Assembly Automation; DLR record](https://elib.dlr.de/131181/) | RGB, IR and depth masks for dry-fibre boundaries and wrinkles on an industrial gripper. | Supports explicit boundary and multimodal inspection. Reviewed the institutional abstract; the full text was unavailable there. |
| [Polarisation vision for carbon-fibre angle inspection, 2021](https://www.mdpi.com/2079-9292/10/22/2765) | Direction-dependent optical information from dry/cured carbon under controlled illumination. | A possible later sensing/illumination experiment. It is not a ready RGB whole-ply mask model or a reason to purchase hardware before testing current RGB. |

The search did not identify validated public weights for a free-hanging dry woven ply in a cluttered RGB robot
cell. That is a search finding, not proof that no such model exists. Many apparently relevant results use CT/SEM
images or classify flaws within an already isolated material surface.

For example, [PROFACTOR's recycled-carbon dataset](https://zenodo.org/records/11203952) uses a specialised
multimodal inspection sensor, and [RWTH's carbon reinforcement dataset](https://zenodo.org/records/7970490)
contains quality-control image patches. They may inform appearance/defect work but do not replace visible-ply,
human and gripper labels from our cameras.

## Candidate models and roles

| Candidate | Proposed role | Practical limit |
|---|---|---|
| [SAM 2.1 Tiny](https://github.com/facebookresearch/sam2) | First live-candidate experiment; per-camera prompts followed by temporal tracking. Also assist annotation. | Still images and one 30-second recorded tracking sequence tested. Live latency, full disappearance/reacquisition and shared compute remain unqualified. Apache-2.0 code/checkpoints. |
| [SAM 3 / 3.1](https://github.com/facebookresearch/sam3) | Compare concept/exemplar prompting and use as a possible annotation teacher. Version 3.1 was released 27 March 2026. | Official checkpoint access is gated; it uses the SAM License. Generic text such as “carbon fibre” does not guarantee the correct object. No local trial yet. |
| Task-trained U-Net with a pretrained encoder | Strong first compact supervised baseline, supported by the close carbon co-manipulation precedent above. | Requires our own reviewed labels and measured deployment latency. |
| [SegFormer-B0](https://github.com/NVlabs/SegFormer) | Compact semantic-model comparison if we train. | Pretraining is not carbon-ply validation. Check the selected implementation/checkpoint terms and export support. |
| [EdgeTAM](https://github.com/facebookresearch/EdgeTAM) | Promptable tracking alternative if latency is limiting. | Published device benchmarks do not establish our three-camera throughput. Apache-2.0 code/checkpoints. |

SAM 2 provides [official image/video fine-tuning code](https://github.com/facebookresearch/sam2/tree/main/training).
Use that option if errors persist after prompting and tracking; training a foundation model from scratch is not
the proposed starting point.

## Integration decisions required before live carries

1. **Separate RGB evidence from depth availability.** In the current implementation, `Segmenter.infer()` applies
   `depth_roi` even to a learned mask. Consequently, a perfect RGB mask would still disappear over carbon with
   missing depth. A learned backend needs visible RGB contours retained independently, while only genuine valid
   depth pixels produce 3D observations. The current HSV crop remains useful for rejecting ambiguous backgrounds;
   bypassing it globally without a qualified replacement would repeat the RGB-only candidate's failures.
2. **Keep observation and prediction distinct.** Model-filled hidden cloth, a predicted twin silhouette, and
   completed depth must not be relabelled as observed pixels or measured 3D. Measured grip locations may supply
   loose initial prompts, with uncertainty; they are not full mask labels.
3. **Respect the existing runtime contract.** The current ONNX adapter expects RGB `[0,1]` input and four finite-logit
   output classes: background, sheet, human and robot. Prompted SAM is not a drop-in four-class ONNX file. It needs
   a dedicated inference/tracking adapter, or reviewed SAM-assisted labels to train a compatible semantic model.
4. **Measure the whole system.** Our only available laptop GPU has about 8 GB. Benchmark masks alongside the twin
   and estimator, using acquisition-to-publication age (current limit 250 ms), queue age, dropouts and reacquisition.
   Keep camera-local processing/recording where possible; moving three raw full-resolution RGB streams is a separate
   bandwidth and latency cost.

## Training and validation plan if needed

Start with an annotation pilot of roughly 200–500 diverse frames, then extend based on held-out failures. This is
a proposed starting budget, not a claim that this number guarantees accuracy. Include every camera, flat and
sagging holds, changes in incidence and lighting, motion, partial occlusion, hands crossing, dark trousers, robot
parts, the obstacle and empty backgrounds. Use visible labels only; ignore genuinely ambiguous boundary pixels.
SAM-assisted labels need human review around fingers, grippers, frayed edges and folds.

Split by capture sequence/session and pose, not by randomly mixing adjacent video frames. Hold out a fresh session.
Compare mask IoU/Dice, boundary precision/recall, false cloth on people/robots, temporal jitter and reacquisition.
Measure raw/quality-gated depth coverage and depth bias separately on the reviewed cloth region; conditional
“valid fraction of selected mask” can increase simply by selecting background and is insufficient.

Freeze a successful model, preprocessing, prompts/reinitialisation procedure and camera settings before the
Sheet B evaluation carries. Record their hashes in each run. No candidate learned model has yet been connected to
robot commands.

## Depth-mode comparison

The user approved a temporary wrist-only comparison of `NFOV_UNBINNED` against `WFOV_2X2BINNED`, keeping RGB
1080p/15 Hz. [Microsoft specifies](https://learn.microsoft.com/en-us/previous-versions/azure/kinect-dk/hardware-specification)
minimum ranges of 0.5 m and 0.25 m respectively, under stated reflectivity/illumination conditions. This is a
measurement test, not a promise of recovered carbon depth. Only camera drivers are restarted; robot stacks and
grippers remain running. Exact original parameters are saved and restored after the comparison capture.

The comparison was completed in `wfov_hold_210122`. The same pretrained model was used to identify the visible
cloth; prompts were adjusted to the new sheet/view position. Median fractions over four saved frames per view:

| View | Original capture: raw depth / quality-gated depth | Short-range capture: raw depth / quality-gated depth |
|---|---|---|
| Overhead (mode unchanged) | 12.6% / 10.6% | 15.8% / 11.1% |
| Blue wrist | 4.3% / 3.2% | 10.6% / 9.6% |
| Silver wrist | 1.0% / 0.8% | 12.7% / 11.9% |

These fractions are conditional on SAM's candidate cloth masks, not independently labelled ground truth. The
sheet shape differed between holds; Silver's root-to-camera pose changed by about 46° and 14.6 cm, while Blue's
and overhead's recorded root-to-camera poses were unchanged. Therefore, this is not an isolated causal test of
camera mode, particularly for Silver. Coverage remains sparse even in the short-range capture. Both wrist
drivers were restored to their saved `NFOV_UNBINNED` settings and their original robot stacks stayed active.
After restoration, all 20 sensor/perception/guard readiness checks passed, with both bridges unarmed.

## Fresh recorded tracking trial, 21:25

The user requested a fresh test after cancelling the earlier capture. The analysed recording is
`experiments/hardware/sessions/2026-12-08_sheet_B_sam_tracking/fresh_212519`; the earlier recording was not used
for this result. Cameras recorded locally at 5 Hz for 30 seconds, with the robots stationary and no command
publisher in the capture/inference tools. The intended sequence was steady holding, gentle free-corner motion,
a brief corner fold/local occlusion, then reopening and holding steady. It did not include full disappearance.

| Check | Observed result |
|---|---|
| Recorded/tracked frames | Overhead 150; Blue 150; Silver 151 |
| Capture geometry errors / stale RGB-D pairs | 0 / 0 on all three cameras |
| Input receive age, median / p95 | Overhead 68/91 ms; Blue 130/139 ms; Silver 68/73 ms |
| Prompting | One initial box and three positive/three negative points per camera; no corrective prompts |
| Empty tracked masks | 0 out of 451 outputs |
| Inference p95 | Overhead 54.56 ms; Blue 55.15 ms; Silver 54.66 ms |
| Three-view round-robin inference, median / p95 | 160.33 / 162.94 ms |
| Full offline loop including mask/overlay saving, median / p95 | 311.12 / 332.03 ms |
| Peak PyTorch GPU allocation / reservation | 730 / 940 MiB |

One model was shared across three independent video states; recorded frames and tracking state were offloaded to
CPU. The initial image loading and prompting are excluded from per-frame timing. No twin or estimator was running
on the GPU. The full output-saving loop ran slower than the 200 ms budget for three-view 5 Hz processing, so this
does not qualify a live 5 Hz pipeline. The model-only timing leaves limited room for transfer, preprocessing and
other GPU work, which must be measured in a streamlined live adapter.

Visual inspection of 27 sampled outputs (nine per camera) showed continuous ply tracking through the local motion
and corner fold/reopening, with much cleaner cloth coverage than the current HSV/depth-workspace masks. This is
qualitative evidence, not measured mask IoU. No tracking loss was observed, so recovery after a complete loss was
not tested. Small boundary errors around grips still require labelled evaluation.

Artifacts in the trial's `tracking/`: `tracking.mp4` (30-second synchronized RGB/mask video), per-camera contact
sheets, `*_vs_hsv.jpg` comparisons, full masks, `frames.jsonl`, `report.json` and `summary.json`. Reproduction tools:
`vision_record.py`, `sam2_track_probe.py`, `sam2_track_render.py`, `sam2_track_review.py`. Their snapshots, hashes,
prompts, exact protocol and cell configuration are saved with the recording.

## Live shadow test with twin and estimator, 21:49–21:50

The user authorized the next live shadow step and held B for a new 60-second test. Official SAM 2.1 Tiny ran
on the laptop GPU alongside the actual twin, CBF and Newton estimator. The estimator continued consuming the
existing three-camera HSV/depth observations; SAM published only `/fabric/sam_shadow/<camera>/mask`.
This measures coexistence and live mask timing, not the quality of an estimator driven by SAM.

New camera-local JPEG relays preserved the original RGB timestamp and avoided transferring three raw 1080p
streams over the lab network. The shared SAM model kept independent camera states, the first conditioning
frame, three image tensors and at most 32 recent outputs per camera. A replay of all 151 Silver reference
frames produced masks identical to the earlier unbounded predictor (IoU 1.0 on every frame); this is adapter
equivalence, not accuracy against human labels. Live inputs used latest-frame slots, with older frames skipped
when the processor was busy. Sparse previews were saved every five seconds.

The timed window was 21:49:43–21:50:43 EST. Protocol: 0–15 s steady; 15–35 s gentle free-corner movement;
35–45 s a brief corner fold; 45–60 s reopened and steady. Each view received a fresh initial box plus three
positive/three negative points, with no later corrective prompts.

| Measured live result | Overhead | Blue wrist | Silver wrist |
|---|---|---|---|
| Masks / effective rate | 182 / 3.02 Hz | 182 / 3.02 Hz | 182 / 3.02 Hz |
| Empty masks | 0 | 0 | 0 |
| Source timestamp to publication, median / p95 | 235 / 272 ms | 216 / 263 ms | 226 / 261 ms |
| JPEG receive age, median / p95 | 94 / 101 ms | 77 / 88 ms | 86 / 96 ms |
| Selection through mask extraction, median / p95 | 100 / 124 ms | 103 / 125 ms | 102 / 126 ms |
| Output interval, median / p95 | 325 / 395 ms | 329 / 384 ms | 327 / 388 ms |

The timing includes camera transfer and live processing; processing includes JPEG decode, resize, normalization,
SAM execution and mask extraction, so it is not directly comparable with the earlier model-only inference time.
Sparse preview work occurs after publication but contributes to subsequent output intervals. SAM peak allocated/
reserved GPU memory was 706/938 MiB; a sampled combined GPU usage was about 1710 MiB during tracking.

The twin advanced 3600 frames over the measured minute, with no increase in skipped-frame or stale-grip counters.
Its rolling frame-time p95 reached 22.24 ms and CBF-time p95 reached 6.94 ms. Estimator measurement timestamps
advanced in every sampled diagnostic, but it remained degraded: capture-to-analysis median/p95 was 310/479 ms,
and diagnostics included assimilated observations, expired captures and an edge-strain violation. Existing
segmentation/depth and material-estimate limitations remain; this is not a matched before/after latency comparison.

Visual review of 12 sampled live previews, including the fold and reopening, showed continued cloth tracking and
exclusion of the person/background. No labelled accuracy or complete-loss recovery result is available. The live
adapter did **not** achieve the intended three-view 5 Hz rate. Next work is profiling and reducing preprocessing/
shared-GPU overhead, then repeating the timing test before feeding SAM masks into a commands-disabled estimator
trial. Sparse depth still needs explicit handling even with a good RGB silhouette.

Both real robot command topics had zero publishers. The twin's command topics and command-enabling inputs were
remapped into the shadow namespace, and `commands_enabled` stayed false throughout. Both bridges reported
`not armed` and guards `Stopped` throughout the measured window. All temporary compute/relay processes were
stopped; all 20 original readiness checks passed afterward. No robot return, B warm-up or carry was triggered.

Artifacts: `experiments/hardware/sessions/2026-12-08_sheet_B_sam_shadow/live_214621/`, including `contact.jpg`,
`tracking/report.json`, `tracking/frames.jsonl`, `tracking/ros.jsonl`, `summary.json`, prompts, initial JPEGs,
configuration/script snapshots, model hashes, isolation checks and post-test readiness. An initial attempt was
aborted because ROS diagnostic `level` is bytes in this environment; its logs are retained separately. The
serializer and receiver-failure handling were corrected before the successful timed run. The relay's expected
external-shutdown exception was also handled after the test and checked with an explicit stop smoke test.

## Optimization and first SAM-fed estimator attempt

The next implementation moves JPEG decoding/resize/normalization into bounded per-camera workers, saves previews
outside the tracking loop, and transports lossless binary PNG masks back to camera-local observation adapters.
Each adapter matches the exact RGB timestamp and synchronized registered depth, keeps raw camera calibration,
excludes glove-colored occlusion edges, and emits independent RGB silhouette and raw quality-gated depth evidence.
It publishes only `/fabric/sam_shadow/<camera>/observations`; existing glove fusion remains on all three cameras.

The official compiled VOS predictor was tested on saved data. Explicit CUDA-graph step boundaries fixed an initial
graph-buffer lifetime error. Compiled replay reduced three-view tracking from about 180 to 153–155 ms, but did not
pass the chosen per-frame reference-agreement gate of IoU >0.99: minimum/mean agreement was 0.98590/0.99879 over
177 comparisons. PyTorch eager-precision emulation gave 0.98767/0.99946 over 327 comparisons. These are agreements
with earlier SAM masks, not labelled accuracy; compilation is retained as an experiment, disabled for the live trial.
The uncompiled predictor with separate preprocessing reproduced all 447 compared masks exactly across the full
three-view recorded sequence. A synthetic transport smoke test on localhost ROS domain 44 delivered 15 valid
binary PNG masks per camera, with no connection to the lab's domain 17.

The first live SAM-fed attempt ran 22:17:26–22:18:27 EST with the original 250 ms observation cutoff. It produced
242 masks per view (726 total), zero empty masks and 4.02 Hz per camera. Mask-publication median/p95 ages were
251/292 ms overhead, 245/281 ms Blue and 243/278 ms Silver. All observations were rejected either on arrival or
after camera-side processing exceeded the cutoff: overhead 128/114 arrival/processing rejections, Blue 108/134,
Silver 105/132 plus five unmatched-capture waits. No SAM observations reached the estimator, so this attempt
does not measure SAM coexistence with an actively assimilating estimator. Twelve sampled previews retained the
cloth through movement, a corner fold and reopening, but no labelled accuracy was measured.

The estimator subscribed exclusively to the three SAM observation topics and failed closed while those inputs
were absent. Both real command topics had zero publishers, twin commands stayed disabled and both bridges/guards
stayed unarmed/stopped. No arm return or B warm-up/carry was invoked. Artifacts and exact code used are in
`experiments/hardware/sessions/2026-12-08_sheet_B_sam_estimator/live_220219/`.

After that result, the user explicitly approved a **350 ms observation budget for a stationary shadow repeat only**.
The normal cell configuration remains at 250 ms. Subsequent camera-side optimization caches calibrated rays,
transforms only candidate raw depth returns and confines image operations to a padded, sampling-grid-aligned
region. Tests verify unchanged raw boundary coordinates, depth samples, glove-edge weights and camera geometry.
All 23 SAM-observation/hardware-script checks passed. Late-arrival and completed-processing ages are now logged
separately. The repeat requires a fresh operator-held initialization and keeps the command remaps in place.

An offline depth replay also found missing saved camera-root poses in 4/150 Blue frames and 30/151 Silver frames
of the earlier 21:25 recording (capture-time TF was a few milliseconds ahead of the buffer). Those frames were
skipped for metric-depth replay, with no pose interpolation; the earlier RGB tracking did not require those poses.

### Approved 350 ms repeat, 22:26–22:27

The user approved the trial-only budget and supplied another 15-second readiness countdown. A fresh first image
and initial box/points were used for each view. The 60-second sequence again covered steady holding, gentle
free-corner movement, a brief fold and reopening. The actual twin and estimator ran throughout the timed window.

| Result | Overhead | Blue wrist | Silver wrist |
|---|---|---|---|
| SAM masks / mask rate | 218 / 3.63 Hz | 214 / 3.57 Hz | 213 / 3.55 Hz |
| Empty masks | 0 | 0 | 0 |
| Accepted observations / acceptance | 218 / 100% | 143 / 66.8% | 26 / 12.2% |
| Accepted observation rate | 3.63 Hz | 2.38 Hz | 0.43 Hz |
| Observation publication age, median / p95 | 276 / 302 ms | 314 / 348 ms | 345 / 348 ms |
| Incoming JPEG age, median / p95 | 89 / 96 ms | 90 / 159 ms | 157 / 166 ms |
| Quality-gated raw depth fraction, median | 10.6% | 10.8% | 12.1% |

All three camera sources contributed actual SAM-derived observations: 387 accepted messages out of 645 masks.
The estimator reported 118 distinct positive measurement stamps in 120 diagnostic samples, including 103
`observations assimilated` messages. It stayed degraded: sampled capture-to-analysis median/p95 was 453/504 ms,
and 15 samples reported an unobserved human grip. The twin similarly reported a missing grip in 17 samples;
its skipped-frame counter stayed constant, while the stale-grip counter increased during tag occlusions. Its
rolling frame-time p95 reached 24.47 ms and CBF p95 reached 7.43 ms. SAM peak allocation/reservation was
708/938 MiB. These are observation/diagnostic timing results, not a validated state-accuracy result.

Silver is the main delivery bottleneck: its JPEGs already arrived about one 15 Hz frame period older than the
other views. A further 179 Silver observations finished processing after the 350 ms cutoff, with completed-age
median/p95 385/411 ms; eight were rejected on arrival. Blue rejected 65 after processing (367/420 ms median/p95)
and four on arrival. No cutoff was widened beyond the user-approved 350 ms. The 5 Hz target and reliable
three-view observation delivery remain unmet. Before any B warm-up/carry, profile camera-side RGB/depth transport
and processing—especially Silver—and address glove visibility, then repeat qualification with a stated age budget.
Training is not established as necessary by these results.

Twelve sampled previews showed continued cloth tracking through the corner fold/reopening. No pixel ground truth,
full-loss recovery or absolute 3D shape accuracy was measured. Both real robot command topics had zero publishers;
commands stayed false, guards stopped and bridges unarmed throughout. Temporary compute/relay/adapters were
stopped afterward; all 20 original readiness checks passed, with zero real command publishers afterward. The
normal perception configuration retains 250 ms; the 350 ms option was applied only to these temporary adapters.

Artifacts are under `live_220219/age350_222201/`: `contact.jpg`, `summary.json`, exact initial JPEGs/prompts,
`tracking/frames.jsonl`, received observations and diagnostics, each adapter's accepted/rejected ages and counters,
cell/script snapshots with hashes, approval record, graph isolation checks, GPU samples and cleanup verification.

## Silver latency profiling and on-demand occlusion transport

The next task targets Silver's delivery delay while retaining the approved 350 ms stationary-trial budget. Normal
perception was refreshed for two hours before its scheduled expiry; camera drivers, grippers and robot stacks
stayed running. Camera-host and laptop probes separate raw callback arrival, JPEG conversion/encoding, transfer,
mask request and observation-processing stages.

An initial Silver-only passive comparison, without SAM inference or estimator assimilation, measured JPEG receive
age median/p95 of 65/70 ms with only the relay, 93/105 ms with the additional raw-RGB observation subscriber,
and 71/84 ms when that subscriber reused the relay JPEG. This supports reducing duplicate raw RGB transport,
but these scene/load conditions differ from the operator-held validation and do not establish its final latency.
Saved-case profiling on Silver measured raw observation CPU median/p95 47/61 ms; one-thread BLAS and alternate
component algorithms did not establish a useful improvement, so their defaults were retained.

The observation adapter only needs RGB for its existing HSV glove exclusion. Moving that identical binary mask
into a lossless PNG channel preserves the raw-pixel occlusion result while removing a second raw-RGB subscriber
and RGB decoding from the adapter. Computing it eagerly at all 15 camera frames per second instead increased
JPEG receive age to 127/176 ms, so that mode was rejected. The selected relay caches eight converted raw frames
and generates a glove mask only when SAM selects that capture. A small Header request precedes GPU tracking,
allowing the relay's mask work to overlap SAM execution. Source timestamps and optical frames are preserved.
The camera adapter synchronizes that lossless glove mask with raw registered depth, then matches the returned
SAM mask to the exact RGB capture. Eight depth slots cover the request interval; the observation-age cutoff
still rejects late captures. No depth filling or interpolation was introduced.

All four saved Silver cases produced identical boundary/depth output signatures with precomputed raw-HSV masks.
Twelve observation/transport tests passed, including a real relay/adapter handshake on synthetic localhost-only
ROS domain 44: selection requests, exact depth stamp matching, glove-edge weights and raw hole preservation.
The three-view operator validation uses 20 s steady, 20 s gentle corner movement with visible tags and 20 s steady.
It has the actual twin/estimator active, command outputs remapped and commands disabled. Results and precise
script snapshots are kept in `2026-12-08_sheet_B_silver_latency/profile_223715/`; the live run is `live_225300`.

The 60-second on-demand run accepted 217/207/106 observations (overhead/Blue/Silver), with zero empty masks.
Silver improved to 1.76 Hz and 49.5% acceptance, but 106 observations still completed after the cutoff. Its
camera-side callback median/p95 was 62/73 ms. JPEG input age changed from 91 ms median in the first 20 seconds
to 160/155 ms in the two later periods: the extra 15 Hz frame reappeared upstream. The estimator reported
assimilated observations in all 120 diagnostic samples; no missing-grip diagnostic occurred in this run.

Inspection of the deployed driver found both blocking SDK `get_capture()` and an unconditional ROS
`loop_rate.sleep()` in `framePublisherThread`. The extra pacing can retain a frame of backlog after an overrun
or clock-rate mismatch. The targeted fix retains explicit sleep for file playback and lets hardware capture pace
live streaming. `patches/Azure_Kinect_ROS_Driver_live_pacing.patch` is independent of the existing reviewed driver
patch. The dependency-patch tool now supports independent follow-ups, preserving previously applied patches and
unrelated work; fresh, partial-upgrade, idempotence, conflict-before-write and dry-run cases were checked.

Silver's current source, binary and exact camera parameters were backed up; the driver compiled successfully.
Only its separate `fabric-camera-recovery` service was restarted. Robot-stack PID was unchanged, camera settings
were retained, and all 20 hardware stream/guard checks passed afterward. Source equality against the patched
pristine revision was verified. The new driver stays deployed on Silver; Blue and overhead were not restarted.
All 31 observation/transport, hardware-script and dependency-patch checks passed. The final held confirmation is
30 seconds (10 steady, 10 gentle movement, 10 steady), with the same 350 ms trial limit and commands disabled;
its prepared artifacts are `profile_223715/driver_live_231746/`.
