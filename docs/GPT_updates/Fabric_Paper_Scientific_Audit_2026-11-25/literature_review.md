# Literature and source audit - 25 November 2026

The core references are real. I did not establish a fabricated central paper.
However, the original list is not complete enough to justify a broad novelty
claim, and a real citation does not necessarily support the attached assertion.
For example, work on a real rope does not establish real cloth results, and a
theorem for a robust MPC is not a theorem for this serial filter implementation.

## Search scope and limits

I checked all 133 distinct URLs in section 13 of the paper plan: 102 returned
content on direct opening, while 31 initially failed retrieval. This is a URL
retrieval inventory, not 102 full-text validations. Several failures were resolved
using publisher pages, author/university records or indexed primary-paper text.
The machine-readable `source_inventory.json` retains every original URL and its
initial retrieval result; `source_verification_notes.csv` records verified
fallbacks and the claim relevance of unresolved items.

I read relevant primary-paper content for the main overlap questions and searched
across human-robot transport, physics/visual twins, parameter identification,
shape estimation, deformation constraints, safety filters and conformal methods,
including 2025-2026 work. I followed up the direct lab predecessors. I did not
verify every peripheral reference in all earlier learning/estimation reports,
and cannot certify that no related work exists outside this search. Unverified
peripheral links should be omitted from the paper rather than silently approved.

## Works the paper must distinguish

| Work and primary source | Relevant overlap | Consequence for this paper |
| --- | --- | --- |
| Aksoy & Wen, ICRA 2024, [Collaborative Manipulation of Deformable Objects with Predictive Obstacle Avoidance](https://arxiv.org/html/2401.16560v1) | Simulated deformable shape and distance, numerical sensitivity, CBF-QP, leader/follower transport, stretch avoidance | The simulation-plus-CBF concept is inherited. Explain the estimator, measured hardware mismatch and engineering advance explicitly. |
| **Missing direct predecessor:** Aksoy & Wen, [Planning and Control for Deformable Linear Object Manipulation](https://arxiv.org/html/2503.04007v1), 2025 preprint, subsequently T-ASE | PBD, real-to-sim matching, local CBF control and global planning; real rope and tent-pole tests | Hardware and identification are already present in the lab's DLO lineage. Differentiate 2D sheet estimation and the specific evaluated transfer limits; acknowledge reused methods/software. |
| Kruse, Radke & Wen, [ICRA 2015](https://sites.ecse.rpi.edu/~rjradke/papers/kruse-icra15.pdf) and [ACC 2017](https://john-wen.com/publications/human-robot-collaborative-handling-highly-deformable-materials) | Human plus dual-arm cloth handling; force/vision feedback and constrained following | Human collaboration, two arms, cloth and feedback are established. The 2017 extension should not be omitted. |
| Makris, Kampourakis & Andronas, [CIRP Annals 2022](https://www.sciencedirect.com/science/article/pii/S0007850622000956) | Closed-loop human-robot fabric co-manipulation using a mass-spring model, two experimental setups | A dense physics model in the loop is not enough by itself. Compare sensing, model fitting and measured safety evidence. |
| Nicola, Villagrossi & Pedrocchi, [Co-manipulation of soft-materials estimating deformation from depth images](https://arxiv.org/abs/2301.05609) | Depth-derived deformation state during co-manipulation | State the difference between task/deformation features and a dense dynamic state estimate. |
| Ojanen, Fant-Male & Pieters, [Human-Guided Co-Manipulation of Carbon Fiber Plies](https://researchportal.tuni.fi/en/publications/human-guided-co-manipulation-of-carbon-fiber-plies/), RO-MAN 2026 | Actual carbon-ply co-manipulation and interaction modalities | A stand-in sheet evaluation cannot establish composite-process readiness or stronger material coverage. The university publication record confirms the work even though its arXiv URL failed. |
| Forouhar et al., [Physics-Residual Dynamics and Reduced-Order Whole-Body Planning](https://arxiv.org/abs/2610.06641), 2026 | Human/dual-arm cloth transport, learned residual prediction, MPPI/MPC and workspace-aware planning | Primary indexed sections V-B and conclusion describe a simulation evaluation and unresolved real closed-loop transfer. Do not invent cloth-hardware evidence, but address its stronger planning/kinematic treatment. |
| Behnia, Kyrki & Alcan, [Real-Time Full-Shape Estimation](https://arxiv.org/abs/2609.10308), 2026 | Learned shape inference from sparse nodes, receding-horizon control; real Go2 rope experiments | Separate the real rope experiment from fabric simulation. Their hardware study uses two obstacles and 20 rope trials; report these as their results, not directly comparable scores. |
| Li et al., [CORD-SLS](https://arxiv.org/html/2606.14188v1), 2026 | Parallel differentiable simulation, robust output-feedback MPC, calibrated perception/model bounds and real deformable tasks | Measuring a gap or adding an empirical margin is not the same methodological contribution. No safety certificate transfers from their assumptions to this controller. |
| **Missing:** Anatoliotakis, Koustoumpardis & Moustakas, [A Framework for Digital Twin-based Robotic Cloth Manipulation](https://link.springer.com/article/10.1007/s10846-025-02317-1), 2025 | Image-derived cloth graph, genetic fitting of a mass-spring-damper twin, real cloth tasks | Digital-twin reconstruction plus real robot cloth control is established. The human-led transport and evaluated transfer limitations must supply the distinction. |
| **Missing:** Bonci et al., [Human-Robot Co-Transport of Flexible Materials Using Deformation Constraints](https://iris.univpm.it/handle/11566/337857), ETFA 2024 | Geometry-based deformation constraints and human tracking; simulation | The endpoint-span guard needs positioning against geometric co-transport methods. |
| **Missing:** J. Li et al., [Online Safety Filter ... Horizon Agnostic Neural Operators](https://arxiv.org/html/2605.01069v1), 2026 | Learned boundary dynamics and a CBF-based online safety filter | Include in safety-filter scope, but its demonstrated tasks are fluids in simulation; it is not a real cloth-hardware comparator. |
| Zheng et al., [DiffCP](https://arxiv.org/html/2311.05141v1); Sundaresan et al., [DiffCloud](https://arxiv.org/abs/2204.03139); Antonova et al., [Bayesian Real-to-Sim](https://arxiv.org/abs/2112.05068); Li et al., [DiffCloth](https://arxiv.org/abs/2106.05306) | Real-to-sim identification and differentiable physics | A fast effective-parameter fit is an engineering result unless its accuracy, reliability and benefit are independently demonstrated. |
| Ru et al., [Can Real-to-Sim Approaches Capture Dynamic Fabric Behavior?](https://arxiv.org/html/2503.16310v1), 2025 | Different identification methods, five fabrics and unseen dynamic tasks | Static fit quality does not imply held-out dynamic transfer. E5's negative result is scientifically useful. |
| Blanco-Mulero et al., [Benchmarking the Sim-to-Real Gap in Cloth Manipulation](https://arxiv.org/html/2310.09543v2), RA-L 2024 | Real recorded cloth benchmark, multiple simulators, stability/runtime and gap measurements | A measured reality gap is already a research topic. The new result must connect it convincingly to this closed-loop transport task. |
| [PEGS](https://arxiv.org/abs/2406.10788), [GaussTwin](https://arxiv.org/html/2603.05108v1), [PhysTwin](https://arxiv.org/abs/2503.17973), [Cloth-Splatting](https://arxiv.org/abs/2501.01715), [Schulman et al.](https://rll.berkeley.edu/tracking/paper.pdf) | Visual tracking, physics-informed reconstruction or prediction/correction | A perception-corrected physics twin is not itself a new general concept. Compare the particular feedback interface and task evidence. |
| [Tian et al.](https://arxiv.org/abs/2503.11999), [Liu et al.](https://arxiv.org/abs/2606.24552), 2025-2026 | State estimation/dynamics and simulator-in-the-loop cloth control | Discuss learning-based alternatives without claiming outperforming them: the dataset contains no like-for-like implementation comparison. |
| [Yang et al.](https://arxiv.org/abs/2304.00194), [Lindemann et al.](https://arxiv.org/abs/2210.10254), [Angelopoulos & Bates](https://arxiv.org/abs/2107.07511) | Calibrated perception/control and finite-sample conformal inference | Exchangeability, calibration units and the target event matter. A pooled frame quantile does not inherit their guarantees. |

Additional broader transport work found includes *An Object Deformation-Agnostic
Framework for Human-Robot Collaborative Transportation* (T-ASE, DOI
10.1109/TASE.2023.3259162) and Zhou et al., *Enhancing Human-Robot Collaborative
Transportation of Deformable Objects using Multi-modal Reinforcement Learning and
Adaptive Admittance Control* (DOI 10.1016/j.aei.2025.103905). Publisher records
were found, but full text was not accessible here. Treat these as required
follow-up reading if comparing generality or human collaboration performance;
do not insert detailed methodological claims from secondary summaries.

## Citation corrections and things that are not errors

- Replace the unnamed 2025 RPI thesis with Burak Aksoy's full title, *A Unified
  Architecture and Control Framework for Safe and Collaborative Human-Robot
  Manipulation of Deformable Objects*. The [lab's doctoral alumni page](https://john-wen.com/people/alumni/doctoral-students)
  confirms the title and March 2025 date; the CORE link did not provide its text.
- Avoid abbreviated placeholder titles when exporting the final bibliography;
  retain author, exact title, version, venue/year and DOI/arXiv ID separately.
- Different-looking titles are not proof of fabrication: arXiv:2606.06627 is a
  cotraining paper whose appendix contains the TriHands triangulation/MANO
  pipeline; arXiv:2407.14649 contains HAGS. I checked the relevant full text.
  Likewise a CoRL 2024 paper can have a January 2025 arXiv posting.
- Gupta et al.'s wrinkle-detection reference is genuine. The publisher and DLR
  record agree; an inconsistent secondary bibliography initially suggested a
  different lead author. This is why primary metadata matters.
- Do not quote the observed human p95 as precise raw leader motion without
  checking the bag's unclamped hands: the current speed calculation uses the
  twin's recorded corner inputs after reach clamping.
- The official [RA-L call](https://www.ieee-ras.org/publications/ra-l/special-issues/current-special-issues/robot-manipulation-of-deformable-objects/)
  confirms 1 December 2026. The [FAQ](https://www.ieee-ras.org/publications/ra-l/faq/)
  permits six pages plus at most two paid pages, including references.

## Positioning decision

The most plausible contribution is an honest, reproducible systems evaluation
of a specific 2D sheet twin/control pipeline and the mismatch between filter
intent and measured outcomes. It is not a new general twin, new CBF theory,
validated composite manufacturing system, or demonstrated certified safety
method. A stronger methodological paper would need a concrete correction such
as an actuator/workspace-aware joint filter with held-out simulation evidence;
that would be a new simulation result, not retroactive hardware validation.
