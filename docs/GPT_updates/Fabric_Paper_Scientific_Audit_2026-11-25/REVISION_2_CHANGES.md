# Revision 2 - operator-context update

Requested by Taha Bekar on 25 November 2026.

| Topic | Previous interpretation | Revised treatment |
| --- | --- | --- |
| CBF-on adverse outcome | Whole-record contact counts could be read as CBF failure counts | Explicitly disallowed; assess human inputs, active protections and authority at the event time |
| Evaluation unit | Whole-record summaries dominated the narrative | Full timeline and multi-label intervals are primary for behavior; recording/session/fit clusters remain for uncertainty |
| Infeasible human pull | Generic relaxation/limiting association | Dedicated category with operator/log/model/geometric evidence levels; separate from algorithm failure |
| Span versus clearance | Pooled layer comparison | Describe competing constraints and protection priority at each moment |
| Guard-off slips | Unstratified guard-off trajectories | Intentional ablation, slip onset and post-slip topology are distinct intervals |
| Invalid or short records | Existing frozen exclusions | Complete inventory and evidence-based interval/record exclusion ledger; short meaningful events can still be useful |
| Warm-up | All-E5 pooled trajectory score treated as the overall verdict | Directional stretch and bend eligibility before fitting; D3/combined robustness and uninformative controls separate |
| Bending terminology | “Increase bending” potentially ambiguous | Increase deformation generally means lower bending stiffness; retain solver convention |
| Shear | Appeared in historical identification discussion | Removed from primary identification claims; fixed settings preserved |
| Paper framing | Primarily an evaluation of twin transfer limits | Integrated collaborative 2D manipulation system with effective calibration, avoidance and span protection, with an operating-envelope evaluation |

New files: `moment_review_protocol.md`, `review/run_inventory.csv`,
`review/interval_review.csv`, `review/exclusion_ledger.csv`,
`review/calibration_case_review.csv`, `review/preparation_status.json` and
`tools/prepare_fabric_moment_review.py` in the repository (`audit_code/` copy in
the package). The complete inventory contains 90 data directories; none has
received invented moment labels in this revision.

Updated files: report, claims, protocol, package README and patch generator.
The regenerated `oarbots` patch now covers 16 files, remains unapplied, and passes
the application check. Prior numerical outputs are preserved. The revision does
not recalculate conditional CBF performance or directional fit success before
the manual/evidence review.
