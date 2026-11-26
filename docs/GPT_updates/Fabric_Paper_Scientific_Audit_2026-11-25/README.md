# Fabric paper scientific audit - Revision 2, 25 November 2026

Start with [REPORT.md](REPORT.md). It contains the conclusion, changes, remaining
work and decision options.

- [Time-resolved review protocol](moment_review_protocol.md)
- [Recording inventory and interval/exclusion/calibration review forms](review/)
- [Revised claims and abstract](revised_claims.md)
- [Corrected analysis protocol](analysis_protocol_addendum.md)
- [Literature comparison and source audit](literature_review.md)
- [133-source verification notes](source_verification_notes.csv)
- [Regenerated audit tables](results/)
- [Apply-ready oarbots patch](oarbots_scientific_corrections.patch)
- [Staged oarbots files](oarbots_updates/)
- [Independent human contact label form](human_contact_review.csv)
- [Audit code](audit_code/)

The oarbots patch is staged and validated, not applied. The source repository
was read-only in this session. Raw data and existing simulation work were preserved.
The patch's new GPU prediction modes still require full-stack validation.

Contact-review images are in the original analysis work folder `paper/a1/images/`
and anonymized sheets in `paper/a1/sheets/`. Keep the key and provisional labels
hidden from independent reviewers. The blank CSV preserves anonymized IDs.

Revision 2 incorporates the operator's clarification: evaluate each moment under
its active modules, tracking, grasp topology and available authority; distinguish
infeasible boundary motion and protection-priority trade-offs from algorithmic
failure. Guard-off slips are intentional ablation outcomes. Material calibration
is directional (overly extensible or overly stiff-bending twin); shear is outside
scope. Existing numerical results are historical until the interval review is
completed. The forms contain no invented reviewed labels or success rates.

Run the review-form preparation script only into a new directory; it refuses to
overwrite reviewer annotations. Copies in `audit_code/` document the repository
scripts; the patch-preparation script expects its original `tools/` location.
