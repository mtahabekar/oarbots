# Moment-review forms

Protocol: [docs/fabric-moment-review-protocol.md](../../../docs/fabric-moment-review-protocol.md). Blank forms from the
25 Nov audit package, seeded by `fabric_run.sh paper review seed` (2026-11-25). Blank or `unknown` means unknown, never
healthy or disabled. Never re-run `seed` over these forms.

How each form was filled (`fabric_run.sh paper review status` counts them):

| Form | Rows | Filled by |
| --- | --- | --- |
| `interval_review.csv` | 90 per-recording coverage rows | `paper coverage apply` (log_derived): every condition axis summarised; the intervals themselves are in `results/paper/coverage/intervals.csv` |
| | 3 guard-off coverage rows, 19 span-exceedance rows | Operator, 25 Nov evening (`reviewed`): stretch limit violated, a Blue-side grip lost, run stopped within 5-10 s; loss time not located |
| | 29 contact-episode rows | `paper walls apply` (operator's rule, `reviewed`): workspace walls, guard and speed at the contact frames; twin error kept as a concurrent cause; "unavoidable" stays `log_consistent` |
| `exclusion_ledger.csv` | 8 | `paper review resolve`: decisions from the 21 Nov lab log and protocol §6, with each record's commanded exposure from the coverage; live_202451 kept (its "96 % grip missing" was idle time) |
| `calibration_case_review.csv` | 4 | `paper review resolve`: eligibility by the rule fixed before looking (a4 directional); D3 and combined are robustness cases |
| `run_inventory.csv` | 90 | `paper review resolve`: inclusion from the catalogue and the ledger; the 17 development recordings outside the catalogue are outside the paper's scope |

`log_derived` and `log_seed` rows are machine-written and may be rewritten by these steps; rows a person reviewed are
never overwritten (only their blank or unknown fields are filled). Contact is reported from depth only (operator,
25 Nov): the A1 visual-label form in the audit package stays blank by decision.
