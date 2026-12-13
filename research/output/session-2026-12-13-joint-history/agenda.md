# Joint Autocal follow-up

Investigate the 72-pose reeved HP5 stress refusal from PR #205. Preserve the observation contract and validation thresholds. Evaluate errors in the convention frame. Never score only the final prefix if an earlier one would have passed.

* Test whether the sequence of load changes and changing free length predicts errors on held-out paths. Compare with a fixed stretch multiplier, electrical phase alone and a running peak.
* Test whether motor phase explains periodic errors without consuming too many independent constraints. Check estimation and validation on uncorrupted data and adverse measurements.
* Test generalization on six new closed-loop scenes, including three reeved geometries. Keep the scores sealed during development. Distinguish acquisition failures from estimator refusals.

## Outcome

* The [same-recording tests](evidence/sensitivity.jsonl) favor accumulating strain changes at the active length. Motor phase helped after adding that history.
* The unrestricted fit absorbed two static faults. The [restricted refit](evidence/static.jsonl) caught both. A shared scale error is still unobservable in these tests.
* Opening the first six comparisons exposed a second problem with rejected upper line lengths. Two additional paired scenes followed the planner revision. The [report](report.md) separates development, retests and new comparisons.
* Further evidence needs independent dimensional references and multi-session hardware recordings. No change to the observation contract or default mode.
