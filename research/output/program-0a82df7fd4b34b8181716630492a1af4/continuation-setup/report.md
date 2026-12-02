# Lower measurement force: interrupted setup

Status: interrupted before the first calibration collection. No applied anchor result or production improvement is available.

Source revision: `76395fac528fc194dfb31eac4fc6274123f91448` (also recorded in [the frozen policy](policy-frozen.json)). The [raw artifact manifest](raw-artifact-manifest.json) records the verified checksums and scope of the preserved setup artifacts.

The authenticated worker hit an account usage limit. The human then requested handoff after pushing other commits. The manager cancelled the launcher, acknowledged the actor cancellation, and observed state=cancelled, returncode=130, cleanup=launcher_finally_completed. The exit file marks wall_expired=true as part of its cancellation path; this was not exhaustion of the100-minute scientific budget.

A frozen default/candidate harness, three declared worlds, preflight/socket outputs and a bounded1001-step-per-world motor probe were saved. They are partial setup, not reviewed calibration evidence. The budget ledger has no collection jobs or fit calls. Candidate patch changes only the isolated helper default5 to4; it has not been applied to production and its global machine scope needs review before adoption.

Do not automatically restart the cancelled attempt. Inspect current upstream changes and issue a fresh bounded continuation under the current workflow. New collection must use a fresh current-code paired baseline after reconciling source changes.

See policy-frozen.json, candidate.patch, harness/, evidence/ and budget-ledger.json. The previous guide-preload study remains a separately reviewed negative result.
