# Research record

Objective: Start an interactive HP4 simulation session. The only preserved
artifact is a failed native-world startup manifest: it reports a stale native
physics build and no simulation steps. This is setup-failure evidence, not a
physics result.

Source revision: unavailable in the saved manifest. The failure record contains
scene/configuration hashes but no Git revision or solver source hash; assigning a
commit would be unsupported.

Evidence: [`native/3cf14f631e0046cc9d99c336fe4f718d/manifest.json`](native/3cf14f631e0046cc9d99c336fe4f718d/manifest.json)
records `status: failed` and the stale-build error. No source revision or
simulation output was preserved. A fresh run would be required to test a
research hypothesis.
