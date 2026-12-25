---
name: experiment-lookup
description: Find reusable hp-sim5 runs in local workspaces, research evidence and Google Drive; inspect or share their artifacts.
---

```sh
.venv/bin/python scripts/hp_sim5_run.py artifacts find --machine hangprinter_4 bootstrap
```

For local runs, inspect the returned `metadata_path` and nearby inputs, `spec.json` and reports. For stored runs, use `artifacts --store URI manifest ID` and `get ID DEST --file spec.json` (or another listed file). Match source revision, parameters, inputs and solver before comparing results. Dirty runs may need the original patch. Useful failed and partial runs are evidence too.

The [portable runner guide](../../../human_docs/simulation-infrastructure.md#find-inspect-and-retain-runs) explains storage, upload, sharing, filters and authentication. Reports cite reusable run IDs, paths and checksums rather than duplicating payloads.

For `raw-evidence.json`, [restore from your own Drive](../../../research/README.md#keep-the-evidence). Ask the owner for a selected handoff if private evidence is unavailable.
