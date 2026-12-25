# Portable simulation runner

`scripts/hp_sim5_run.py` runs experiments locally or on Google Colab and preserves reusable artifacts. It uses portable experiment specifications, isolated RRF services and headless physics worlds, with local or remote execution and durable artifact storage. Implementation: [`src/python/hp_sim5_sim/`](../src/python/hp_sim5_sim/). For live conversational experiments, see [research tools](../research/README.md).

The native solver is the default; `HP_SIM5_PHYSICS_SOLVER=native|wasm` selects it explicitly without silent fallback. Colab runs the full experiment inside the VM, not over a per-command internet connection. Colab VMs have no Rust toolchain: the runner ships a portable `physics.node`, probes it on the VM and sets `HP_SIM5_NATIVE_ENGINE` to it, so headless runs load it instead of rebuilding. Experiments inherit `HP_SIM5_NATIVE_ENGINE` and `HP_SIM5_WASM_PATH` from the scheduler, and a spec's `env` overrides them.

For a batch of Autocal or sweep jobs with identical spec environments, the first job that needs each simulator artifact builds it. Other jobs verify the output digest before reuse. On Colab, ordinary sweep and Autocal batches leave firmware compilation to this scheduler. The first build counts toward the experiment timeout. Batches containing custom commands still prepare a standalone executable at VM startup. Explicit artifact overrides still take precedence. Keep sources fixed during a batch. A new batch checks the build inputs again. Mixed command batches and differing environments use independent preparation.

## Run experiments

```sh
.venv/bin/python scripts/hp_sim5_run.py doctor
.venv/bin/python scripts/hp_sim5_run.py run \
  --backend local --kind autocal --machine hangprinter_3 \
  --recording-mode events --summary 'HP3 autocal baseline'
.venv/bin/python scripts/hp_sim5_run.py batch experiments.json \
  --backend colab --high-mem --workers 6 \
  --store gdrive://hp-sim5-artifacts --output batch-results.json
```

`--output` writes full JSON and prints a concise result summary; `--summary`, `--quiet` and `--full` control stdout. Use `--summary` and `--tag` on single runs, or `metadata.summary` and `tags` in batch specs. Results default to `output/experiments/`; `--keep-scratch` retains working files and `--discard` is for throwaway checks.

## Find, inspect, and retain runs

```sh
.venv/bin/python scripts/hp_sim5_run.py artifacts find --machine hangprinter_4 bootstrap
.venv/bin/python scripts/hp_sim5_run.py artifacts --store gdrive://hp-sim5-artifacts find bootstrap
.venv/bin/python scripts/hp_sim5_run.py artifacts --store gdrive://hp-sim5-artifacts manifest exp-001 --summary
.venv/bin/python scripts/hp_sim5_run.py artifacts --store gdrive://hp-sim5-artifacts \
  get exp-001 ./restored/exp-001 --file spec.json
.venv/bin/python scripts/hp_sim5_run.py artifacts --store gdrive://hp-sim5-artifacts \
  push exp-001 path/to/run_dir --machine hangprinter_4 --summary 'Observed result and condition'
```

`find` searches local run manifests and recognized research evidence, the active session and the default Drive store when credentials are available. Filters: `--machine`, `--kind`, `--status`, `--tag`, `--revision` (SHA or prefix), text terms. `--local-only`, `--store`, `--also-store` and `--path` select search locations. `list` lists packages in one store. Inspect `metadata_path` or fetch `spec.json` for exact inputs; omit `--summary` on `manifest` for the full file list and checksums.

| Storage URI | Purpose |
| --- | --- |
| `local:///path/to/store` | Local store (relative `local://output` resolves from working directory) |
| `drivemount:///content/drive/MyDrive/hp-sim5-artifacts` | Mounted Drive |
| `gdrive://hp-sim5-artifacts` | Folder in the authenticated user’s My Drive |

New runs record the Git revision, dirty status, spec, outcome and available metrics. Headless manifests include available scene, firmware and solver hashes. Retain inputs or a patch if the revision alone cannot reproduce a run. Reuse run IDs and file checksums in reports; use a distinct ID for distinct runs. Legacy local aliases preserve historical evidence paths and should remain usable.

## Persistence and failure recovery

Colab normally transfers results via the local host without passing Drive credentials to the VM. `--direct-drive` with a Drive store uses a short-lived access token, not a refresh token or client secret; it is removed before experiments spawn.

Successful `recording_mode=none` uploads omit bulky event traces and matplotlib caches while retaining datasets, manifests, logs and scene inputs. Failures, other recording modes, or `metadata.keep_events_log=true` retain the event log. Upload failures preserve the local copy under `output/upload-pending/` or scratch with `upload_pending.json` and retry instructions. Interrupted Colab batches attempt to rescue completed and partial results before shutdown. Failed shutdown raises `ColabShutdownError`, retaining session details and a manual stop command; verify the VM has stopped. Preserve the only copy of useful results.

For a custom job, use `.venv/bin/python scripts/hp_sim5_run.py colab-download -s SESSION REMOTE LOCAL`. The download waits for a missing file and can resume with `colab-download LOCAL`. Publish custom archives under their final name after writing them.

## Google Colab & Drive Authentication

Install the official CLI: `uv tool install google-colab-cli`. Colab ADC and Google Drive use standard Google Application Default Credentials (`GOOGLE_APPLICATION_CREDENTIALS` or `~/.config/gcloud/application_default_credentials.json`).

```sh
gcloud auth application-default login --scopes=\
openid,\
https://www.googleapis.com/auth/cloud-platform,\
https://www.googleapis.com/auth/userinfo.email,\
https://www.googleapis.com/auth/colaboratory,\
https://www.googleapis.com/auth/drive.file
```

For Drive API quota with user ADC, configure a project with Drive enabled:

```sh
gcloud config set project PROJECT_ID
gcloud config set billing/quota_project PROJECT_ID
gcloud auth application-default set-quota-project PROJECT_ID
gcloud services enable drive.googleapis.com
.venv/bin/python scripts/hp_sim5_run.py doctor
```

See `src/python/hp_sim5_sim/interfaces.py`, `runner.py`, `colab.py` and `storage.py` for experiment, scheduling and storage contracts.
