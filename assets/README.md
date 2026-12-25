# Externalized bulk assets

Bulk generated artifacts and raw research dumps are stored outside Git in content-addressed archives pinned by SHA-256 in [manifest.json](manifest.json), following the same pattern as [DaRUS datasets](../ai_docs/externally_captured_reference_data/README.md).

## Restore assets

```sh
# Minimal command fixtures required by CI and local unit/physics tests (~3 MiB)
.venv/bin/python scripts/fetch_assets.py --group ci

# Full RepRapFirmware CAN and Klipper MCU command streams
.venv/bin/python scripts/fetch_assets.py --group commands

# Archived raw research dumps from Google Drive (requires Drive ADC)
.venv/bin/python scripts/fetch_assets.py --group research-raw
.venv/bin/python scripts/fetch_assets.py --group research-raw --filter session-2026-12-08

# List available groups and local verification status
.venv/bin/python scripts/fetch_assets.py --list
.venv/bin/python scripts/fetch_assets.py --check --group ci
```

`scripts/setup_checkout.sh` automatically restores `--group ci`. GitHub Actions workflows restore `--group ci` from GitHub Releases without requiring Drive credentials.
