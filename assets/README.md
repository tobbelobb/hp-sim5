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

## Working with a slim checkout

The test download omits most prints. Use `--group commands` before running the
browser demos or either production build. Both site builds fetch and verify
these assets before publishing. They serve compressed `.can.gz` presets. Local development uses `.can` files. The fetcher leaves modified files alone and
fails if their bytes differ. Back up any changes before using `--force`.
A filter selects files to extract from a whole archive. A filter matching
nothing fails. Use Python 3.11 or later.

The editable website is in [tobben/hangprinter-org](https://gitlab.com/tobben/hangprinter-org)
on `master`. Keep that checkout next to hp-sim5 for homepage tests and
`./deploy-hangprinter-org.sh`. The latter publishes the simulator directories.
For website content, edit and publish from the website checkout itself.
The Drive group `hangprinter-org` is an archival snapshot only.

## Research and recovery

For a link to a missing file under `research/output/`, restore by directory
name. For example, with Google Drive access configured as in the
[simulation infrastructure guide](../human_docs/simulation-infrastructure.md), run

```sh
.venv/bin/python scripts/fetch_assets.py --group research-raw --filter session-2026-12-08 --cache-dir output/assets
.venv/bin/python scripts/fetch_assets.py --group research-raw --filter session-2026-12-08 --cache-dir output/assets --check
```

Offline checks of Drive groups compare against the SHA-256 pinned archive
in the cache. Public groups have per-file hashes in Git and need no cache.
To audit report links against the complete archive without unpacking it,
run `.venv/bin/python tests/python/test_research_corpus.py --archive output/assets/research-output-raw-evidence-2026-12-25.tar.gz`.
The default audit sees only evidence included in the checkout's Git inventory.

New investigations use [personal evidence backups](../research/README.md#keep-the-evidence).
The historical Drive archive requires access from its owner. Signing in to
your own Drive does not grant that access.

The December 25 rewrite changed commit IDs. Keep original IDs in reports and
use them with [archived comparisons](../human_docs/verify-change.md). When
updating an old checkout, preserve local work first. Clone the rewritten
`main` separately and port local changes selectively. Merging old history
would bring the removed objects back. Use `git clone --single-branch` for
a smaller checkout when published history branches are unnecessary.

For original source revisions, the private Drive store `gdrive://hp-sim5-artifacts`
has experiment `repo-backup-pre-slim-2026-12-25` with the full Git bundle,
`refs.txt` and `head.txt`. From the backup directory on a mounted Drive,
check the bundle and recover into a **separate** directory on local disk.
The original main tip was `7387b38afdd96b33505e8abb03246d6554a68721`.

```sh
bundle="$PWD/hp-sim5-pre-slim-2026-12-25.bundle"
echo "c3602451c01d845c5ed5509d42612e7b9abf497da1b1b9460beecc6adc32e015  $bundle" | sha256sum --check
git clone --branch main "$bundle" "$HOME/hp-sim5-pre-slim"
```
