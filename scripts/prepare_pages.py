"""Assemble the Vite site and dashboard, then check the exact files going to Pages."""
import argparse
import gzip
import hashlib
import json
from pathlib import Path
import shutil

ROOT = Path(__file__).resolve().parents[1]
MIRROR = ('', 'FAQ/', 'about/', 'doc/', 'doc/v3/', 'doc/v4/', 'donate/',
          'gitlab-contribution-guide/', 'homing/', 'newsletter/', 'resources/', 'status/')


def redirect(path, target):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(f'<!doctype html><meta charset="utf-8"><title>Hangprinter</title>\n'
                    f'<link rel="canonical" href="{target}"><meta http-equiv="refresh" content="0;url={target}">\n'
                    f'<script>location.replace("{target}"+location.search+location.hash)</script>\n'
                    f'<a href="{target}">Continue to Hangprinter</a>\n')


def assemble(site, dashboard):
    if not dashboard.stat().st_size:
        raise ValueError('Empty physics dashboard')
    (site / 'physics').mkdir(parents=True, exist_ok=True)
    shutil.copyfile(dashboard, site / 'physics/index.html')
    shutil.copyfile(ROOT / 'physics/dashboard.html', site / 'physics/dashboard.html')
    redirect(site / 'index.html', './hp-sim-3d/')
    for page in MIRROR:
        redirect(site / 'hangprinter-org' / page / 'index.html', 'https://hangprinter.org/' + page)


def verify(site, groups):
    for entry in ['hp-sim-3d/index.html', 'example_apps/js/flipper/index.html',
                  'hp4-autocal-bias/index.html', 'tests/parity3d/collection.html',
                  'gcode/clay_chair.gcode', 'HP_clay_nice_background_w_logo.png',
                  'physics/index.html', 'physics/dashboard.html', 'wasm/cable_solver.wasm']:
        if not (site / entry).stat().st_size:
            raise ValueError(f'Empty page or runtime: {entry}')
    count = 0
    for group in ('rrf-can', 'mcu'):
        for item in groups[group]['files']:
            path = site / Path(item['path']).relative_to('public')
            if group == 'rrf-can':
                if path.exists():
                    raise ValueError(f'Uncompressed CAN file: {path}')
                stream = gzip.open(str(path) + '.gz', 'rb')
            else:
                stream = path.open('rb')
            with stream:
                if hashlib.file_digest(stream, 'sha256').hexdigest() != item['sha256']:
                    raise ValueError(f'Preset digest mismatch: {path}')
            count += 1
    total = 0
    for path in site.rglob('*'):
        if path.is_symlink() or path.name.startswith('.'):
            raise ValueError(f'Unexpected symlink or hidden file: {path}')
        if path.is_file():
            total += path.stat().st_size
    # Leave room for tar headers and future changes below the published 1 GB limit.
    if total > 990_000_000:
        raise ValueError(f'Pages site too large: {total:,} bytes')
    print(f'Pages site: {total:,} bytes, {count} verified print presets')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('dashboard', type=Path)
    args = parser.parse_args()
    dist = ROOT / 'dist'
    assemble(dist, args.dashboard)
    verify(dist, json.loads((ROOT / 'assets/manifest.json').read_text())['groups'])
