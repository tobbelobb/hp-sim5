"""Parsers for declared machine definitions (RRF config, Klipper cfg, USD scene)."""
import configparser
import json
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[5]
CATALOG = json.loads((ROOT / 'machines/catalog.json').read_text())
LABELS = 'ABCDIJKLO'


def rrf(path):
    """Return {('M666','U'): '2:2:2:4', ...} plus anchors, last definition wins (as RRF executes)."""
    out, anchors = {}, {}
    for raw in (ROOT / path).read_text().splitlines():
        line = raw.split(';')[0].strip()
        if not line:
            continue
        toks = line.split()
        cmd = toks[0]
        for tok in toks[1:]:
            key, val = tok[0], tok[1:]
            if cmd == 'M669' and re.fullmatch(r'[-+\d.]+:[-+\d.]+:[-+\d.]+', val) and key in LABELS:
                anchors[key] = tuple(map(float, val.split(':')))
            else:
                out[(cmd, key)] = val
    return out, anchors


def floats(v):
    return [float(x) for x in v.split(':')] if v is not None else None


def klipper(path):
    cp = configparser.ConfigParser(inline_comment_prefixes=('#', ';'), strict=False)
    cp.read(ROOT / path)
    printer = dict(cp['printer'])
    steppers = {}
    for sec in cp.sections():
        if sec.startswith('stepper_'):
            steppers[sec[8:].upper()] = dict(cp[sec])
    return printer, steppers


def klist(v):
    return [float(x) for x in v.split(',')] if v is not None else None
