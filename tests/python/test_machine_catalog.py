import json
from pathlib import Path
import re
import sys

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

import machines


def _manifest_asset_paths():
    manifest_path = ROOT / 'assets/manifest.json'
    if not manifest_path.is_file():
        return set()
    manifest = json.loads(manifest_path.read_text(encoding='utf-8'))
    paths = set()
    for group in manifest.get('groups', {}).values():
        for entry in group.get('files') or ():
            if entry.get('path') and len(entry.get('sha256', '')) == 64:
                paths.add(entry['path'])
    return paths


def test_catalogued_files_exist():
    manifest_paths = _manifest_asset_paths()
    for scene in machines.CATALOG['scenes']:
        assert (ROOT / scene).is_file(), scene
    for entry in machines.CATALOG['machines']:
        local_required = [entry['scene'], entry['rrf_config'], entry['klipper_config']]
        external_ok = []
        for gcode, compiled in entry['compiled_commands'].items():
            local_required.append(gcode)
            external_ok.extend(compiled.values())
        external_ok.extend(entry.get('reference_replay', {}).get('streams', {}).values())
        for path in local_required:
            assert (ROOT / path).is_file(), f'{entry["name"]}: {path}'
        for path in external_ok:
            assert (ROOT / path).is_file() or path in manifest_paths, (
                f'{entry["name"]}: {path} missing from disk and assets/manifest.json'
            )


def test_names_and_nicknames_are_unique():
    names = [name.lower() for entry in machines.CATALOG['machines'] for name in [entry['name'], *entry['nicknames']]]
    assert len(names) == len(set(names))


def test_scene_identity_resolves_to_its_catalogue_defaults():
    for path, settings in machines.CATALOG['scenes'].items():
        identity = re.search(r'custom string machine:catalog = "([^"]+)"', (ROOT / path).read_text())
        assert identity, path
        assert machines.machine(identity[1])['scene'] == path
        count = settings.get('physics_substeps', 1)
        assert isinstance(count, int) and 1 <= count <= 16
        # The cable solver chooses its own correction limit; scenes only set the timestep split.
        assert set(settings) <= {'name', 'machine_type', 'physics_substeps'}, path


def test_catalogued_collector_types_are_accepted_by_the_dataset_schema():
    schema = json.loads((ROOT / 'autocal/schemas/sweep_dataset.schema.json').read_text())
    supported = set(schema['properties']['machine_type']['enum'])
    assert {scene['machine_type'] for scene in machines.CATALOG['scenes'].values()
            if 'machine_type' in scene} <= supported


def test_each_scene_has_one_machine_per_line_layering_choice():
    for scene in machines.CATALOG['scenes']:
        variants = sorted(entry['line_layering'] for entry in machines.CATALOG['machines'] if entry['scene'] == scene)
        # COPacabana's lab drums have zero line width and use flattening instead of buildup.
        assert variants == ([False] if scene == 'public/usd_scenes/copacabana.usda' else [False, True]), scene
    assert {entry['scene'] for entry in machines.CATALOG['machines']} == set(machines.CATALOG['scenes'])


def test_lookup_is_case_insensitive_and_switches_line_layering():
    hp3 = machines.machine('HP3')
    assert hp3['name'] == 'Hangprinter version 3 without line layering'
    assert machines.machine(hp3['name'].upper()) is hp3
    layered = machines.line_layering_variant(hp3, True)
    assert layered['scene'] == hp3['scene'] and layered['rrf_config'] == 'RRF/run/vsd/sys/config_hp3_w_line_layers.g'
    assert machines.machine('skycam')['scene'] == 'public/usd_scenes/four_high_anchors.usda'
    with pytest.raises(ValueError, match='Unknown machine'):
        machines.machine('hp9')


def _rrf_m666(text):
    """Last value list of each M666 letter in an RRF config (comments stripped)."""
    values = {}
    for line in text.splitlines():
        code = line.split(';')[0].strip()
        if re.match(r'M666\b', code):
            for letter, value in re.findall(r'\b([A-Z])([-+\d.:eE]+)', code[4:]):
                values[letter] = [float(part) for part in value.split(':') if part]
    return values


def _klipper_sections(path):
    import configparser
    parser = configparser.ConfigParser(inline_comment_prefixes=('#', ';'), strict=False)
    parser.read_string((ROOT / path).read_text())
    return parser


def _per_anchor(values, count, default):
    values = list(values) if values else [default]
    return values + [values[-1]] * (count - len(values))


FIRMWARE_PAIRS = sorted({(entry['rrf_config'], entry['klipper_config']) for entry in machines.CATALOG['machines']})


@pytest.mark.parametrize('pair', FIRMWARE_PAIRS, ids=lambda pair: Path(pair[1]).name)
def test_paired_firmware_paths_share_nominal_geometry(pair):
    """Check nominal controllers only. The physical scene can intentionally differ."""
    rrf_path, klipper_path = pair
    rrf = (ROOT / rrf_path).read_text()
    m666 = _rrf_m666(rrf)
    klipper = _klipper_sections(klipper_path)
    labels = machines.anchor_axes(rrf)
    assert len(labels) == len(m666['R'])
    commands = ' '.join(line.split(';')[0] for line in rrf.splitlines() if line.startswith('M669 '))
    for index, label in enumerate(labels):
        coords = re.search(rf'\b{label}([-+\d.]+:[-+\d.]+:[-+\d.]+)', commands)
        section = klipper['stepper_' + 'abcdefgh'[index]]
        xyz = [float(section['anchor_' + axis]) for axis in 'xyz']
        assert xyz == pytest.approx([float(x) for x in coords[1].split(':')], abs=1e-6), label
    for letter, key, default in [('N', 'winch_lines_per_axis', 1), ('Y', 'winch_guy_wire_lengths', 0)]:
        values = [float(x) for x in klipper['printer'].get(key, str(default)).split(',')]
        assert _per_anchor(values, len(labels), default) == pytest.approx(
            _per_anchor(m666.get(letter), len(labels), default)), key


@pytest.mark.parametrize('pair', FIRMWARE_PAIRS, ids=lambda pair: Path(pair[1]).name)
def test_klipper_spools_match_the_paired_rrf_config(pair):
    """Both firmwares of a catalogued machine must pay out the same line per motor turn.

    RRF: 2*pi*R * L/H / U mm per motor revolution (M666 R, L motor teeth, H spool teeth,
    U mechanical advantage). Klipper: rotation_distance / gear_ratio, so its drum radius
    is rotation_distance*MA/(2*pi) at the spool when gear_ratio carries the teeth.
    """
    import math
    rrf_path, klipper_path = pair
    m666 = _rrf_m666((ROOT / rrf_path).read_text())
    klipper = _klipper_sections(klipper_path)
    steppers = sorted(s for s in klipper.sections() if len(s) == 9 and s.startswith('stepper_'))
    count = len(steppers)
    assert count == len(m666['R']), f'{klipper_path}: {count} steppers, RRF M666 R has {len(m666["R"])}'
    printer = klipper['printer']
    klipper_ma = _per_anchor([float(v) for v in printer.get('winch_mechanical_advantage', '1').split(',')], count, 1)
    radii, motor_teeth, spool_teeth, rrf_ma = (_per_anchor(m666.get(k), count, d)
                                               for k, d in (('R', None), ('L', 1), ('H', 1), ('U', 1)))
    assert klipper_ma == pytest.approx(rrf_ma), f'{klipper_path}: mechanical advantage differs from {rrf_path}'
    assert float(printer.get('winch_buildup_factor', '0')) == pytest.approx(m666.get('Q', [0])[0], abs=1e-6), \
        f'{klipper_path}: buildup factor differs from {rrf_path}'
    for index, name in enumerate(steppers):
        section = klipper[name]
        assert name == 'stepper_' + 'abcdefgh'[index]
        gear_ratio = 1.0
        for stage in filter(None, (part.strip() for part in section.get('gear_ratio', '').split(','))):
            driven, driving = (float(x) for x in stage.split(':'))
            gear_ratio *= driven / driving
        klipper_mm_per_turn = float(section['rotation_distance']) / gear_ratio
        rrf_mm_per_turn = 2 * math.pi * radii[index] * motor_teeth[index] / spool_teeth[index] / rrf_ma[index]
        klipper_radius = float(section['rotation_distance']) * klipper_ma[index] / (2 * math.pi)
        # 1e-4 tolerates the rounded 246.20 of the layered HP3 config (0.0014 %).
        assert klipper_mm_per_turn == pytest.approx(rrf_mm_per_turn, rel=1e-4), (
            f'{klipper_path} {name}: drum radius {klipper_radius:.4f} mm (gear ratio {gear_ratio:g}), '
            f'{rrf_path}: M666 R {radii[index]} mm (L/H {motor_teeth[index]:g}/{spool_teeth[index]:g})')


@pytest.mark.parametrize('klipper_path', sorted({entry['klipper_config'] for entry in machines.CATALOG['machines']}))
def test_klipper_step_pins_follow_the_simulator_pin_convention(klipper_path):
    """The upload path maps step pins to spools (integrations/klipper/klipperFirmwareModel.js):
    anchor i steps on gpio(3*i) and drives spool ABCDIJLO[i]; the extruder steps on gpio24."""
    klipper = _klipper_sections(klipper_path)
    steppers = sorted(s for s in klipper.sections() if len(s) == 9 and s.startswith('stepper_'))
    pin = lambda section: klipper[section]['step_pin'].rsplit('/', 1)[-1]
    assert [pin(name) for name in steppers] == [f'gpio{3 * i}' for i in range(len(steppers))]
    assert pin('extruder') == 'gpio24'


def test_sweep_profiles_cover_each_machine_type_once():
    from autocal.sweep_types import MachineType

    types = [t for profile in machines.CATALOG['sweep_profiles'] for t in profile['machine_types']]
    assert sorted(types) == sorted(t.value for t in MachineType)
    assert set(types) == {s['machine_type'] for s in machines.CATALOG['scenes'].values() if 'machine_type' in s}


@pytest.mark.parametrize('name', machines.SWEEP_PROFILES)
def test_autocal_topology_and_firmware_selection(name, monkeypatch):
    from autocal._autocal_common import _normalize_machine_type, _resolve_sim_config
    from autocal.sweep_types import MachineConfig, MachineType

    nominal = machines.machine(name)
    assert not nominal['line_layering'] and machines.scene(nominal)['machine_type'] == name
    config = MachineConfig.from_type(MachineType(name))
    assert 2 <= config.dimensions <= 3 and config.dimensions < config.num_anchors
    anchors = set(range(config.num_anchors))
    assert set(config.carrying_anchors) <= set(config.must_be_fixed_anchors) <= anchors
    assert set(config.fixed_anchor_delta_bounds) <= anchors
    for firmware in ('klipper', 'rrf'):
        monkeypatch.delenv(f'AUTOCAL_{firmware.upper()}_SIM_CONFIG', raising=False)
        for layered in (False, True):
            entry = machines.line_layering_variant(nominal, layered)
            expected = entry[f'{firmware}_config']
            assert len(machines.anchor_axes((ROOT / entry['rrf_config']).read_text())) == config.num_anchors
            for alias in nominal['nicknames']:
                assert _normalize_machine_type(alias.upper()) == name
                selected = _resolve_sim_config(machine_type=alias, firmware=firmware, layering=layered)
                assert ('RRF/run/vsd/' if firmware == 'rrf' else '') + selected == expected
        assert _resolve_sim_config(machine_type=name, firmware=firmware, config='override') == 'override'
