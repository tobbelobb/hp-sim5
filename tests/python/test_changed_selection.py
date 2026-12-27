from scripts.test_changed import affected, boundary_suites


def test_selection_follows_imports_path_mentions_and_fixtures():
    sources = {
        'autocal/core.py': '',
        'autocal/fit.py': 'from . import core',
        'autocal/tests/test_fit.py': 'from autocal.fit import solve',
        'scripts/tool.py': '',
        'tests/python/conftest.py': '',
        'tests/python/test_tool.py': "run(['scripts/tool.py'])",
        'tests/python/test_player.py': "run(['node', 'scripts/player.mjs'])",
        'tests/python/test_other.py': 'import json',
    }

    def tests(*changed):
        return {path.rpartition('/')[2] for path in affected(changed, sources) if '/test_' in path}

    assert tests('autocal/core.py') == {'test_fit.py'}
    assert tests('scripts/tool.py') == {'test_tool.py'}
    assert tests('scripts/player.mjs') == {'test_player.py'}
    assert tests('tests/python/conftest.py') == {'test_tool.py', 'test_player.py', 'test_other.py'}
    assert tests('README.md') == set()


def test_solver_and_firmware_changes_cross_compiled_boundaries():
    assert boundary_suites(['hp_kinematics/include/physics_state.h']) == ['test:portable']
    assert boundary_suites(['src/wasm/cable_solver/src/engine.rs']) == ['test:invariants', 'test:journey']
    assert boundary_suites(['autocal/range_model.py']) == ['test:invariants']
    assert boundary_suites(['machines/catalog.json', 'scripts/compile_gcode.py']) == ['test:journey']
    assert boundary_suites(['README.md']) == []
