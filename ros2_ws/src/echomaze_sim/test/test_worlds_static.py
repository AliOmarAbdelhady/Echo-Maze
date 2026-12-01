"""Every wall/obstacle in every sim world must be STATIC (a dynamic wall drifted ~140 mm after set_pose and invalidated the end-wall tests).

Static check over: package worlds, diagnostics worlds, E2E generated mazes under logs/maze (when present) and a freshly generated
world from tools/gen_maze_world.py. The runtime 'pose unchanged after 5 s' check needs Gazebo: diagnostics/check_wall_drift.py.
"""
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[4]
PKG = ROOT / 'ros2_ws/src/echomaze_sim'


def world_files():
    files = sorted((PKG / 'worlds').glob('*.sdf')) + sorted((PKG / 'diagnostics/worlds').glob('*.sdf'))
    files += sorted((ROOT / 'logs/maze').glob('*.sdf')) if (ROOT / 'logs/maze').is_dir() else []
    return files


def audit(sdf_path):
    problems = []
    root = ET.parse(sdf_path).getroot()
    for world in root.iter('world'):
        for child in world:
            if child.tag == 'model':
                name = child.get('name')
                static = (child.findtext('static') or '').strip().lower()
                if static != 'true':
                    problems.append(f'{sdf_path.name}: model {name!r} is not <static>true</static> (static={static!r})')
                for link in child.iter('link'):
                    if link.find('gravity') is not None:
                        problems.append(f'{sdf_path.name}: model {name!r} has a link-level <gravity> (dynamic-body leftover)')
                if child.find('gravity') is not None:
                    problems.append(f'{sdf_path.name}: model {name!r} has a model-level <gravity> element (not valid SDF, dynamic-body leftover)')
            elif child.tag == 'include':
                uri = (child.findtext('uri') or '')
                if uri != 'model://echomaze_robot':
                    problems.append(f'{sdf_path.name}: include of {uri!r}: only the robot may be a non-world-static model')
    return problems


@pytest.mark.parametrize('sdf', world_files(), ids=lambda p: str(p.relative_to(ROOT)))
def test_world_has_only_static_walls_and_obstacles(sdf):
    assert audit(sdf) == []


def test_open_field_has_the_standby_obstacle_and_end_wall_as_static_models():
    root = ET.parse(PKG / 'diagnostics/worlds/open_field.sdf').getroot()
    models = {m.get('name'): (m.findtext('static') or '').strip() for m in root.iter('model')}
    for name in ('obstacle_box', 'ref_wall', 'ground_plane'):
        assert models.get(name) == 'true', name


def test_freshly_generated_maze_world_is_static(tmp_path):
    out = tmp_path / 'w.sdf'
    subprocess.run([sys.executable, str(ROOT / 'tools/gen_maze_world.py'), '--rows', '4', '--cols', '4', '--seed', '5', '--no-exit',
                    '--out-sdf', str(out), '--out-json', str(tmp_path / 'w.json')], check=True, capture_output=True)
    assert audit(out) == []


def test_audit_detects_a_dynamic_wall(tmp_path):
    bad = tmp_path / 'bad.sdf'
    bad.write_text('<sdf version="1.9"><world name="w"><model name="wall"><static>false</static><link name="l"/></model></world></sdf>')
    assert len(audit(bad)) == 1
