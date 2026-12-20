"""Model checks: xacro expands, wheel axes/signs, and the 0.30 m width rule per variant."""
import os
import subprocess
import xml.etree.ElementTree as ET

import pytest
import yaml

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def expand(variant):
    out = subprocess.run(['xacro', os.path.join(PKG, 'urdf', 'amr.urdf.xacro'), f'variant:={variant}'],
                         check=True, capture_output=True, text=True).stdout
    return ET.fromstring(out)


@pytest.mark.parametrize('variant', ['proxy', 'cad'])
def test_wheels_axis_and_symmetry(variant):
    root = expand(variant)
    joints = {j.get('name'): j for j in root.findall('joint')}
    yl = float(joints['left_wheel_joint'].find('origin').get('xyz').split()[1])
    yr = float(joints['right_wheel_joint'].find('origin').get('xyz').split()[1])
    assert yl > 0 > yr and abs(yl + yr) < 1e-9
    for n in ('left_wheel_joint', 'right_wheel_joint'):
        assert joints[n].find('axis').get('xyz') == '0 1 0'   # +rotation = forward
    names = [s.get('type') for s in root.iter('sensor')]
    assert 'gpu_lidar' not in names and 'lidar' not in names and 'ray' not in names


def test_width_rule():
    def width(v):
        g = yaml.safe_load(open(os.path.join(PKG, 'config', f'geometry_{v}.yaml')))
        return max(2 * g['footprint']['half_width'], g['wheel_separation'] + g['wheel_width'])
    assert width('proxy') <= 0.30
    assert width('cad') > 0.30   # documented CAD non-compliance (0.400 m)
