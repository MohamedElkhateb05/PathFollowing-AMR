"""Autonomy must not read simulator truth or world fixtures."""
import pathlib

FORBIDDEN = ('/sim/', 'ground_truth', 'scene.json', 'scene_file', 'obstacle_1', 'obstacle_2', 'gz.msgs',
             'LaserScan', 'PointCloud')


def test_no_truth_inputs():
    src = pathlib.Path(__file__).resolve().parents[1] / 'amr_autonomy'
    for f in src.glob('*.py'):
        text = f.read_text()
        for word in FORBIDDEN:
            assert word not in text, f'{f.name} references {word}'
