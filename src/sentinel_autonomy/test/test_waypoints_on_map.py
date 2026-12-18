"""Integration check: every patrol waypoint must be reachable on the reference map,
i.e. in free space with enough clearance for the robot footprint + inflation."""
from pathlib import Path

import pytest
import yaml

from sentinel_autonomy.patrol_logic import parse_waypoints

PKG = Path(__file__).resolve().parents[1]
MAPS = PKG.parent / 'sentinel_navigation' / 'maps'
MIN_CLEARANCE_M = 0.45


def load_pgm(path: Path):
    data = path.read_bytes()
    tokens, idx = [], 0
    while len(tokens) < 4:
        end = data.index(b'\n', idx)
        line = data[idx:end].split(b'#')[0].split()
        tokens += line
        idx = end + 1
    assert tokens[0] == b'P5'
    width, height = int(tokens[1]), int(tokens[2])
    return width, height, data[idx:idx + width * height]


@pytest.mark.skipif(not (MAPS / 'warehouse.yaml').exists(), reason='map not found')
def test_waypoints_are_in_free_space_with_clearance():
    meta = yaml.safe_load((MAPS / 'warehouse.yaml').read_text())
    width, height, pixels = load_pgm(MAPS / meta['image'])
    res = meta['resolution']
    ox, oy = meta['origin'][:2]
    config = yaml.safe_load((PKG / 'config' / 'patrol_waypoints.yaml').read_text())

    radius = int(MIN_CLEARANCE_M / res)
    for wp in parse_waypoints(config['waypoints']):
        col = int((wp.x - ox) / res)
        row = height - 1 - int((wp.y - oy) / res)
        assert 0 <= col < width and 0 <= row < height, f'{wp.name} is outside the map'
        for dr in range(-radius, radius + 1):
            for dc in range(-radius, radius + 1):
                if dr * dr + dc * dc > radius * radius:
                    continue
                value = pixels[(row + dr) * width + (col + dc)]
                assert value == 254, f'{wp.name} is closer than {MIN_CLEARANCE_M} m to an obstacle'
