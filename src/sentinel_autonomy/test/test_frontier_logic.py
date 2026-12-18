import math

import numpy as np
import pytest

from sentinel_autonomy.frontier_logic import (build_frontiers, cluster_cells, coarsen_grid,
                                              frontier_mask,
                                              grid_from_msg_data, GridInfo, select_frontier)

INFO = GridInfo(resolution=0.1, origin_x=0.0, origin_y=0.0, width=20, height=10)


def half_known_grid():
    """Left half free, right half unknown, a wall along the bottom row."""
    g = np.full((10, 20), -1, dtype=np.int16)
    g[:, :10] = 0
    g[0, :10] = 100
    return g


def test_cell_world_roundtrip():
    x, y = INFO.cell_to_world(3, 7)
    assert INFO.world_to_cell(x, y) == (3, 7)


def test_msg_data_reshape_row_major():
    g = grid_from_msg_data(list(range(6)), width=3, height=2)
    assert g.shape == (2, 3) and g[1, 0] == 3


def test_frontier_is_free_border_with_unknown():
    mask = frontier_mask(half_known_grid())
    cols = set(np.nonzero(mask)[1])
    assert cols == {9}                       # only the last free column
    assert not mask[0, 9]                    # occupied cells are never frontiers


def test_clusters_are_split_and_filtered():
    mask = np.zeros((10, 10), dtype=bool)
    mask[0:4, 0] = True                      # cluster of 4
    mask[8, 8] = True                        # isolated cell
    assert len(cluster_cells(mask, min_size=1)) == 2
    assert len(cluster_cells(mask, min_size=2)) == 1


def test_diagonal_cells_are_connected():
    mask = np.eye(5, dtype=bool)
    assert len(cluster_cells(mask)) == 1


def test_build_frontier_goal_lies_on_frontier():
    frontiers = build_frontiers(half_known_grid(), INFO, min_size=3)
    assert len(frontiers) == 1
    f = frontiers[0]
    assert f.size == 9
    gx, _ = f.goal
    assert abs(gx - INFO.cell_to_world(0, 9)[0]) < 1e-9


def test_select_prefers_close_large_and_respects_blacklist():
    g = np.zeros((40, 40), dtype=np.int16)
    g[:, 0] = -1                              # long frontier on the left (x ~ 0.15)
    g[38:, 38:] = -1                          # tiny frontier top-right
    info = GridInfo(0.1, 0.0, 0.0, 40, 40)
    frontiers = build_frontiers(g, info, min_size=2)
    assert len(frontiers) == 2
    best = select_frontier(frontiers, robot_xy=(1.0, 2.0))
    assert best.goal[0] < 0.5                 # left, long frontier wins
    best2 = select_frontier(frontiers, robot_xy=(1.0, 2.0), blacklist=[best.goal])
    assert best2 is not None and best2.goal[0] > 3.0


def test_select_skips_goals_too_close():
    frontiers = build_frontiers(half_known_grid(), INFO, min_size=3)
    goal = frontiers[0].goal
    assert select_frontier(frontiers, robot_xy=goal, min_distance=0.5) is None


def test_fully_known_map_has_no_frontier():
    g = np.zeros((10, 10), dtype=np.int16)
    assert build_frontiers(g, INFO, min_size=1) == []


def _lidar_fan_grid(n_beams=360, max_range=10.0, res=0.05, size=24.0):
    """Free cells traced along diverging lidar beams in an open area
    (everything else unknown), as SLAM produces at long range."""
    import math
    n = int(size / res)
    g = np.full((n, n), -1, dtype=np.int16)
    cx = cy = n // 2
    for k in range(n_beams):
        a = 2 * math.pi * k / n_beams
        for s in np.arange(0.0, max_range, res / 2):
            g[int(cy + s * math.sin(a) / res), int(cx + s * math.cos(a) / res)] = 0
    info = GridInfo(res, -size / 2, -size / 2, n, n)
    return g, info


def test_sparse_beam_ends_are_merged_by_coarsening():
    """At long range the free/unknown border is a comb of diverging beams.
    On a 0.20 m grid it becomes one clean frontier ring around the robot."""
    g, info = _lidar_fan_grid()
    coarse_grid, coarse_info = coarsen_grid(g, info, factor=4)
    assert coarse_info.resolution == pytest.approx(0.2)
    coarse = build_frontiers(coarse_grid, coarse_info, min_size=3)
    assert len(coarse) == 1
    # the ring of radius 10 m has a circumference of ~63 m
    assert 40.0 < coarse[0].length_m < 80.0


def test_blacklisted_goal_falls_back_to_other_cell_of_same_frontier():
    frontiers = build_frontiers(half_known_grid(), INFO, min_size=3)
    bad_goal = frontiers[0].goal
    robot = (0.2, 0.5)
    assert select_frontier(frontiers, robot, blacklist=[bad_goal], blacklist_radius=0.15) is None
    frontiers = build_frontiers(half_known_grid(), INFO, min_size=3)
    best = select_frontier(frontiers, robot, blacklist=[bad_goal], blacklist_radius=0.15,
                           min_distance=0.1, info=INFO)
    assert best is not None
    assert math.dist(best.goal, bad_goal) >= 0.15


def test_coarsen_priorities():
    g = np.full((4, 4), -1, dtype=np.int16)
    g[0, 0] = 0          # block (0,0): one free cell        -> free
    g[0, 2] = 0          # block (0,1): free + occupied      -> occupied
    g[1, 3] = 100
    coarse, info = coarsen_grid(g, INFO, factor=2)
    assert coarse.tolist() == [[0, 100], [-1, -1]]
    assert (info.width, info.height) == (2, 2)
