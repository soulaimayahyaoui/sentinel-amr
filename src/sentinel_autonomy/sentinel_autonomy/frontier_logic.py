"""Frontier-based exploration (Yamauchi, 1997) - pure NumPy, no ROS dependency.

A *frontier* is a known-free cell that touches unknown space. Clusters of
frontier cells are candidate exploration goals; the robot repeatedly drives
to the most promising one until no frontier is left, at which point the map
is complete.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
import math
from typing import Iterable, Sequence

import numpy as np

UNKNOWN = -1


@dataclass(frozen=True)
class GridInfo:
    """Geometry of a nav_msgs/OccupancyGrid (origin assumed un-rotated)."""
    resolution: float
    origin_x: float
    origin_y: float
    width: int
    height: int

    def cell_to_world(self, row: int, col: int) -> tuple[float, float]:
        return (self.origin_x + (col + 0.5) * self.resolution,
                self.origin_y + (row + 0.5) * self.resolution)

    def world_to_cell(self, x: float, y: float) -> tuple[int, int]:
        return (int(math.floor((y - self.origin_y) / self.resolution)),
                int(math.floor((x - self.origin_x) / self.resolution)))


@dataclass
class Frontier:
    cells: list[tuple[int, int]]
    centroid: tuple[float, float]
    goal: tuple[float, float]
    length_m: float
    score: float = field(default=0.0)

    @property
    def size(self) -> int:
        return len(self.cells)


def grid_from_msg_data(data: Sequence[int], width: int, height: int) -> np.ndarray:
    """OccupancyGrid.data is row-major, row 0 at the map origin (lowest y)."""
    return np.asarray(data, dtype=np.int16).reshape(height, width)


def coarsen_grid(grid: np.ndarray, info: GridInfo, factor: int,
                 occupied_threshold: int = 65,
                 free_threshold: int = 25) -> tuple[np.ndarray, GridInfo]:
    """Block-reduce the grid by `factor` (e.g. 0.05 m -> 0.20 m cells).

    Far from the robot, lidar beams diverge and leave unknown gaps between
    them, so at full resolution the free/unknown border breaks into many tiny
    fragments that are all rejected as too small. On a coarser grid those
    fragments merge back into one frontier.

    A coarse cell is OCCUPIED if any fine cell is occupied, FREE if any fine
    cell is free, UNKNOWN otherwise.
    """
    if factor <= 1:
        return grid, info
    h, w = grid.shape
    H, W = -(-h // factor), -(-w // factor)
    padded = np.full((H * factor, W * factor), UNKNOWN, dtype=np.int16)
    padded[:h, :w] = grid
    blocks = padded.reshape(H, factor, W, factor).swapaxes(1, 2).reshape(H, W, -1)

    occupied = (blocks >= occupied_threshold).any(axis=2)
    free = ((blocks >= 0) & (blocks <= free_threshold)).any(axis=2)
    coarse = np.full((H, W), UNKNOWN, dtype=np.int16)
    coarse[free] = 0
    coarse[occupied] = 100
    coarse_info = GridInfo(info.resolution * factor, info.origin_x, info.origin_y, W, H)
    return coarse, coarse_info


def frontier_mask(grid: np.ndarray, free_threshold: int = 25) -> np.ndarray:
    """Boolean mask of free cells 4-adjacent to at least one unknown cell."""
    free = (grid >= 0) & (grid <= free_threshold)
    unknown = grid == UNKNOWN
    near_unknown = np.zeros_like(unknown)
    near_unknown[1:, :] |= unknown[:-1, :]
    near_unknown[:-1, :] |= unknown[1:, :]
    near_unknown[:, 1:] |= unknown[:, :-1]
    near_unknown[:, :-1] |= unknown[:, 1:]
    return free & near_unknown


def cluster_cells(mask: np.ndarray, min_size: int = 1) -> list[list[tuple[int, int]]]:
    """8-connected flood fill over a boolean mask."""
    visited = np.zeros_like(mask, dtype=bool)
    rows, cols = mask.shape
    clusters = []
    for r0, c0 in zip(*np.nonzero(mask)):
        if visited[r0, c0]:
            continue
        cluster = []
        queue = deque([(int(r0), int(c0))])
        visited[r0, c0] = True
        while queue:
            r, c = queue.popleft()
            cluster.append((r, c))
            for dr in (-1, 0, 1):
                for dc in (-1, 0, 1):
                    nr, nc = r + dr, c + dc
                    if 0 <= nr < rows and 0 <= nc < cols \
                            and mask[nr, nc] and not visited[nr, nc]:
                        visited[nr, nc] = True
                        queue.append((nr, nc))
        if len(cluster) >= min_size:
            clusters.append(cluster)
    return clusters


def build_frontiers(grid: np.ndarray, info: GridInfo, min_size: int = 8,
                    free_threshold: int = 25) -> list[Frontier]:
    frontiers = []
    for cells in cluster_cells(frontier_mask(grid, free_threshold), min_size):
        pts = np.array([info.cell_to_world(r, c) for r, c in cells])
        centroid = pts.mean(axis=0)
        # the centroid of a curved frontier may lie in unknown space or in a
        # wall: target the actual frontier cell closest to it instead
        nearest = int(np.argmin(np.sum((pts - centroid) ** 2, axis=1)))
        frontiers.append(Frontier(
            cells=cells,
            centroid=(float(centroid[0]), float(centroid[1])),
            goal=(float(pts[nearest][0]), float(pts[nearest][1])),
            length_m=len(cells) * info.resolution,
        ))
    return frontiers


def select_frontier(frontiers: Iterable[Frontier], robot_xy: tuple[float, float],
                    blacklist: Iterable[tuple[float, float]] = (),
                    blacklist_radius: float = 0.6, min_distance: float = 0.5,
                    size_weight: float = 1.0, distance_weight: float = 1.0,
                    info: GridInfo | None = None) -> Frontier | None:
    """Pick the frontier maximising  size_weight*length - distance_weight*distance.

    If a frontier's preferred goal was blacklisted (Nav2 failed to reach it),
    another cell of the same frontier is tried, so one bad spot never hides a
    whole frontier. `info` is needed for that fallback.
    """
    blacklist = list(blacklist)

    def usable(xy: tuple[float, float]) -> bool:
        return (math.dist(xy, robot_xy) >= min_distance
                and not any(math.dist(xy, b) < blacklist_radius for b in blacklist))

    best = None
    for f in frontiers:
        if not usable(f.goal):
            if info is None:
                continue
            candidates = sorted((info.cell_to_world(r, c) for r, c in f.cells),
                                key=lambda xy: math.dist(xy, f.centroid))
            replacement = next((xy for xy in candidates if usable(xy)), None)
            if replacement is None:
                continue
            f.goal = replacement
        f.score = size_weight * f.length_m - distance_weight * math.dist(f.goal, robot_xy)
        if best is None or f.score > best.score:
            best = f
    return best
