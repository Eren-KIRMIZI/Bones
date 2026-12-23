"""Grid-based A* global path planner with line-of-sight smoothing for Citadel Valley."""

from __future__ import annotations

import heapq
import math

from bones_sim import config


GRID_RES = 1.25  # metres per cell (~60x60 grid -> <2 ms planning time)
BOUNDS = (-35.0, 34.0, -34.0, 30.0)  # xmin, xmax, ymin, ymax
INFLATE_M = 2.6  # UAV radius + safety clearance around structures


def _active_obstacles(alt_agl: float) -> list[tuple[float, float, float, float]]:
    """Return inflated axis-aligned boxes active at the requested flight altitude."""
    z_world = config.PAD_TOP_Z + alt_agl
    boxes: list[tuple[float, float, float, float]] = []
    for ob in config.OBSTACLES:
        if z_world > float(ob["max_h"]) + 1.8:
            continue
        boxes.append((
            float(ob["x0"]) - INFLATE_M,
            float(ob["y0"]) - INFLATE_M,
            float(ob["x1"]) + INFLATE_M,
            float(ob["y1"]) + INFLATE_M,
        ))
    return boxes


def _point_blocked(x: float, y: float, boxes: list[tuple[float, float, float, float]]) -> bool:
    for x0, y0, x1, y1 in boxes:
        if x0 <= x <= x1 and y0 <= y <= y1:
            return True
    return False


def _segment_clear(
    p0: tuple[float, float],
    p1: tuple[float, float],
    boxes: list[tuple[float, float, float, float]],
    step: float = 0.65,
) -> bool:
    dist = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
    steps = max(1, int(math.ceil(dist / step)))
    for i in range(steps + 1):
        t = i / steps
        x = p0[0] + (p1[0] - p0[0]) * t
        y = p0[1] + (p1[1] - p0[1]) * t
        if _point_blocked(x, y, boxes):
            return False
    return True


def _to_cell(x: float, y: float) -> tuple[int, int]:
    return (
        int(round((x - BOUNDS[0]) / GRID_RES)),
        int(round((y - BOUNDS[2]) / GRID_RES)),
    )


def _to_world(cx: int, cy: int) -> tuple[float, float]:
    return (BOUNDS[0] + cx * GRID_RES, BOUNDS[2] + cy * GRID_RES)


def _nearest_free(
    cell: tuple[int, int],
    nx: int,
    ny: int,
    boxes: list[tuple[float, float, float, float]],
) -> tuple[int, int]:
    cx0, cy0 = max(0, min(nx - 1, cell[0])), max(0, min(ny - 1, cell[1]))
    wx, wy = _to_world(cx0, cy0)
    if not _point_blocked(wx, wy, boxes):
        return (cx0, cy0)
    for r in range(1, 10):
        best = None
        best_d = 1e9
        for dx in range(-r, r + 1):
            for dy in range(-r, r + 1):
                if abs(dx) != r and abs(dy) != r:
                    continue
                ncx, ncy = cx0 + dx, cy0 + dy
                if 0 <= ncx < nx and 0 <= ncy < ny:
                    wx, wy = _to_world(ncx, ncy)
                    if not _point_blocked(wx, wy, boxes):
                        d = dx * dx + dy * dy
                        if d < best_d:
                            best_d = d
                            best = (ncx, ncy)
        if best is not None:
            return best
    return (cx0, cy0)


def plan_path(
    start: tuple[float, float],
    goal: tuple[float, float],
    alt_agl: float = 4.2,
) -> list[tuple[float, float]]:
    """Compute a smooth collision-free polyline from start to goal (excludes start, includes goal)."""
    boxes = _active_obstacles(alt_agl)

    # Fast path: straight line is already clear
    if _segment_clear(start, goal, boxes):
        return [(round(goal[0], 2), round(goal[1], 2))]

    nx = int(round((BOUNDS[1] - BOUNDS[0]) / GRID_RES)) + 1
    ny = int(round((BOUNDS[3] - BOUNDS[2]) / GRID_RES)) + 1
    s = _nearest_free(_to_cell(start[0], start[1]), nx, ny, boxes)
    g = _nearest_free(_to_cell(goal[0], goal[1]), nx, ny, boxes)

    if s == g:
        return [(round(goal[0], 2), round(goal[1], 2))]

    open_heap: list[tuple[float, tuple[int, int]]] = [(0.0, s)]
    came_from: dict[tuple[int, int], tuple[int, int]] = {}
    g_score: dict[tuple[int, int], float] = {s: 0.0}
    neighbors = [
        (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
        (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414),
    ]

    found = False
    while open_heap:
        _, cur = heapq.heappop(open_heap)
        if cur == g:
            found = True
            break
        cur_g = g_score[cur]
        for dx, dy, cost in neighbors:
            nc = (cur[0] + dx, cur[1] + dy)
            if not (0 <= nc[0] < nx and 0 <= nc[1] < ny):
                continue
            wx, wy = _to_world(nc[0], nc[1])
            if _point_blocked(wx, wy, boxes):
                continue
            tent = cur_g + cost
            if tent < g_score.get(nc, 1e12):
                came_from[nc] = cur
                g_score[nc] = tent
                h = math.hypot(g[0] - nc[0], g[1] - nc[1])
                heapq.heappush(open_heap, (tent + h, nc))

    if not found:
        return [(round(goal[0], 2), round(goal[1], 2))]

    raw_pts: list[tuple[float, float]] = []
    cur = g
    while cur != s:
        raw_pts.append(_to_world(cur[0], cur[1]))
        cur = came_from[cur]
    raw_pts.reverse()
    full = [start] + raw_pts
    full[-1] = goal

    # String-pulling line-of-sight smoothing for clean minimal detour points
    smoothed: list[tuple[float, float]] = [full[0]]
    i = 0
    while i < len(full) - 1:
        j = len(full) - 1
        while j > i + 1:
            if _segment_clear(full[i], full[j], boxes):
                break
            j -= 1
        smoothed.append(full[j])
        i = j

    return [(round(px, 2), round(py, 2)) for px, py in smoothed[1:]]
