"""Occupancy grid, A*, shortcut smoothing, and a small RRT."""
import heapq
import math
import numpy as np


def make_grid(world, inflate, cell=0.1):
    """Clearance and blocked-cell arrays, indexed [ix, iy]."""
    nx, ny = round(world.width / cell), round(world.height / cell)
    clearance = np.array([[world.distance((i + 0.5) * cell, (j + 0.5) * cell)
                           for j in range(ny)] for i in range(nx)])
    return clearance, clearance < inflate


def astar(blocked, start, goal, extra_cost=None, heuristic=True):
    """8-connected A*. Returns (list of cells, cells expanded)."""
    def h(c):
        dx, dy = abs(c[0] - goal[0]), abs(c[1] - goal[1])
        return (max(dx, dy) + (math.sqrt(2) - 1) * min(dx, dy)) if heuristic else 0.0
    best, parent, done = {start: 0.0}, {start: None}, set()
    heap = [(h(start), start)]
    while heap:
        _, cell = heapq.heappop(heap)
        if cell in done:
            continue
        done.add(cell)
        if cell == goal:
            path = []
            while cell is not None:
                path.append(cell)
                cell = parent[cell]
            return path[::-1], len(done)
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                n = (cell[0] + dx, cell[1] + dy)
                if (dx == dy == 0 or not (0 <= n[0] < blocked.shape[0] and 0 <= n[1] < blocked.shape[1])
                        or blocked[n] or blocked[cell[0] + dx, cell[1]] or blocked[cell[0], cell[1] + dy]):
                    continue
                g = best[cell] + math.hypot(dx, dy) * (1 + (extra_cost[n] if extra_cost is not None else 0))
                if g < best.get(n, math.inf):
                    best[n], parent[n] = g, cell
                    heapq.heappush(heap, (g + h(n), n))
    return None, len(done)


def segment_clear(world, a, b, inflate, step=0.05):
    n = max(1, int(math.dist(a, b) / step))
    return all(world.distance(a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n) >= inflate
               for i in range(n + 1))


def shortcut(world, points, inflate):
    """Greedy: from each point, jump to the farthest later point in a clear straight line."""
    out, i = [points[0]], 0
    while i < len(points) - 1:
        j = len(points) - 1
        while j > i + 1 and not segment_clear(world, points[i], points[j], inflate):
            j -= 1
        out.append(points[j])
        i = j
    return out


def plan_path(world, start, goal, inflate=0.38, cell=0.1):
    clearance, blocked = make_grid(world, inflate, cell)
    to_cell = lambda p: (int(p[0] / cell), int(p[1] / cell))
    near_wall = np.clip(0.7 - clearance, 0, None) * 3       # prefer the middle of the aisle
    cells, expanded = astar(blocked, to_cell(start), to_cell(goal), near_wall)
    if cells is None:
        return None, expanded
    pts = [start] + [((i + 0.5) * cell, (j + 0.5) * cell) for i, j in cells[1:-1]] + [goal]
    return shortcut(world, pts, inflate), expanded


def rrt(world, start, goal, inflate, seed=0, step=0.4, max_nodes=5000):
    rng = np.random.default_rng(seed)
    nodes, parent = [start], [None]
    while len(nodes) < max_nodes:
        target = goal if rng.random() < 0.1 else (rng.uniform(0, world.width), rng.uniform(0, world.height))
        k = min(range(len(nodes)), key=lambda i: math.dist(nodes[i], target))
        d = math.dist(nodes[k], target)
        if d < 1e-9:
            continue
        f = min(1.0, step / d)
        new = (nodes[k][0] + f * (target[0] - nodes[k][0]), nodes[k][1] + f * (target[1] - nodes[k][1]))
        if segment_clear(world, nodes[k], new, inflate):
            nodes.append(new)
            parent.append(k)
            if math.dist(new, goal) < 1e-6:
                path, i = [], len(nodes) - 1
                while i is not None:
                    path.append(nodes[i])
                    i = parent[i]
                return path[::-1], nodes, parent
    return None, nodes, parent
