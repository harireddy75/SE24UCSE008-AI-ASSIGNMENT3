"""
Problem 2: A* Search for UGV Navigation — Static Known Obstacles
================================================================
A UGV navigates a 70×70 km battlefield grid from a user-specified
START to GOAL, avoiding obstacles known a-priori.

Grid representation:
  - Each cell = 1 km × 1 km
  - 0 = free space, 1 = obstacle
  - 8-directional movement (N, NE, E, SE, S, SW, W, NW)
  - Diagonal moves cost √2 ≈ 1.414 km

Algorithm — A* Search:
  f(n) = g(n) + h(n)
    g(n) = exact cost from start to n (accumulated travel distance)
    h(n) = Euclidean distance heuristic to goal (admissible & consistent)

Obstacle densities:
  LOW    = 15% of cells blocked
  MEDIUM = 30% of cells blocked
  HIGH   = 45% of cells blocked
"""

import heapq
import math
import random
import time
import json
from typing import List, Tuple, Optional, Dict, Set
from dataclasses import dataclass, field
from enum import Enum


# ---------------------------------------------------------------------------
# Configuration
# ---------------------------------------------------------------------------
GRID_SIZE = 70          # 70 × 70 km
KM_PER_CELL = 1         # 1 cell = 1 km


class Density(Enum):
    LOW = 0.15
    MEDIUM = 0.30
    HIGH = 0.45


# ---------------------------------------------------------------------------
# Grid Generation
# ---------------------------------------------------------------------------
def generate_grid(size: int, density: float, seed: int = 42,
                  start: Tuple[int,int] = (0, 0),
                  goal: Tuple[int,int] = None) -> List[List[int]]:
    """
    Generate a random obstacle grid.
    Start and goal cells are always kept free.
    A basic flood-fill check ensures the goal is reachable.
    """
    if goal is None:
        goal = (size - 1, size - 1)

    rng = random.Random(seed)
    while True:
        grid = [[0] * size for _ in range(size)]
        for r in range(size):
            for c in range(size):
                if (r, c) != start and (r, c) != goal:
                    grid[r][c] = 1 if rng.random() < density else 0
        # Check connectivity via BFS
        if _is_reachable(grid, start, goal, size):
            return grid
        # Try a new seed if not connected
        seed += 1
        rng = random.Random(seed)


def _is_reachable(grid, start, goal, size):
    """BFS reachability check."""
    from collections import deque
    visited = set()
    q = deque([start])
    visited.add(start)
    dirs = [(-1,0),(1,0),(0,-1),(0,1),(-1,-1),(-1,1),(1,-1),(1,1)]
    while q:
        r, c = q.popleft()
        if (r, c) == goal:
            return True
        for dr, dc in dirs:
            nr, nc = r+dr, c+dc
            if 0 <= nr < size and 0 <= nc < size and (nr,nc) not in visited and grid[nr][nc] == 0:
                visited.add((nr, nc))
                q.append((nr, nc))
    return False


# ---------------------------------------------------------------------------
# A* Implementation
# ---------------------------------------------------------------------------
DIRECTIONS = [
    (-1,  0, 1.0),   # N
    ( 1,  0, 1.0),   # S
    ( 0,  1, 1.0),   # E
    ( 0, -1, 1.0),   # W
    (-1,  1, math.sqrt(2)),  # NE
    (-1, -1, math.sqrt(2)),  # NW
    ( 1,  1, math.sqrt(2)),  # SE
    ( 1, -1, math.sqrt(2)),  # SW
]


def heuristic(a: Tuple[int,int], b: Tuple[int,int]) -> float:
    """Euclidean distance — admissible and consistent for 8-directional grid."""
    return math.sqrt((a[0]-b[0])**2 + (a[1]-b[1])**2)


@dataclass
class AStarResult:
    path: List[Tuple[int,int]]
    path_length_km: float
    nodes_explored: int
    nodes_in_path: int
    open_set_max_size: int
    elapsed_ms: float
    found: bool
    explored_cells: Set[Tuple[int,int]]


def astar(grid: List[List[int]],
          start: Tuple[int,int],
          goal: Tuple[int,int],
          size: int) -> AStarResult:
    """
    A* search on a 2D grid with 8-directional movement.

    Returns an AStarResult containing the path, MoE metrics, and
    the set of all explored cells (for visualisation).
    """
    t0 = time.perf_counter()

    g_score: Dict[Tuple[int,int], float] = {start: 0.0}
    f_score: Dict[Tuple[int,int], float] = {start: heuristic(start, goal)}
    prev: Dict[Tuple[int,int], Optional[Tuple[int,int]]] = {start: None}

    # (f, tie-break counter, node)
    counter = 0
    open_heap = [(f_score[start], counter, start)]
    open_set = {start}
    closed_set: Set[Tuple[int,int]] = set()
    explored_cells: Set[Tuple[int,int]] = set()
    open_max = 1

    while open_heap:
        open_max = max(open_max, len(open_heap))
        _, _, current = heapq.heappop(open_heap)

        if current in closed_set:
            continue
        closed_set.add(current)
        explored_cells.add(current)
        open_set.discard(current)

        if current == goal:
            # Reconstruct path
            path = []
            node = goal
            while node is not None:
                path.append(node)
                node = prev[node]
            path.reverse()
            path_len = sum(
                heuristic(path[i], path[i+1]) for i in range(len(path)-1)
            )
            elapsed = (time.perf_counter() - t0) * 1000
            return AStarResult(
                path=path,
                path_length_km=path_len,
                nodes_explored=len(closed_set),
                nodes_in_path=len(path),
                open_set_max_size=open_max,
                elapsed_ms=elapsed,
                found=True,
                explored_cells=explored_cells
            )

        r, c = current
        for dr, dc, cost in DIRECTIONS:
            nr, nc = r+dr, c+dc
            neighbour = (nr, nc)
            if not (0 <= nr < size and 0 <= nc < size):
                continue
            if grid[nr][nc] == 1:
                continue
            if neighbour in closed_set:
                continue
            new_g = g_score[current] + cost
            if new_g < g_score.get(neighbour, float('inf')):
                g_score[neighbour] = new_g
                f = new_g + heuristic(neighbour, goal)
                f_score[neighbour] = f
                prev[neighbour] = current
                counter += 1
                heapq.heappush(open_heap, (f, counter, neighbour))
                open_set.add(neighbour)

    elapsed = (time.perf_counter() - t0) * 1000
    return AStarResult(
        path=[], path_length_km=0.0,
        nodes_explored=len(closed_set), nodes_in_path=0,
        open_set_max_size=open_max, elapsed_ms=elapsed,
        found=False, explored_cells=explored_cells
    )


# ---------------------------------------------------------------------------
# ASCII Visualisation
# ---------------------------------------------------------------------------
def render_grid_ascii(grid: List[List[int]], result: AStarResult,
                      start: Tuple[int,int], goal: Tuple[int,int],
                      size: int, max_display: int = 35):
    """Render a scaled ASCII map. Scales down for large grids."""
    scale = max(1, size // max_display)
    disp = max_display

    path_set = set(result.path)
    explored_set = result.explored_cells

    print(f"\n  Grid map (1 char = {scale}×{scale} km cells):")
    print("  ┌" + "─" * (disp + 2) + "┐")
    for row in range(0, size, scale):
        line = "  │ "
        for col in range(0, size, scale):
            cell = (row, col)
            if cell == start:
                line += "S"
            elif cell == goal:
                line += "G"
            elif cell in path_set:
                line += "·"
            elif any(grid[min(r, size-1)][min(c, size-1)] == 1
                     for r in range(row, min(row+scale, size))
                     for c in range(col, min(col+scale, size))):
                line += "█"
            elif cell in explored_set:
                line += "░"
            else:
                line += " "
        line += " │"
        print(line)
    print("  └" + "─" * (disp + 2) + "┘")
    print(f"  Legend:  S=Start  G=Goal  ·=Path  █=Obstacle  ░=Explored  ' '=Free")


# ---------------------------------------------------------------------------
# Measures of Effectiveness Report
# ---------------------------------------------------------------------------
def print_moe_report(result: AStarResult, density: Density,
                     grid_size: int, seed: int):
    total_cells = grid_size * grid_size
    obstacle_cells = int(total_cells * density.value)
    free_cells = total_cells - obstacle_cells

    sep = "─" * 55
    print(f"\n{'═'*55}")
    print(f"  A* UGV NAVIGATION — MEASURES OF EFFECTIVENESS")
    print(f"{'═'*55}")
    print(f"\n  Environment")
    print(sep)
    print(f"  {'Grid size':<35} {grid_size}×{grid_size} km")
    print(f"  {'Obstacle density':<35} {density.name} ({density.value*100:.0f}%)")
    print(f"  {'Total cells':<35} {total_cells:,}")
    print(f"  {'Obstacle cells (approx)':<35} {obstacle_cells:,}")
    print(f"  {'Free cells (approx)':<35} {free_cells:,}")
    print(f"  {'Random seed':<35} {seed}")

    print(f"\n  Path Quality")
    print(sep)
    if result.found:
        straight_line = heuristic((0,0), (grid_size-1, grid_size-1))
        detour_ratio = result.path_length_km / straight_line
        print(f"  {'Path found':<35} YES")
        print(f"  {'Path length (km)':<35} {result.path_length_km:.2f}")
        print(f"  {'Straight-line distance (km)':<35} {straight_line:.2f}")
        print(f"  {'Detour ratio':<35} {detour_ratio:.3f}×")
        print(f"  {'Number of waypoints':<35} {result.nodes_in_path}")
        print(f"  {'Optimality':<35} Guaranteed (admissible h)")
    else:
        print(f"  {'Path found':<35} NO (goal unreachable)")

    print(f"\n  Search Efficiency")
    print(sep)
    print(f"  {'Nodes explored':<35} {result.nodes_explored:,}")
    print(f"  {'% of free cells explored':<35} {result.nodes_explored/free_cells*100:.1f}%")
    print(f"  {'Max open-set size':<35} {result.open_set_max_size:,}")
    print(f"  {'Algorithm runtime':<35} {result.elapsed_ms:.3f} ms")

    print(f"\n  Algorithm Parameters")
    print(sep)
    print(f"  {'Search algorithm':<35} A* (Hart, Nilsson, Raphael 1968)")
    print(f"  {'Heuristic h(n)':<35} Euclidean distance")
    print(f"  {'Heuristic admissible?':<35} Yes (never overestimates)")
    print(f"  {'Heuristic consistent?':<35} Yes (satisfies triangle ineq.)")
    print(f"  {'Movement':<35} 8-directional")
    print(f"  {'Diagonal cost':<35} √2 ≈ 1.414 km")
    print(f"{'═'*55}\n")


def export_result_json(result: AStarResult, start, goal,
                       density: Density, grid_size: int) -> dict:
    return {
        "algorithm": "A*",
        "grid_size": f"{grid_size}x{grid_size}",
        "obstacle_density": density.value,
        "start": start,
        "goal": goal,
        "path_found": result.found,
        "path_length_km": round(result.path_length_km, 3),
        "nodes_in_path": result.nodes_in_path,
        "nodes_explored": result.nodes_explored,
        "open_set_max": result.open_set_max_size,
        "runtime_ms": round(result.elapsed_ms, 3),
        "path_coords": result.path[:10]  # first 10 waypoints
    }


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------
def main():
    print("\n" + "═"*55)
    print("  A* SEARCH — UGV STATIC OBSTACLE NAVIGATION")
    print("  Battlefield: 70×70 km grid")
    print("═"*55 + "\n")

    START = (0, 0)
    GOAL  = (GRID_SIZE - 1, GRID_SIZE - 1)

    # Run for all three densities
    for density in Density:
        print(f"\n{'▶'*3}  Density: {density.name} ({density.value*100:.0f}%)")

        grid = generate_grid(GRID_SIZE, density.value, seed=42, start=START, goal=GOAL)
        result = astar(grid, START, GOAL, GRID_SIZE)

        render_grid_ascii(grid, result, START, GOAL, GRID_SIZE)
        print_moe_report(result, density, GRID_SIZE, seed=42)

        # Save per-density result
        fname = f"result_density_{density.name.lower()}.json"
        data = export_result_json(result, START, GOAL, density, GRID_SIZE)
        with open(fname, "w") as f:
            json.dump(data, f, indent=2)
        print(f"  Results saved to {fname}\n")

    # Interactive mode prompt
    print("  ─── Custom Query ───")
    print("  Running with user-specified start/goal on MEDIUM density...\n")
    grid = generate_grid(GRID_SIZE, Density.MEDIUM.value, seed=99,
                         start=(5, 5), goal=(60, 65))
    result = astar(grid, (5, 5), (60, 65), GRID_SIZE)
    render_grid_ascii(grid, result, (5, 5), (60, 65), GRID_SIZE)
    print_moe_report(result, Density.MEDIUM, GRID_SIZE, seed=99)


if __name__ == "__main__":
    main()
