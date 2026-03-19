"""
Problem 3: D* Lite — UGV Navigation with Dynamic Unknown Obstacles
==================================================================
Extends Problem 2 by removing the assumption that ALL obstacles are
known a-priori. In real battlefields:
  - Obstacles (IEDs, debris, enemy units) can appear at any time
  - The UGV has a finite SENSOR RADIUS — it only sees nearby cells
  - When new obstacles are detected, the plan must be repaired quickly

Algorithm: D* Lite (Koenig & Likhachev, 2002)
----------------------------------------------
D* Lite is an incremental heuristic search algorithm that:
  1. Plans initially from GOAL to START (reverse planning)
  2. As the UGV moves and sensors reveal new obstacles,
     it REPAIRS the path locally — only re-evaluating edges
     whose costs changed, not replanning from scratch.
  3. This is orders of magnitude faster than full replanning.

Key concepts:
  g(s)  = estimated cost from s to goal
  rhs(s) = one-step lookahead of g(s)
  A node is "locally consistent" if g(s) == rhs(s)
  Only inconsistent nodes are in the priority queue (U).
  h(s)  = Euclidean distance heuristic start→s

Simulation:
  - A fraction of obstacles are HIDDEN at start (unknown)
  - As UGV moves, its sensor radius reveals hidden obstacles
  - On discovery, D* Lite repairs the plan
"""

import heapq
import math
import random
import time
import json
from typing import Dict, List, Tuple, Set, Optional
from dataclasses import dataclass, field
from enum import Enum


# ---------------------------------------------------------------------------
# Configuration
# ---------------------------------------------------------------------------
GRID_SIZE   = 70
SENSOR_RADIUS = 5      # UGV can see 5 km in all directions
INF = float('inf')

DIRECTIONS = [
    (-1,  0, 1.0), ( 1,  0, 1.0), ( 0,  1, 1.0), ( 0, -1, 1.0),
    (-1,  1, math.sqrt(2)), (-1, -1, math.sqrt(2)),
    ( 1,  1, math.sqrt(2)), ( 1, -1, math.sqrt(2)),
]


class Density(Enum):
    LOW    = 0.10
    MEDIUM = 0.20
    HIGH   = 0.35


# ---------------------------------------------------------------------------
# Grid & Hidden Obstacle Generation
# ---------------------------------------------------------------------------
def generate_dynamic_grid(size: int, density: float,
                           hidden_fraction: float = 0.6,
                           seed: int = 42,
                           start: Tuple[int,int] = (0, 0),
                           goal: Tuple[int,int] = None
                           ) -> Tuple[List[List[int]], Set[Tuple[int,int]]]:
    """
    Returns:
      known_grid   — grid with only the initially visible obstacles
      hidden_set   — set of (r,c) that are secretly blocked but unknown to UGV
    """
    if goal is None:
        goal = (size-1, size-1)
    rng = random.Random(seed)
    full_grid = [[0]*size for _ in range(size)]
    all_obstacles = set()

    for r in range(size):
        for c in range(size):
            if (r,c) != start and (r,c) != goal:
                if rng.random() < density:
                    full_grid[r][c] = 1
                    all_obstacles.add((r,c))

    # Ensure path exists in full grid; if not, reduce obstacles until it does
    while not _bfs_reachable(full_grid, start, goal, size):
        to_remove = rng.choice(list(all_obstacles))
        full_grid[to_remove[0]][to_remove[1]] = 0
        all_obstacles.discard(to_remove)

    # Split into known and hidden
    obstacle_list = list(all_obstacles)
    rng.shuffle(obstacle_list)
    n_hidden = int(len(obstacle_list) * hidden_fraction)
    hidden_set = set(obstacle_list[:n_hidden])

    known_grid = [row[:] for row in full_grid]
    for (r, c) in hidden_set:
        known_grid[r][c] = 0   # UGV thinks these are free

    return known_grid, hidden_set


def _bfs_reachable(grid, start, goal, size):
    from collections import deque
    visited = {start}
    q = deque([start])
    while q:
        r, c = q.popleft()
        if (r,c) == goal:
            return True
        for dr, dc, _ in DIRECTIONS:
            nr, nc = r+dr, c+dc
            if 0 <= nr < size and 0 <= nc < size and (nr,nc) not in visited and grid[nr][nc] == 0:
                visited.add((nr,nc))
                q.append((nr,nc))
    return False


# ---------------------------------------------------------------------------
# D* Lite Core
# ---------------------------------------------------------------------------
class DStarLite:
    """
    D* Lite implementation for a 2D grid.
    Plans from goal → start (reversed).
    Repairs path efficiently when new obstacles are discovered.
    """

    def __init__(self, grid: List[List[int]], start: Tuple[int,int],
                 goal: Tuple[int,int], size: int):
        self.grid   = [row[:] for row in grid]
        self.start  = start
        self.goal   = goal
        self.size   = size
        self.km     = 0.0       # key modifier (shifts priorities after UGV moves)

        self.g:   Dict[Tuple[int,int], float] = {}
        self.rhs: Dict[Tuple[int,int], float] = {}

        for r in range(size):
            for c in range(size):
                self.g[(r,c)]   = INF
                self.rhs[(r,c)] = INF

        self.rhs[self.goal] = 0.0
        self._open: List[Tuple] = []
        self._open_set: Dict[Tuple[int,int], Tuple] = {}
        self._counter = 0
        self._insert(self.goal, self._calc_key(self.goal))

    # ── Key computation ──────────────────────────────────────────────────
    def _heuristic(self, s: Tuple[int,int]) -> float:
        return math.sqrt((s[0]-self.start[0])**2 + (s[1]-self.start[1])**2)

    def _calc_key(self, s: Tuple[int,int]) -> Tuple[float, float]:
        g_rhs = min(self.g[s], self.rhs[s])
        return (g_rhs + self._heuristic(s) + self.km, g_rhs)

    # ── Priority queue helpers ────────────────────────────────────────────
    def _insert(self, s, key):
        entry = (key[0], key[1], self._counter, s)
        self._counter += 1
        heapq.heappush(self._open, entry)
        self._open_set[s] = key

    def _pop_min(self) -> Optional[Tuple[int,int]]:
        while self._open:
            k0, k1, _, s = heapq.heappop(self._open)
            stored = self._open_set.get(s)
            if stored and stored == (k0, k1):
                del self._open_set[s]
                return s
        return None

    def _top_key(self) -> Tuple[float, float]:
        while self._open:
            k0, k1, _, s = self._open[0]
            stored = self._open_set.get(s)
            if stored and stored == (k0, k1):
                return (k0, k1)
            heapq.heappop(self._open)
        return (INF, INF)

    def _update_vertex(self, s: Tuple[int,int]):
        if s != self.goal:
            # rhs(s) = min over successors of (cost(s,s') + g(s'))
            best = INF
            for dr, dc, cost in DIRECTIONS:
                nr, nc = s[0]+dr, s[1]+dc
                nb = (nr, nc)
                if 0 <= nr < self.size and 0 <= nc < self.size and self.grid[nr][nc] == 0:
                    best = min(best, cost + self.g[nb])
            self.rhs[s] = best

        if s in self._open_set:
            del self._open_set[s]

        if self.g[s] != self.rhs[s]:
            self._insert(s, self._calc_key(s))

    # ── Main compute / repair ─────────────────────────────────────────────
    def compute_shortest_path(self):
        while True:
            top_key = self._top_key()
            s_start_key = self._calc_key(self.start)
            if top_key >= s_start_key and self.rhs[self.start] == self.g[self.start]:
                break
            u = self._pop_min()
            if u is None:
                break
            k_old = top_key
            k_new = self._calc_key(u)
            if k_old < k_new:
                self._insert(u, k_new)
            elif self.g[u] > self.rhs[u]:
                self.g[u] = self.rhs[u]
                for dr, dc, _ in DIRECTIONS:
                    nr, nc = u[0]+dr, u[1]+dc
                    if 0 <= nr < self.size and 0 <= nc < self.size:
                        self._update_vertex((nr, nc))
            else:
                self.g[u] = INF
                self._update_vertex(u)
                for dr, dc, _ in DIRECTIONS:
                    nr, nc = u[0]+dr, u[1]+dc
                    if 0 <= nr < self.size and 0 <= nc < self.size:
                        self._update_vertex((nr, nc))

    def reveal_obstacle(self, cell: Tuple[int,int]):
        """Mark a newly discovered obstacle and update affected vertices."""
        r, c = cell
        self.grid[r][c] = 1
        # The cell itself and all its neighbours may have changed rhs
        self._update_vertex(cell)
        for dr, dc, _ in DIRECTIONS:
            nr, nc = r+dr, c+dc
            if 0 <= nr < self.size and 0 <= nc < self.size:
                self._update_vertex((nr, nc))

    def get_next_move(self, current: Tuple[int,int]) -> Optional[Tuple[int,int]]:
        """Return the neighbour with lowest (cost + g) from current."""
        best_cost = INF
        best_nb   = None
        for dr, dc, cost in DIRECTIONS:
            nr, nc = current[0]+dr, current[1]+dc
            nb = (nr, nc)
            if 0 <= nr < self.size and 0 <= nc < self.size and self.grid[nr][nc] == 0:
                val = cost + self.g[nb]
                if val < best_cost:
                    best_cost = val
                    best_nb   = nb
        return best_nb

    def get_current_path(self, current: Tuple[int,int]) -> List[Tuple[int,int]]:
        """Extract the current planned path by greedily following g values."""
        path = [current]
        visited = {current}
        while path[-1] != self.goal:
            nxt = self.get_next_move(path[-1])
            if nxt is None or nxt in visited:
                break
            visited.add(nxt)
            path.append(nxt)
        return path


# ---------------------------------------------------------------------------
# Navigation Simulation
# ---------------------------------------------------------------------------
@dataclass
class NavResult:
    trajectory: List[Tuple[int,int]]   # actual UGV path
    total_cost: float
    steps: int
    replans: int
    obstacles_discovered: int
    elapsed_ms: float
    reached_goal: bool
    explored_cells: Set[Tuple[int,int]]
    replan_events: List[int]           # steps at which replanning happened


def simulate_navigation(known_grid: List[List[int]],
                        hidden_obstacles: Set[Tuple[int,int]],
                        start: Tuple[int,int],
                        goal:  Tuple[int,int],
                        size:  int,
                        sensor_radius: int = SENSOR_RADIUS,
                        max_steps: int = 5000) -> NavResult:
    """
    Simulate UGV navigation with D* Lite.
    At each step:
      1. Scan sensor cone → reveal any hidden obstacles
      2. If new obstacles found → update D* Lite and recompute
      3. Move to next cell on current plan
    """
    t0 = time.perf_counter()

    dstar = DStarLite(known_grid, start, goal, size)
    dstar.compute_shortest_path()

    ugv_pos   = start
    trajectory = [ugv_pos]
    total_cost = 0.0
    steps      = 0
    replans    = 0
    obstacles_found = 0
    explored   = {ugv_pos}
    revealed   = set()          # hidden obstacles already discovered
    replan_events = []

    for _ in range(max_steps):
        if ugv_pos == goal:
            break

        # ── Sense ──────────────────────────────────────────────────────
        newly_revealed = []
        for r in range(max(0, ugv_pos[0]-sensor_radius),
                       min(size, ugv_pos[0]+sensor_radius+1)):
            for c in range(max(0, ugv_pos[1]-sensor_radius),
                           min(size, ugv_pos[1]+sensor_radius+1)):
                cell = (r, c)
                if (math.sqrt((r-ugv_pos[0])**2 + (c-ugv_pos[1])**2) <= sensor_radius
                        and cell in hidden_obstacles
                        and cell not in revealed):
                    newly_revealed.append(cell)
                    revealed.add(cell)
                    obstacles_found += 1

        # ── Update plan if new obstacles detected ─────────────────────
        if newly_revealed:
            # Shift km to account for UGV movement (Koenig & Likhachev)
            dstar.km += dstar._heuristic(ugv_pos)
            dstar.start = ugv_pos
            for cell in newly_revealed:
                dstar.reveal_obstacle(cell)
            dstar.compute_shortest_path()
            replans += 1
            replan_events.append(steps)

        # ── Move ───────────────────────────────────────────────────────
        next_cell = dstar.get_next_move(ugv_pos)
        if next_cell is None:
            break

        # Edge cost
        dr = abs(next_cell[0] - ugv_pos[0])
        dc = abs(next_cell[1] - ugv_pos[1])
        move_cost = math.sqrt(2) if (dr + dc == 2) else 1.0

        total_cost += move_cost
        ugv_pos = next_cell
        trajectory.append(ugv_pos)
        explored.add(ugv_pos)
        steps += 1

        # Update D* Lite start to current position
        dstar.km += dstar._heuristic(ugv_pos)
        dstar.start = ugv_pos

    elapsed_ms = (time.perf_counter() - t0) * 1000
    return NavResult(
        trajectory=trajectory,
        total_cost=total_cost,
        steps=steps,
        replans=replans,
        obstacles_discovered=obstacles_found,
        elapsed_ms=elapsed_ms,
        reached_goal=(ugv_pos == goal),
        explored_cells=explored,
        replan_events=replan_events
    )


# ---------------------------------------------------------------------------
# ASCII Visualisation
# ---------------------------------------------------------------------------
def render_ascii(known_grid, full_obstacle_set, result: NavResult,
                 start, goal, size, max_disp=35):
    scale = max(1, size // max_disp)
    path_set = set(result.trajectory)
    all_known = {(r,c) for r in range(size) for c in range(size) if known_grid[r][c]==1}
    hidden_revealed = full_obstacle_set - all_known

    print(f"\n  D* Lite path map (1 char = {scale}×{scale} km cells):")
    print("  ┌" + "─" * (min(size//scale, max_disp) + 2) + "┐")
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
            elif any(known_grid[min(r,size-1)][min(c,size-1)]==1
                     for r in range(row,min(row+scale,size))
                     for c in range(col,min(col+scale,size))):
                line += "█"
            elif any((min(r,size-1),min(c,size-1)) in hidden_revealed
                     for r in range(row,min(row+scale,size))
                     for c in range(col,min(col+scale,size))):
                line += "▒"
            elif cell in result.explored_cells:
                line += "░"
            else:
                line += " "
        line += " │"
        print(line)
    print("  └" + "─" * (min(size//scale, max_disp) + 2) + "┘")
    print("  Legend: S=Start  G=Goal  ·=Trajectory  █=Known obstacle  ▒=Dynamic (revealed)  ░=Explored")


# ---------------------------------------------------------------------------
# MoE Report
# ---------------------------------------------------------------------------
def print_moe_report(result: NavResult, density: Density,
                     hidden_fraction: float, sensor_radius: int,
                     size: int, seed: int):
    total_obstacles = int(size*size * density.value)
    hidden_count    = int(total_obstacles * hidden_fraction)

    sep = "─" * 55
    print(f"\n{'═'*55}")
    print(f"  D* LITE — DYNAMIC UGV NAVIGATION MoE")
    print(f"{'═'*55}")

    print(f"\n  Environment")
    print(sep)
    print(f"  {'Grid size':<38} {size}×{size} km")
    print(f"  {'Obstacle density':<38} {density.name} ({density.value*100:.0f}%)")
    print(f"  {'Hidden obstacle fraction':<38} {hidden_fraction*100:.0f}%")
    print(f"  {'Approx. dynamic (hidden) obstacles':<38} {hidden_count}")
    print(f"  {'Sensor radius':<38} {sensor_radius} km")

    print(f"\n  Mission Outcome")
    print(sep)
    print(f"  {'Goal reached':<38} {'YES' if result.reached_goal else 'NO'}")
    print(f"  {'Total travel distance (km)':<38} {result.total_cost:.2f}")
    print(f"  {'Steps taken':<38} {result.steps}")

    print(f"\n  Planning Efficiency")
    print(sep)
    print(f"  {'Number of replanning events':<38} {result.replans}")
    if result.replan_events:
        pct = [f"step {e}" for e in result.replan_events[:5]]
        print(f"  {'Replan at steps (first 5)':<38} {', '.join(pct)}")
    print(f"  {'Obstacles discovered in-mission':<38} {result.obstacles_discovered}")
    print(f"  {'Cells explored':<38} {len(result.explored_cells)}")
    print(f"  {'Total elapsed time (ms)':<38} {result.elapsed_ms:.3f}")

    print(f"\n  Algorithm Properties")
    print(sep)
    print(f"  {'Algorithm':<38} D* Lite (Koenig & Likhachev 2002)")
    print(f"  {'Planning direction':<38} Goal → Start")
    print(f"  {'Replan scope':<38} Incremental (affected edges only)")
    print(f"  {'Optimality per plan':<38} Optimal given current knowledge")
    print(f"  {'Completeness':<38} Yes (if path exists in true grid)")
    straight = math.sqrt(2) * (size - 1)
    if result.reached_goal:
        detour = result.total_cost / straight
        print(f"  {'Detour ratio':<38} {detour:.3f}×")
    print(f"{'═'*55}\n")


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------
def main():
    print("\n" + "═"*55)
    print("  D* LITE — UGV DYNAMIC OBSTACLE NAVIGATION")
    print("  Battlefield: 70×70 km  |  Sensor radius: 5 km")
    print("═"*55 + "\n")

    START = (0, 0)
    GOAL  = (GRID_SIZE-1, GRID_SIZE-1)
    HIDDEN_FRACTION = 0.60    # 60% of obstacles are unknown initially

    results_summary = []

    for density in Density:
        print(f"\n{'▶'*3}  Density: {density.name} ({density.value*100:.0f}%)")

        known_grid, hidden_obs = generate_dynamic_grid(
            GRID_SIZE, density.value,
            hidden_fraction=HIDDEN_FRACTION,
            seed=42, start=START, goal=GOAL
        )

        result = simulate_navigation(
            known_grid, hidden_obs,
            START, GOAL, GRID_SIZE,
            sensor_radius=SENSOR_RADIUS
        )

        all_obstacles = {(r,c) for r in range(GRID_SIZE) for c in range(GRID_SIZE)
                         if known_grid[r][c]==1} | hidden_obs
        # Rebuild full grid for display
        full_grid_for_display = [row[:] for row in known_grid]
        for (r,c) in hidden_obs:
            full_grid_for_display[r][c] = 1

        render_ascii(known_grid, hidden_obs, result, START, GOAL, GRID_SIZE)
        print_moe_report(result, density, HIDDEN_FRACTION, SENSOR_RADIUS, GRID_SIZE, seed=42)

        summary = {
            "density": density.name,
            "reached_goal": result.reached_goal,
            "total_cost_km": round(result.total_cost, 2),
            "steps": result.steps,
            "replans": result.replans,
            "obstacles_discovered": result.obstacles_discovered,
            "elapsed_ms": round(result.elapsed_ms, 3),
        }
        results_summary.append(summary)

        fname = f"result_dstar_{density.name.lower()}.json"
        with open(fname, "w") as f:
            json.dump({
                "algorithm": "D* Lite",
                "grid": f"{GRID_SIZE}x{GRID_SIZE}",
                "density": density.value,
                "sensor_radius": SENSOR_RADIUS,
                "hidden_fraction": HIDDEN_FRACTION,
                **summary,
                "replan_events": result.replan_events,
                "trajectory_first10": result.trajectory[:10]
            }, f, indent=2)
        print(f"  Results saved to {fname}")

    # Summary comparison
    print(f"\n{'═'*65}")
    print(f"  DENSITY COMPARISON SUMMARY")
    print(f"{'─'*65}")
    print(f"  {'Density':<12} {'Goal?':<8} {'Cost(km)':<12} {'Steps':<8} {'Replans':<10} {'Time(ms)':<10}")
    print(f"{'─'*65}")
    for s in results_summary:
        print(f"  {s['density']:<12} {str(s['reached_goal']):<8} {s['total_cost_km']:<12} {s['steps']:<8} {s['replans']:<10} {s['elapsed_ms']:<10}")
    print(f"{'═'*65}\n")


if __name__ == "__main__":
    main()
