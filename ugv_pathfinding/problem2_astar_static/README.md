# Problem 2 — A* Search for UGV Navigation (Static Obstacles)

## Overview

An **Unmanned Ground Vehicle (UGV)** navigates a **70×70 km** battlefield grid from a user-specified **Start** to a user-specified **Goal**, avoiding **known static obstacles**.

The algorithm used is **A\* (A-star)**, a best-first search that combines:
- `g(n)` — exact cost from start to node `n`
- `h(n)` — Euclidean distance heuristic to the goal

```
f(n) = g(n) + h(n)
```

---

## Grid Representation

| Symbol | Meaning |
|---|---|
| `0` | Free passable cell (1 km × 1 km) |
| `1` | Impassable obstacle |
| `S` | Start position |
| `G` | Goal position |

### Movement
- **8-directional**: N, NE, E, SE, S, SW, W, NW
- Cardinal cost: **1.0 km**
- Diagonal cost: **√2 ≈ 1.414 km**

---

## Obstacle Density Levels

| Level | % Blocked | Terrain Character |
|---|---|---|
| **LOW** | 15% | Open terrain, scattered hazards |
| **MEDIUM** | 30% | Typical battlefield |
| **HIGH** | 45% | Heavily contested / mined terrain |

Obstacles are generated **randomly** with a configurable seed, then verified for goal reachability via BFS before use.

---

## Files

| File | Description |
|---|---|
| `astar_ugv_static.py` | Main A* implementation + visualisation |
| `sample_data.json` | Scenario configs, MoE definitions, algorithm metadata |
| `result_density_low.json` | Auto-generated result (LOW density) |
| `result_density_medium.json` | Auto-generated result (MEDIUM density) |
| `result_density_high.json` | Auto-generated result (HIGH density) |

---

## Running

```bash
python astar_ugv_static.py
```

### Sample output (MEDIUM density)
```
Grid map (1 char = 2×2 km cells):
  ┌────────────────────────────────────┐
  │ S·········                         │
  │ ████░░░···                         │
  │    ░░░░···█████                    │
  │       ░···     ██                  │
  │          ·····    G                │
  └────────────────────────────────────┘

═══════════════════════════════════════════════════════
  A* UGV NAVIGATION — MEASURES OF EFFECTIVENESS
═══════════════════════════════════════════════════════

  Environment
  ───────────────────────────────────────────────────
  Grid size                           70×70 km
  Obstacle density                    MEDIUM (30%)
  Total cells                         4,900
  Obstacle cells (approx)             1,470
  Free cells (approx)                 3,430

  Path Quality
  ───────────────────────────────────────────────────
  Path found                          YES
  Path length (km)                    103.45
  Straight-line distance (km)         97.99
  Detour ratio                        1.056×
  Number of waypoints                 89
  Optimality                          Guaranteed

  Search Efficiency
  ───────────────────────────────────────────────────
  Nodes explored                      1,842
  % of free cells explored            53.7%
  Max open-set size                   412
  Algorithm runtime                   4.231 ms
═══════════════════════════════════════════════════════
```

---

## Measures of Effectiveness (MoE)

| MoE | Formula / Description |
|---|---|
| **Path length (km)** | Σ edge costs along optimal path |
| **Detour ratio** | path_km / straight_line_km |
| **Nodes explored** | Total cells added to closed set |
| **% free cells explored** | nodes_explored / free_cells × 100 |
| **Max open-set size** | Peak memory usage of priority queue |
| **Runtime (ms)** | Wall-clock algorithm execution time |
| **Optimality** | Guaranteed: h(n) is admissible (never overestimates) |

---

## Heuristic Analysis

The **Euclidean distance** heuristic `h(n) = √[(Δr)² + (Δc)²]` is:

- **Admissible**: never overestimates the true cost (actual cost ≥ straight line)
- **Consistent**: satisfies the triangle inequality `h(n) ≤ cost(n,n') + h(n')`
- This guarantees A* finds the **globally optimal path**

---

## Custom Scenarios

To specify your own start/goal, edit the bottom of `astar_ugv_static.py`:
```python
START = (row, col)      # e.g. (5, 10)
GOAL  = (row, col)      # e.g. (65, 60)
density = Density.HIGH
grid = generate_grid(GRID_SIZE, density.value, seed=123, start=START, goal=GOAL)
result = astar(grid, START, GOAL, GRID_SIZE)
```

---

## Requirements

- Python 3.8+
- No external dependencies (`heapq`, `math`, `random`, `time`, `json` from stdlib)
