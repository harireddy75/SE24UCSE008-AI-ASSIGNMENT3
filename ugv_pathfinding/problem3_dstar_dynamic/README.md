# Problem 3 — D* Lite for UGV Navigation (Dynamic Unknown Obstacles)

## Overview

This extends Problem 2 by **relaxing the static obstacle assumption**. In real battlefields:
- Obstacles can be **unknown a-priori** (IEDs, enemy units, debris)
- The UGV has a **finite sensor radius** (5 km visibility)
- When obstacles are discovered, the path must be **repaired efficiently**

The algorithm used is **D\* Lite** (Dynamic A-star Lite), which plans in reverse (goal → start) and performs **incremental repair** when the environment changes.

---

## Key Insight: Why Not Just Rerun A*?

When a new obstacle is discovered at a single cell, only a small number of edges become invalid. Re-running A* from scratch ignores all previous computation. D* Lite **repairs only the affected portion** of the graph — typically `O(k log k)` operations where `k` is the number of inconsistent vertices, far smaller than the full graph.

---

## Algorithm — D* Lite

### State variables
| Variable | Meaning |
|---|---|
| `g(s)` | Estimated cost from state `s` to goal |
| `rhs(s)` | One-step lookahead: min over successors of `cost(s,s') + g(s')` |
| `km` | Accumulated key correction as UGV moves |

### Local consistency
A node `s` is **locally consistent** when `g(s) == rhs(s)`. Only inconsistent nodes are maintained in the priority queue `U`.

### Priority key
```
key(s) = [min(g(s), rhs(s)) + h(s_current, s) + km, min(g(s), rhs(s))]
```

### Navigation loop
```
1. ComputeShortestPath()          # Initial plan: goal → start
2. While UGV ≠ goal:
   a. Sense() → detect new hidden obstacles within sensor radius
   b. If new obstacles found:
        - Update affected edge costs in D* Lite
        - Update km to account for UGV movement
        - ComputeShortestPath()  ← INCREMENTAL REPAIR ONLY
   c. Move() → greedy step: move to neighbour with min (cost + g(neighbour))
```

---

## Dynamic Obstacle Simulation

- **Hidden fraction**: 60% of obstacles are **unknown** to the UGV at mission start
- **Sensor radius**: UGV detects hidden obstacles within **5 km**
- As the UGV moves forward, its sensor cone reveals obstacles
- Each discovery may trigger a local replan

---

## Files

| File | Description |
|---|---|
| `dstar_ugv_dynamic.py` | Full D* Lite implementation + simulation |
| `sample_data.json` | Configurations, algorithm metadata, scenario definitions |
| `result_dstar_low.json` | Auto-generated result (LOW density) |
| `result_dstar_medium.json` | Auto-generated result (MEDIUM density) |
| `result_dstar_high.json` | Auto-generated result (HIGH density) |

---

## Running

```bash
python dstar_ugv_dynamic.py
```

### Sample output
```
D* Lite path map (1 char = 2×2 km cells):
  ┌────────────────────────────────────┐
  │ S··                                │
  │  ·█····                            │
  │     ·▒▒···                         │
  │        ·····██                     │
  │              ···G                  │
  └────────────────────────────────────┘

═══════════════════════════════════════════════════════
  D* LITE — DYNAMIC UGV NAVIGATION MoE
═══════════════════════════════════════════════════════

  Mission Outcome
  ─────────────────────────────────────────────────────
  Goal reached                           YES
  Total travel distance (km)             107.83
  Steps taken                            94

  Planning Efficiency
  ─────────────────────────────────────────────────────
  Number of replanning events            7
  Obstacles discovered in-mission        23
  Cells explored                         142
  Total elapsed time (ms)                12.447
  Detour ratio                           1.101×
═══════════════════════════════════════════════════════
```

---

## Measures of Effectiveness (MoE)

| MoE | Description |
|---|---|
| **Goal reached** | Mission success indicator |
| **Total travel distance (km)** | Actual path cost including all detours |
| **Steps taken** | Number of 1 km moves made |
| **Replanning events** | How many times the plan was repaired |
| **Obstacles discovered** | Hidden obstacles revealed by sensor |
| **Detour ratio** | actual_km / straight_line_km |
| **Elapsed time (ms)** | Total wall-clock navigation time |

---

## Comparison: A* vs D* Lite

| Property | A* (Problem 2) | D* Lite (Problem 3) |
|---|---|---|
| Obstacle knowledge | Full (a-priori) | Partial (sensor-revealed) |
| Planning | One-shot | Incremental repair |
| Replan cost | Full O((V+E)logV) | Local O(k log k), k << V |
| Optimality | Globally optimal | Optimal given current info |
| Use case | Static, known terrain | Dynamic, uncertain terrain |

---

## Requirements

- Python 3.8+
- No external dependencies (stdlib only: `heapq`, `math`, `random`, `time`, `json`)
