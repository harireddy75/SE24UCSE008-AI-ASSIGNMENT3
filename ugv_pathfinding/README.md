# UGV Pathfinding — AI Search Algorithm Suite

A complete implementation of three AI pathfinding algorithms for robotics and navigation:

| Folder | Problem | Algorithm | Terrain |
|---|---|---|---|
| `problem1_dijkstra/` | India road network | Dijkstra / UCS | Graph |
| `problem2_astar_static/` | UGV static battlefield | A* | 70×70 km grid |
| `problem3_dstar_dynamic/` | UGV dynamic battlefield | D* Lite | 70×70 km grid |

---

## Project Structure

```
ugv_pathfinding/
├── README.md                          ← This file
│
├── problem1_dijkstra/
│   ├── dijkstra_india.py              ← Dijkstra's algorithm (UCS)
│   ├── sample_data.json               ← City list & sample queries
│   └── README.md
│
├── problem2_astar_static/
│   ├── astar_ugv_static.py            ← A* search, static obstacles
│   ├── sample_data.json               ← Scenario configs & MoE definitions
│   └── README.md
│
└── problem3_dstar_dynamic/
    ├── dstar_ugv_dynamic.py           ← D* Lite, dynamic obstacles
    ├── sample_data.json               ← Configs, algorithm metadata
    └── README.md
```

---

## Quick Start

```bash
# Problem 1 — Dijkstra on Indian road network
cd problem1_dijkstra
python dijkstra_india.py

# Problem 2 — A* UGV static obstacles
cd ../problem2_astar_static
python astar_ugv_static.py

# Problem 3 — D* Lite UGV dynamic obstacles
cd ../problem3_dstar_dynamic
python dstar_ugv_dynamic.py
```

**Requirements**: Python 3.8+ — no external packages needed.

---

## Algorithm Overview

### Problem 1 — Dijkstra's Algorithm (Uniform-Cost Search)

```
f(n) = g(n)
```

Expands the node with the **lowest cumulative path cost** from the source. Finds shortest road distances between 65 Indian cities across a graph of ~130 bidirectional road edges.

- **Time complexity**: O((V + E) log V) with a min-heap
- **Data structure**: Min-heap priority queue
- **Optimality**: Guaranteed (all edge weights ≥ 0)

### Problem 2 — A* Search (Static Known Obstacles)

```
f(n) = g(n) + h(n)
g(n) = exact cost from start
h(n) = Euclidean distance to goal  (admissible & consistent)
```

A UGV navigates a **70×70 km** grid with **8-directional movement** and a-priori known obstacles. Three density levels: LOW (15%), MEDIUM (30%), HIGH (45%).

- **Optimality**: Guaranteed when `h` is admissible
- **Movement cost**: 1 km (cardinal), √2 km (diagonal)

### Problem 3 — D* Lite (Dynamic Unknown Obstacles)

Plans **goal → start** (reverse). When the UGV's sensor (radius 5 km) reveals hidden obstacles mid-mission, D* Lite **repairs only the affected edges** — no full replan.

- 60% of obstacles are hidden at mission start
- Each replan is `O(k log k)` where `k << |V|`
- Optimal under current sensor knowledge

---

## Conceptual Progression

```
Dijkstra (UCS)         A*                    D* Lite
─────────────────      ──────────────────    ───────────────────────
f(n) = g(n)            f(n) = g(n) + h(n)   f(n) = g(n) + h(n)
No heuristic           Heuristic-guided      Heuristic + incremental
Static graph           Static grid           Dynamic grid
Full info              Full obstacle info    Partial sensor info
Single query           Single plan           Continuous replanning
```

---

## Measures of Effectiveness (All Problems)

| MoE | P1 | P2 | P3 |
|---|---|---|---|
| Path length | ✓ | ✓ | ✓ |
| Nodes visited/explored | ✓ | ✓ | ✓ |
| Algorithm runtime (ms) | ✓ | ✓ | ✓ |
| Optimality guarantee | ✓ | ✓ | ✓ (per knowledge) |
| Detour ratio | — | ✓ | ✓ |
| Replanning events | — | — | ✓ |
| Obstacles discovered | — | — | ✓ |

---

## References

1. Dijkstra, E. W. (1959). *A note on two problems in connexion with graphs.* Numerische Mathematik.
2. Hart, P., Nilsson, N., Raphael, B. (1968). *A Formal Basis for the Heuristic Determination of Minimum Cost Paths.* IEEE Trans. SSC.
3. Koenig, S., Likhachev, M. (2002). *D* Lite.* AAAI Conference on Artificial Intelligence.
4. Russell, S., Norvig, P. (2020). *Artificial Intelligence: A Modern Approach* (4th ed.). Chapter 3.
