# Problem 1 — Dijkstra's Algorithm on Indian Road Network

## Overview

Implements **Dijkstra's Algorithm** (also called **Uniform-Cost Search** in the AI community) to find shortest road distances between cities in India.

### Key Concept
When edge costs vary, the optimal best-first search strategy is to expand the node with the **lowest cumulative path cost** g(n). This is Dijkstra's algorithm:

```
f(n) = g(n)     (no heuristic; purely cost-driven)
```

---

## Algorithm Details

| Property | Value |
|---|---|
| Strategy | Best-First Search with f(n) = g(n) |
| Data structure | Min-Heap Priority Queue |
| Time complexity | O((V + E) log V) |
| Space complexity | O(V + E) |
| Optimality | Guaranteed (all edge weights ≥ 0) |
| Completeness | Yes (finite graph) |

### How it works
1. Initialise: dist[source] = 0, all others = ∞
2. Push source onto min-heap with priority 0
3. Pop the node `u` with lowest cost
4. For each neighbour `v` of `u`: if dist[u] + w(u,v) < dist[v], update dist[v] and push to heap
5. Repeat until heap is empty (or destination is popped for early exit)
6. Reconstruct path using predecessor map

---

## Files

| File | Description |
|---|---|
| `dijkstra_india.py` | Main implementation |
| `sample_data.json` | City list, sample queries, edge count metadata |
| `delhi_all_routes.json` | Auto-generated: all shortest paths from Delhi (created on run) |

---

## Running

```bash
python dijkstra_india.py
```

### Expected output
```
══════════════════════════════════════════════════════════════════════
  DIJKSTRA SHORTEST PATH  ►  Delhi  →  Chennai
══════════════════════════════════════════════════════════════════════
  Path   : Delhi → Agra → ... → Chennai
  Distance: 2174 km
  Hops   : 6

  Measures of Effectiveness (MoE)
  ────────────────────────────────────────
  Nodes in graph                 65
  Nodes visited (expanded)       38
  Path length (edges)            6
  Total road distance            2174 km
  Algorithm runtime              0.183 ms
  Optimality                     Guaranteed
  Completeness                   Yes
══════════════════════════════════════════════════════════════════════
```

---

## Graph Statistics

- **65 cities** across all major Indian states
- **~130 bidirectional edges** (260 directed edges)
- Distances sourced from NHAI highway data + OpenStreetMap approximations
- Coverage: North (Delhi, Punjab, Himachal) → South (TN, Kerala) → East (Bengal, Assam) → West (Gujarat, Rajasthan)

---

## Measures of Effectiveness (MoE)

| MoE | Description |
|---|---|
| **Path length (km)** | Total road distance of the shortest path |
| **Hops** | Number of intermediate cities |
| **Nodes visited** | Computational efficiency indicator |
| **Runtime (ms)** | Wall-clock algorithm execution time |
| **Optimality** | Whether the path is provably shortest |

---

## Difference: Dijkstra vs UCS vs A*

| Algorithm | Evaluation fn | Heuristic | Notes |
|---|---|---|---|
| Dijkstra | g(n) | None | CS community term |
| UCS | g(n) | None | AI community term; identical |
| A* | g(n) + h(n) | Yes | Faster when good heuristic available |

---

## Requirements

- Python 3.8+
- No external dependencies (uses only `heapq`, `json`, `time` from stdlib)
