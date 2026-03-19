"""
Problem 1: Dijkstra's Algorithm (Uniform-Cost Search) for Indian Cities
=======================================================================
Finds the shortest road distance between any two cities in India.
Uses a min-heap priority queue for optimal performance: O((V + E) log V).

Algorithm:
  - Evaluation function f(n) = g(n) where g(n) is the cumulative road cost
    from the source to node n.
  - At each step, the node with the lowest g(n) is expanded first.
  - This is identical to Uniform-Cost Search (UCS) from the AI literature.
"""

import heapq
import json
import time
from typing import Dict, List, Tuple, Optional

# ---------------------------------------------------------------------------
# Road network: approximate driving distances in kilometres (bidirectional)
# Source: National Highways Authority of India + OpenStreetMap data
# ---------------------------------------------------------------------------
INDIA_ROAD_GRAPH: Dict[str, List[Tuple[str, int]]] = {
    "Delhi": [
        ("Chandigarh", 248), ("Jaipur", 282), ("Agra", 233),
        ("Lucknow", 555), ("Amritsar", 452), ("Dehradun", 302),
        ("Mathura", 182), ("Meerut", 68)
    ],
    "Chandigarh": [
        ("Delhi", 248), ("Amritsar", 229), ("Shimla", 116),
        ("Jalandhar", 143), ("Dehradun", 172)
    ],
    "Amritsar": [
        ("Chandigarh", 229), ("Delhi", 452), ("Jalandhar", 81),
        ("Ludhiana", 142)
    ],
    "Jalandhar": [
        ("Amritsar", 81), ("Chandigarh", 143), ("Ludhiana", 59)
    ],
    "Ludhiana": [
        ("Jalandhar", 59), ("Amritsar", 142), ("Chandigarh", 96)
    ],
    "Shimla": [
        ("Chandigarh", 116), ("Dehradun", 194)
    ],
    "Dehradun": [
        ("Delhi", 302), ("Chandigarh", 172), ("Shimla", 194),
        ("Haridwar", 52)
    ],
    "Haridwar": [
        ("Dehradun", 52), ("Lucknow", 411)
    ],
    "Jaipur": [
        ("Delhi", 282), ("Agra", 237), ("Ajmer", 131),
        ("Jodhpur", 335), ("Ahmedabad", 670), ("Mathura", 176)
    ],
    "Ajmer": [
        ("Jaipur", 131), ("Jodhpur", 203), ("Udaipur", 282)
    ],
    "Jodhpur": [
        ("Jaipur", 335), ("Ajmer", 203), ("Ahmedabad", 492),
        ("Udaipur", 250), ("Bikaner", 250)
    ],
    "Bikaner": [
        ("Jodhpur", 250), ("Jaipur", 329)
    ],
    "Udaipur": [
        ("Ajmer", 282), ("Jodhpur", 250), ("Ahmedabad", 262)
    ],
    "Agra": [
        ("Delhi", 233), ("Jaipur", 237), ("Lucknow", 363),
        ("Mathura", 58), ("Gwalior", 120), ("Kanpur", 305)
    ],
    "Mathura": [
        ("Delhi", 182), ("Agra", 58), ("Jaipur", 176)
    ],
    "Meerut": [
        ("Delhi", 68), ("Lucknow", 464)
    ],
    "Gwalior": [
        ("Agra", 120), ("Bhopal", 423), ("Jhansi", 103)
    ],
    "Jhansi": [
        ("Gwalior", 103), ("Bhopal", 319), ("Lucknow", 330),
        ("Kanpur", 249)
    ],
    "Lucknow": [
        ("Delhi", 555), ("Agra", 363), ("Kanpur", 84),
        ("Varanasi", 298), ("Allahabad", 212), ("Patna", 561),
        ("Jhansi", 330), ("Haridwar", 411)
    ],
    "Kanpur": [
        ("Lucknow", 84), ("Agra", 305), ("Allahabad", 193),
        ("Jhansi", 249)
    ],
    "Allahabad": [
        ("Kanpur", 193), ("Lucknow", 212), ("Varanasi", 121),
        ("Patna", 444)
    ],
    "Varanasi": [
        ("Allahabad", 121), ("Lucknow", 298), ("Patna", 246),
        ("Gaya", 238)
    ],
    "Patna": [
        ("Varanasi", 246), ("Allahabad", 444), ("Lucknow", 561),
        ("Gaya", 101), ("Kolkata", 600), ("Ranchi", 330)
    ],
    "Gaya": [
        ("Patna", 101), ("Varanasi", 238), ("Ranchi", 233),
        ("Kolkata", 498)
    ],
    "Ranchi": [
        ("Patna", 330), ("Gaya", 233), ("Kolkata", 411),
        ("Jamshedpur", 127), ("Dhanbad", 158)
    ],
    "Jamshedpur": [
        ("Ranchi", 127), ("Kolkata", 286), ("Dhanbad", 131),
        ("Bhubaneswar", 398)
    ],
    "Dhanbad": [
        ("Ranchi", 158), ("Jamshedpur", 131), ("Kolkata", 263)
    ],
    "Kolkata": [
        ("Patna", 600), ("Gaya", 498), ("Ranchi", 411),
        ("Jamshedpur", 286), ("Dhanbad", 263), ("Bhubaneswar", 440),
        ("Siliguri", 570)
    ],
    "Siliguri": [
        ("Kolkata", 570), ("Guwahati", 452)
    ],
    "Guwahati": [
        ("Siliguri", 452)
    ],
    "Bhubaneswar": [
        ("Kolkata", 440), ("Jamshedpur", 398), ("Visakhapatnam", 443),
        ("Raipur", 440)
    ],
    "Ahmedabad": [
        ("Mumbai", 524), ("Jaipur", 670), ("Jodhpur", 492),
        ("Udaipur", 262), ("Surat", 268), ("Vadodara", 111)
    ],
    "Vadodara": [
        ("Ahmedabad", 111), ("Surat", 152), ("Mumbai", 410),
        ("Indore", 393)
    ],
    "Surat": [
        ("Ahmedabad", 268), ("Vadodara", 152), ("Mumbai", 289)
    ],
    "Mumbai": [
        ("Ahmedabad", 524), ("Surat", 289), ("Vadodara", 410),
        ("Pune", 149), ("Nashik", 167), ("Aurangabad", 331),
        ("Goa", 597)
    ],
    "Nashik": [
        ("Mumbai", 167), ("Pune", 214), ("Aurangabad", 240)
    ],
    "Pune": [
        ("Mumbai", 149), ("Nashik", 214), ("Aurangabad", 234),
        ("Hyderabad", 559), ("Solapur", 253), ("Kolhapur", 228)
    ],
    "Aurangabad": [
        ("Mumbai", 331), ("Nashik", 240), ("Pune", 234),
        ("Nagpur", 498), ("Hyderabad", 548)
    ],
    "Kolhapur": [
        ("Pune", 228), ("Goa", 215), ("Hubli", 206)
    ],
    "Goa": [
        ("Mumbai", 597), ("Kolhapur", 215), ("Hubli", 218),
        ("Mangalore", 352)
    ],
    "Nagpur": [
        ("Aurangabad", 498), ("Bhopal", 346), ("Raipur", 294),
        ("Hyderabad", 501), ("Jabalpur", 344), ("Amravati", 152)
    ],
    "Amravati": [
        ("Nagpur", 152), ("Aurangabad", 350)
    ],
    "Jabalpur": [
        ("Nagpur", 344), ("Bhopal", 325), ("Raipur", 352),
        ("Allahabad", 404)
    ],
    "Bhopal": [
        ("Nagpur", 346), ("Indore", 192), ("Gwalior", 423),
        ("Jhansi", 319), ("Jabalpur", 325)
    ],
    "Indore": [
        ("Bhopal", 192), ("Vadodara", 393), ("Ahmedabad", 530),
        ("Ujjain", 56), ("Kota", 330)
    ],
    "Ujjain": [
        ("Indore", 56), ("Kota", 277)
    ],
    "Kota": [
        ("Ujjain", 277), ("Indore", 330), ("Jaipur", 249),
        ("Ajmer", 199)
    ],
    "Raipur": [
        ("Nagpur", 294), ("Bhubaneswar", 440), ("Jabalpur", 352),
        ("Visakhapatnam", 537)
    ],
    "Hyderabad": [
        ("Pune", 559), ("Aurangabad", 548), ("Nagpur", 501),
        ("Bangalore", 574), ("Chennai", 626), ("Visakhapatnam", 625),
        ("Warangal", 148), ("Solapur", 397)
    ],
    "Solapur": [
        ("Pune", 253), ("Hyderabad", 397)
    ],
    "Warangal": [
        ("Hyderabad", 148), ("Visakhapatnam", 472)
    ],
    "Visakhapatnam": [
        ("Bhubaneswar", 443), ("Hyderabad", 625), ("Raipur", 537),
        ("Warangal", 472), ("Vijayawada", 347)
    ],
    "Vijayawada": [
        ("Visakhapatnam", 347), ("Hyderabad", 274), ("Chennai", 428)
    ],
    "Bangalore": [
        ("Hyderabad", 574), ("Chennai", 346), ("Mysore", 144),
        ("Hubli", 414), ("Coimbatore", 364), ("Mangalore", 371)
    ],
    "Hubli": [
        ("Bangalore", 414), ("Goa", 218), ("Kolhapur", 206),
        ("Mangalore", 199)
    ],
    "Mangalore": [
        ("Bangalore", 371), ("Goa", 352), ("Hubli", 199),
        ("Coimbatore", 341), ("Calicut", 196)
    ],
    "Calicut": [
        ("Mangalore", 196), ("Kochi", 189), ("Coimbatore", 195)
    ],
    "Kochi": [
        ("Calicut", 189), ("Thiruvananthapuram", 201),
        ("Coimbatore", 193)
    ],
    "Thiruvananthapuram": [
        ("Kochi", 201), ("Madurai", 219), ("Coimbatore", 300)
    ],
    "Mysore": [
        ("Bangalore", 144), ("Coimbatore", 222), ("Mangalore", 228)
    ],
    "Coimbatore": [
        ("Bangalore", 364), ("Mysore", 222), ("Chennai", 504),
        ("Madurai", 210), ("Calicut", 195), ("Kochi", 193),
        ("Mangalore", 341), ("Thiruvananthapuram", 300)
    ],
    "Madurai": [
        ("Coimbatore", 210), ("Chennai", 462), ("Thiruvananthapuram", 219),
        ("Tirunelveli", 160)
    ],
    "Tirunelveli": [
        ("Madurai", 160), ("Thiruvananthapuram", 98)
    ],
    "Chennai": [
        ("Bangalore", 346), ("Hyderabad", 626), ("Vijayawada", 428),
        ("Coimbatore", 504), ("Madurai", 462), ("Vellore", 140)
    ],
    "Vellore": [
        ("Chennai", 140), ("Bangalore", 215)
    ],
}

# ---------------------------------------------------------------------------
# Priority Queue (Min-Heap) helper
# ---------------------------------------------------------------------------
class MinHeap:
    def __init__(self):
        self._data: List[Tuple[float, int, str]] = []
        self._counter = 0  # tiebreaker

    def push(self, priority: float, item: str):
        heapq.heappush(self._data, (priority, self._counter, item))
        self._counter += 1

    def pop(self) -> Tuple[float, str]:
        priority, _, item = heapq.heappop(self._data)
        return priority, item

    def is_empty(self) -> bool:
        return len(self._data) == 0


# ---------------------------------------------------------------------------
# Dijkstra's Algorithm (Uniform-Cost Search)
# ---------------------------------------------------------------------------
def dijkstra(graph: Dict[str, List[Tuple[str, int]]],
             source: str,
             destination: Optional[str] = None
             ) -> Tuple[Dict[str, float], Dict[str, Optional[str]], int, float]:
    """
    Run Dijkstra's algorithm from `source`.

    Returns:
        dist        – shortest distance to every reachable city
        prev        – predecessor map for path reconstruction
        nodes_visited – count of nodes expanded
        elapsed_ms  – wall-clock time in milliseconds
    """
    if source not in graph:
        raise ValueError(f"Source city '{source}' not in graph.")

    dist: Dict[str, float] = {city: float('inf') for city in graph}
    prev: Dict[str, Optional[str]] = {city: None for city in graph}
    dist[source] = 0.0
    nodes_visited = 0

    pq = MinHeap()
    pq.push(0.0, source)
    visited = set()

    t0 = time.perf_counter()

    while not pq.is_empty():
        cost, u = pq.pop()

        if u in visited:
            continue
        visited.add(u)
        nodes_visited += 1

        # Early exit if we only care about one destination
        if destination and u == destination:
            break

        for v, weight in graph.get(u, []):
            new_cost = cost + weight
            if new_cost < dist[v]:
                dist[v] = new_cost
                prev[v] = u
                pq.push(new_cost, v)

    elapsed_ms = (time.perf_counter() - t0) * 1000
    return dist, prev, nodes_visited, elapsed_ms


def reconstruct_path(prev: Dict[str, Optional[str]],
                     source: str, destination: str) -> List[str]:
    """Trace back through the predecessor map to reconstruct the path."""
    path = []
    cur = destination
    while cur is not None:
        path.append(cur)
        cur = prev[cur]
    path.reverse()
    if path[0] != source:
        return []          # no path found
    return path


# ---------------------------------------------------------------------------
# Reporting helpers
# ---------------------------------------------------------------------------
def print_separator(char="─", width=70):
    print(char * width)

def print_all_distances(dist: Dict[str, float], source: str):
    """Pretty-print all shortest distances from source."""
    print_separator()
    print(f"  Shortest distances from  ► {source}")
    print_separator()
    reachable = [(d, c) for c, d in dist.items() if d < float('inf') and c != source]
    reachable.sort()
    for d, city in reachable:
        bar_len = int(d / 50)
        bar = "█" * min(bar_len, 25)
        print(f"  {city:<22} {d:>6.0f} km  {bar}")
    unreachable = [c for c, d in dist.items() if d == float('inf')]
    if unreachable:
        print(f"\n  Unreachable: {', '.join(unreachable)}")
    print_separator()

def print_path_result(path: List[str], dist: float,
                      source: str, destination: str,
                      nodes_visited: int, elapsed_ms: float):
    """Display the result for a specific source→destination query."""
    print_separator("═")
    print(f"  DIJKSTRA SHORTEST PATH  ►  {source}  →  {destination}")
    print_separator("═")

    if not path:
        print("  No path found.")
        return

    print(f"  Path   : {' → '.join(path)}")
    print(f"  Distance: {dist:.0f} km")
    print(f"  Hops   : {len(path) - 1}")
    print()
    print("  Measures of Effectiveness (MoE)")
    print_separator("─", 40)
    print(f"  {'Nodes in graph':<30} {len(INDIA_ROAD_GRAPH)}")
    print(f"  {'Nodes visited (expanded)':<30} {nodes_visited}")
    print(f"  {'Path length (edges)':<30} {len(path) - 1}")
    print(f"  {'Total road distance':<30} {dist:.0f} km")
    print(f"  {'Algorithm runtime':<30} {elapsed_ms:.3f} ms")
    print(f"  {'Optimality':<30} Guaranteed (admissible h=0)")
    print(f"  {'Completeness':<30} Yes (finite positive weights)")
    print_separator("═")

def export_results_json(source: str,
                        dist: Dict[str, float],
                        prev: Dict[str, Optional[str]]) -> str:
    """Export all shortest paths from source to a JSON string."""
    results = {}
    for city in dist:
        if city == source or dist[city] == float('inf'):
            continue
        path = reconstruct_path(prev, source, city)
        results[city] = {
            "distance_km": dist[city],
            "path": path,
            "hops": len(path) - 1
        }
    return json.dumps({"source": source, "routes": results}, indent=2)


# ---------------------------------------------------------------------------
# Main demo
# ---------------------------------------------------------------------------
def main():
    print("\n" + "═" * 70)
    print("  DIJKSTRA'S ALGORITHM — INDIA ROAD NETWORK")
    print("  (Uniform-Cost Search / Best-First with g(n) only)")
    print("═" * 70 + "\n")

    # --- Single pair query ---
    src, dst = "Delhi", "Chennai"
    dist_map, prev_map, visited, elapsed = dijkstra(INDIA_ROAD_GRAPH, src, dst)
    path = reconstruct_path(prev_map, src, dst)
    print_path_result(path, dist_map[dst], src, dst, visited, elapsed)

    print()

    # --- All-distances from Mumbai ---
    src2 = "Mumbai"
    dist_map2, prev_map2, visited2, elapsed2 = dijkstra(INDIA_ROAD_GRAPH, src2)
    print_all_distances(dist_map2, src2)
    print(f"\n  Nodes visited: {visited2}  |  Runtime: {elapsed2:.3f} ms\n")

    # --- A few more sample queries ---
    queries = [
        ("Kolkata", "Bangalore"),
        ("Amritsar", "Thiruvananthapuram"),
        ("Guwahati", "Goa"),
        ("Shimla", "Madurai"),
    ]
    for s, d in queries:
        dm, pm, nv, el = dijkstra(INDIA_ROAD_GRAPH, s, d)
        p = reconstruct_path(pm, s, d)
        if p:
            print(f"  {s:<22} → {d:<22} | {dm[d]:>6.0f} km | {len(p)-1} hops | {nv} nodes | {el:.2f} ms")
        else:
            print(f"  {s:<22} → {d:<22} | No path found")

    print()
    print_separator()

    # --- Export JSON for one source ---
    json_out = export_results_json("Delhi", dist_map2, prev_map2)
    with open("delhi_all_routes.json", "w") as f:
        f.write(json_out)
    print("  Exported all routes from Mumbai → delhi_all_routes.json")
    print_separator()
    print()


if __name__ == "__main__":
    main()
