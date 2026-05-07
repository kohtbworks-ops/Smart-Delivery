#pragma once
#include "Graph.h"
#include <vector>
#include <queue>
#include <functional>

// ─────────────────────────────────────────────────────────────────────────────
//  Dijkstra.h  —  Single-source shortest path  O(E log V)
//  Handles weighted edges with real-time congestion multipliers
// ─────────────────────────────────────────────────────────────────────────────

struct ShortestPathResult {
    std::vector<float> dist;   // dist[v] = min cost from source to v
    std::vector<int>   prev;   // prev[v] = predecessor on shortest path
    int                source;
    float              totalCost;
    bool               reachable(int v) const { return dist[v] < 1e9f; }
};

class Dijkstra {
public:
    // Run Dijkstra from source node; uses edge.effectiveWeight (dist × congestion)
    static ShortestPathResult run(const Graph& g, int source);

    // Reconstruct path from source → target as ordered list of node IDs
    static std::vector<int> reconstructPath(const ShortestPathResult& res, int target);

    // Point-to-point shortest path + cost
    static std::pair<std::vector<int>, float>
           shortestPath(const Graph& g, int src, int dst);

    // All-pairs shortest paths matrix  (runs n Dijkstras, n = g.nodeCount())
    // Returns dist[i][j] = min cost from i to j
    static std::vector<std::vector<float>>
           allPairs(const Graph& g);

    // Pretty-print result
    static void printResult(const Graph& g, const ShortestPathResult& res, int target);
};
