#pragma once
#include "Graph.h"
#include <vector>
#include <functional>

// ─────────────────────────────────────────────────────────────────────────────
//  AStar.h  —  A* optimal pathfinding with GPS heuristic
//  Uses Haversine distance as h(n) — admissible because straight-line ≤ road dist
// ─────────────────────────────────────────────────────────────────────────────

struct AStarResult {
    std::vector<int>  path;        // ordered node IDs
    float             cost;        // total effective cost (km × congestion)
    int               nodesExplored;
    bool              found() const { return !path.empty(); }
};

class AStar {
public:
    // Run A* from src to dst; heuristic = Haversine(node, dst)
    static AStarResult run(const Graph& g, int src, int dst);

    // Haversine great-circle distance in km between two lat/lon points
    static float haversine(float lat1, float lon1, float lat2, float lon2);

    // Pretty-print
    static void printResult(const Graph& g, const AStarResult& res);
};
