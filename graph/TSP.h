#pragma once
#include <vector>
#include <string>
#include <climits>

// ─────────────────────────────────────────────────────────────────────────────
//  TSP.h  —  Traveling Salesman Problem solvers
//
//  Two algorithms provided:
//   1. Nearest Neighbor Heuristic  O(n²)          — fast, ~25% above optimal
//   2. Held-Karp Dynamic Programming O(n² · 2ⁿ)   — exact, feasible n ≤ 20
//
//  Input: distance matrix dist[i][j] between n delivery stops
//  Output: ordered tour visiting all stops once, returning to depot (index 0)
// ─────────────────────────────────────────────────────────────────────────────

struct TSPResult {
    std::vector<int> tour;        // ordered stop indices (starts & ends at 0)
    float            totalCost;   // total tour distance
    std::string      algorithm;   // "NearestNeighbor" or "HeldKarp"
    bool             isOptimal;   // true only for HeldKarp
};

class TSP {
public:
    // ── Nearest Neighbor Heuristic ─────────────────────────────────────────
    // Start at depot (0), always go to closest unvisited stop.
    // O(n²) — good for large n (> 20 stops)
    static TSPResult nearestNeighbor(const std::vector<std::vector<float>>& dist);

    // ── Held-Karp DP (Exact) ──────────────────────────────────────────────
    // dp[S][v] = min cost to visit all nodes in bitmask S, ending at v
    // O(n² · 2ⁿ) — exact optimal, use for n ≤ 20
    static TSPResult heldKarp(const std::vector<std::vector<float>>& dist);

    // ── 2-opt Local Search Improvement ────────────────────────────────────
    // Post-process any tour: repeatedly reverse sub-segments if it reduces cost
    static TSPResult twoOpt(const std::vector<std::vector<float>>& dist,
                             TSPResult initial);

    // Compute tour cost from ordered stop list
    static float tourCost(const std::vector<std::vector<float>>& dist,
                           const std::vector<int>& tour);

    // Pretty-print comparison of multiple results
    static void printComparison(const std::vector<TSPResult>& results,
                                 const std::vector<std::string>& nodeNames);
};
