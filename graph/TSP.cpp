#include "TSP.h"
#include <iostream>
#include <iomanip>
#include <algorithm>
#include <climits>
#include <cmath>

// ─────────────────────────────────────────────────────────────────────────────
//  TSP.cpp
// ─────────────────────────────────────────────────────────────────────────────

// ── Tour cost helper ─────────────────────────────────────────────────────────
float TSP::tourCost(const std::vector<std::vector<float>>& dist,
                    const std::vector<int>& tour) {
    float cost = 0;
    for (int i = 0; i + 1 < (int)tour.size(); i++)
        cost += dist[tour[i]][tour[i+1]];
    return cost;
}

// ── 1. Nearest Neighbor Heuristic  O(n²) ────────────────────────────────────
TSPResult TSP::nearestNeighbor(const std::vector<std::vector<float>>& dist) {
    int n = (int)dist.size();
    std::vector<bool> visited(n, false);
    std::vector<int>  tour;
    tour.reserve(n + 1);

    int cur = 0;
    tour.push_back(0);
    visited[0] = true;

    for (int step = 1; step < n; step++) {
        float bestD = 1e9f;
        int   bestV = -1;
        for (int v = 0; v < n; v++) {
            if (!visited[v] && dist[cur][v] < bestD) {
                bestD = dist[cur][v];
                bestV = v;
            }
        }
        tour.push_back(bestV);
        visited[bestV] = true;
        cur = bestV;
    }
    tour.push_back(0); // return to depot

    return { tour, tourCost(dist, tour), "NearestNeighbor", false };
}

// ── 2. Held-Karp Dynamic Programming  O(n² · 2ⁿ) ───────────────────────────
TSPResult TSP::heldKarp(const std::vector<std::vector<float>>& dist) {
    int n = (int)dist.size();
    if (n > 20) {
        std::cerr << "[TSP] Held-Karp: n=" << n
                  << " too large. Use NearestNeighbor for n > 20.\n";
        return nearestNeighbor(dist);
    }

    const float INF = 1e9f;
    int states = 1 << n;

    // dp[mask][v] = min cost to start at 0, visit all nodes in mask, end at v
    std::vector<std::vector<float>> dp(states, std::vector<float>(n, INF));
    std::vector<std::vector<int>>   parent(states, std::vector<int>(n, -1));

    dp[1][0] = 0.0f;  // at depot, only depot visited (mask bit 0 set)

    for (int mask = 1; mask < states; mask++) {
        for (int u = 0; u < n; u++) {
            if (!(mask & (1 << u))) continue;   // u not in current set
            if (dp[mask][u] >= INF)  continue;
            // Try extending to v
            for (int v = 0; v < n; v++) {
                if (mask & (1 << v)) continue;  // v already visited
                int   nmask = mask | (1 << v);
                float newD  = dp[mask][u] + dist[u][v];
                if (newD < dp[nmask][v]) {
                    dp[nmask][v]     = newD;
                    parent[nmask][v] = u;
                }
            }
        }
    }

    // Find best final node to return to depot
    int   fullMask = states - 1;
    float bestCost = INF;
    int   lastNode = -1;
    for (int v = 1; v < n; v++) {
        float total = dp[fullMask][v] + dist[v][0];
        if (total < bestCost) {
            bestCost = total;
            lastNode = v;
        }
    }

    // Reconstruct tour
    std::vector<int> tour;
    int mask = fullMask, cur = lastNode;
    while (cur != -1) {
        tour.push_back(cur);
        int prev = parent[mask][cur];
        mask ^= (1 << cur);
        cur = prev;
    }
    std::reverse(tour.begin(), tour.end());
    tour.push_back(0); // close tour

    return { tour, bestCost, "HeldKarp", true };
}

// ── 3. 2-Opt Local Search Improvement ────────────────────────────────────────
TSPResult TSP::twoOpt(const std::vector<std::vector<float>>& dist,
                       TSPResult res) {
    bool improved = true;
    int  n        = (int)res.tour.size() - 1; // exclude closing depot

    while (improved) {
        improved = false;
        for (int i = 1; i < n - 1; i++) {
            for (int j = i + 1; j < n; j++) {
                // Current cost of edges (i-1→i) and (j→j+1)
                float before = dist[res.tour[i-1]][res.tour[i]]
                             + dist[res.tour[j]][res.tour[j+1]];
                // Cost if we reverse segment [i..j]
                float after  = dist[res.tour[i-1]][res.tour[j]]
                             + dist[res.tour[i]][res.tour[j+1]];
                if (after < before - 1e-6f) {
                    // Reverse segment
                    std::reverse(res.tour.begin() + i,
                                 res.tour.begin() + j + 1);
                    res.totalCost -= (before - after);
                    improved = true;
                }
            }
        }
    }
    res.algorithm += "+2Opt";
    return res;
}

// ── Pretty print ─────────────────────────────────────────────────────────────
void TSP::printComparison(const std::vector<TSPResult>& results,
                           const std::vector<std::string>& nodeNames) {
    std::cout << "\n  ╔══════════════════════════════════════════════╗\n";
    std::cout <<   "  ║            TSP ALGORITHM COMPARISON         ║\n";
    std::cout <<   "  ╠══════════════════════════════════════════════╣\n";
    for (auto& r : results) {
        std::cout << "  ║  " << std::left << std::setw(22) << r.algorithm
                  << "  Cost: " << std::fixed << std::setprecision(1)
                  << std::right << std::setw(7) << r.totalCost << " km"
                  << (r.isOptimal ? "  ★" : "   ")
                  << "  ║\n";
        std::cout << "  ║   Tour: ";
        for (int i = 0; i < (int)r.tour.size(); i++) {
            if (i) std::cout << " → ";
            if (!nodeNames.empty())
                std::cout << nodeNames[r.tour[i]];
            else
                std::cout << r.tour[i];
        }
        std::cout << "\n  ║\n";
    }
    std::cout << "  ╚══════════════════════════════════════════════╝\n";
}
