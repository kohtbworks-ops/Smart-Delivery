#pragma once
#include "../graph/Graph.h"
#include "../graph/Dijkstra.h"
#include "../graph/TSP.h"
#include "Order.h"
#include <vector>
#include <iostream>
#include <iomanip>

// ─────────────────────────────────────────────────────────────────────────────
//  RouteOptimizer.h (header-only)
//
//  DAA Flow:
//   1. Build all-pairs shortest path matrix via n×Dijkstra  → O(n · E log V)
//   2. For each vehicle's assigned stops, solve TSP sub-problem
//      Small (≤20 stops): Held-Karp exact DP
//      Large (>20 stops): NearestNeighbor + 2-opt refinement
//   3. Map TSP stop-order back to graph node sequence
// ─────────────────────────────────────────────────────────────────────────────

struct OptimizedRoute {
    int              vehicleId;
    std::vector<int> nodeSequence;  // full graph node path (includes intermediate nodes)
    std::vector<int> stopSequence;  // just the delivery stop nodes in order
    float            totalDistance;
    TSPResult        tspResult;
};

class RouteOptimizer {
public:
    // Build the global distance matrix (used by all vehicles)
    static std::vector<std::vector<float>>
    buildDistMatrix(const Graph& g) {
        return Dijkstra::allPairs(g);  // O(n² log n)
    }

    // Optimize route for one vehicle given its assigned stops
    static OptimizedRoute optimize(const Graph& g,
                                   const std::vector<std::vector<float>>& globalDist,
                                   const Vehicle& vehicle) {
        std::vector<int> stops = vehicle.route; // stop node IDs

        if (stops.empty()) {
            return { vehicle.id, {}, {}, 0.0f, {} };
        }

        // Build sub-matrix: [depot, stop1, stop2, ...]
        std::vector<int> nodes;
        nodes.push_back(vehicle.depot);
        for (int s : stops) nodes.push_back(s);

        int m = (int)nodes.size();
        std::vector<std::vector<float>> subDist(m, std::vector<float>(m, 0));
        for (int i = 0; i < m; i++)
            for (int j = 0; j < m; j++)
                subDist[i][j] = globalDist[nodes[i]][nodes[j]];

        // Choose algorithm based on problem size
        TSPResult tspRes;
        if (m <= 12) {
            tspRes = TSP::heldKarp(subDist);
            // Refine with 2-opt (even exact solution benefits from numerical stability)
        } else {
            tspRes = TSP::nearestNeighbor(subDist);
            tspRes = TSP::twoOpt(subDist, tspRes);
        }

        // Map sub-indices back to global node IDs
        OptimizedRoute route;
        route.vehicleId    = vehicle.id;
        route.totalDistance = tspRes.totalCost;
        route.tspResult    = tspRes;

        for (int idx : tspRes.tour) {
            route.stopSequence.push_back(nodes[idx]);
        }

        // Expand each hop via actual shortest path
        for (int i = 0; i + 1 < (int)route.stopSequence.size(); i++) {
            auto [path, _] = Dijkstra::shortestPath(
                g, route.stopSequence[i], route.stopSequence[i+1]);
            for (int k = (i == 0 ? 0 : 1); k < (int)path.size(); k++)
                route.nodeSequence.push_back(path[k]);
        }

        return route;
    }

    // Optimize all vehicles
    static std::vector<OptimizedRoute>
    optimizeAll(const Graph& g,
                const std::vector<std::vector<float>>& globalDist,
                const std::vector<Vehicle>& vehicles) {
        std::vector<OptimizedRoute> results;
        for (const Vehicle& v : vehicles)
            results.push_back(optimize(g, globalDist, v));
        return results;
    }

    // Pretty-print all routes
    static void printRoutes(const Graph& g,
                             const std::vector<OptimizedRoute>& routes,
                             const std::vector<Vehicle>& vehicles) {
        std::cout << "\n  ╔══════════════════════════════════════════════╗\n";
        std::cout <<   "  ║         OPTIMIZED ROUTE PLAN                ║\n";
        std::cout <<   "  ╠══════════════════════════════════════════════╣\n";

        float totalKm = 0;
        for (const OptimizedRoute& r : routes) {
            const Vehicle& v = vehicles[r.vehicleId];
            std::cout << "  ║  " << v.name
                      << "  [" << r.tspResult.algorithm << "]\n";
            std::cout << "  ║    Distance: " << std::fixed << std::setprecision(1)
                      << r.totalDistance << " km\n";
            std::cout << "  ║    Stops   : ";
            for (int i = 0; i < (int)r.stopSequence.size(); i++) {
                if (i) std::cout << " → ";
                std::cout << g.nodes[r.stopSequence[i]].name;
            }
            std::cout << "\n  ║\n";
            totalKm += r.totalDistance;
        }

        std::cout << "  ║  Total fleet distance: "
                  << std::fixed << std::setprecision(1) << totalKm << " km\n";
        std::cout << "  ╚══════════════════════════════════════════════╝\n";
    }
};
