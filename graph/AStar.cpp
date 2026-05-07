#include "AStar.h"
#include <queue>
#include <cmath>
#include <iostream>
#include <iomanip>
#include <unordered_set>

// ─────────────────────────────────────────────────────────────────────────────
//  AStar.cpp
// ─────────────────────────────────────────────────────────────────────────────

static constexpr float PI      = 3.14159265f;
static constexpr float R_EARTH = 6371.0f; // km

float AStar::haversine(float lat1, float lon1, float lat2, float lon2) {
    float dLat = (lat2 - lat1) * PI / 180.0f;
    float dLon = (lon2 - lon1) * PI / 180.0f;
    float a    = std::sin(dLat/2)*std::sin(dLat/2)
               + std::cos(lat1*PI/180)*std::cos(lat2*PI/180)
               * std::sin(dLon/2)*std::sin(dLon/2);
    return 2 * R_EARTH * std::asin(std::sqrt(a));
}

// ─────────────────────────────────────────────────────────────────────────────
AStarResult AStar::run(const Graph& g, int src, int dst) {
    const float INF = 1e9f;
    int n = g.n;

    std::vector<float> gCost(n, INF); // g(n) = actual cost from src
    std::vector<float> fCost(n, INF); // f(n) = g(n) + h(n)
    std::vector<int>   prev(n, -1);

    // heuristic: straight-line km to destination
    auto h = [&](int node) -> float {
        return haversine(g.nodes[node].lat, g.nodes[node].lon,
                         g.nodes[dst].lat,  g.nodes[dst].lon);
    };

    // min-heap on f(n)
    using P = std::pair<float, int>;
    std::priority_queue<P, std::vector<P>, std::greater<P>> open;

    gCost[src] = 0;
    fCost[src] = h(src);
    open.push({fCost[src], src});

    std::unordered_set<int> closed;
    int nodesExplored = 0;

    while (!open.empty()) {
        auto [f, u] = open.top(); open.pop();

        if (closed.count(u)) continue;
        closed.insert(u);
        nodesExplored++;

        if (u == dst) break;

        for (const Edge& e : g.adj[u]) {
            int   v   = e.to;
            float w   = g.effectiveWeight(e);
            float ng  = gCost[u] + w;
            if (ng < gCost[v]) {
                gCost[v] = ng;
                fCost[v] = ng + h(v);
                prev[v]  = u;
                open.push({fCost[v], v});
            }
        }
    }

    AStarResult res;
    res.cost          = gCost[dst];
    res.nodesExplored = nodesExplored;

    if (gCost[dst] >= INF) return res; // not reachable

    // Reconstruct
    for (int v = dst; v != -1; v = prev[v])
        res.path.push_back(v);
    std::reverse(res.path.begin(), res.path.end());

    return res;
}

// ─────────────────────────────────────────────────────────────────────────────
void AStar::printResult(const Graph& g, const AStarResult& res) {
    std::cout << "\n  ┌─ A* Result ────────────────────────────────\n";
    if (!res.found()) {
        std::cout << "  │  Status : ✗ No path found\n";
    } else {
        std::cout << "  │  Cost   : " << std::fixed << std::setprecision(1)
                  << res.cost << " km (adj)\n";
        std::cout << "  │  Explored: " << res.nodesExplored << " nodes\n";
        std::cout << "  │  Route  : ";
        for (int i = 0; i < (int)res.path.size(); i++) {
            if (i) std::cout << " → ";
            std::cout << g.nodes[res.path[i]].name;
        }
        std::cout << "\n";
    }
    std::cout << "  └────────────────────────────────────────────\n";
}
