#include "Dijkstra.h"
#include <iostream>
#include <iomanip>

// ─────────────────────────────────────────────────────────────────────────────
//  Dijkstra.cpp  —  O(E log V) via min-heap priority_queue
// ─────────────────────────────────────────────────────────────────────────────

ShortestPathResult Dijkstra::run(const Graph& g, int source) {
    const float INF = 1e9f;
    ShortestPathResult res;
    res.source = source;
    res.dist.assign(g.n, INF);
    res.prev.assign(g.n, -1);

    // min-heap: (distance, node)
    using P = std::pair<float, int>;
    std::priority_queue<P, std::vector<P>, std::greater<P>> pq;

    res.dist[source] = 0.0f;
    pq.push({0.0f, source});

    while (!pq.empty()) {
        auto [d, u] = pq.top(); pq.pop();

        // Lazy deletion: skip stale entries
        if (d > res.dist[u]) continue;

        for (const Edge& e : g.adj[u]) {
            float w    = g.effectiveWeight(e);   // dist * congestion
            float newD = res.dist[u] + w;
            if (newD < res.dist[e.to]) {
                res.dist[e.to] = newD;
                res.prev[e.to] = u;
                pq.push({newD, e.to});
            }
        }
    }
    return res;
}

// ─────────────────────────────────────────────────────────────────────────────
std::vector<int> Dijkstra::reconstructPath(const ShortestPathResult& res, int target) {
    std::vector<int> path;
    for (int v = target; v != -1; v = res.prev[v])
        path.push_back(v);
    std::reverse(path.begin(), path.end());
    // If path doesn't start at source → unreachable
    if (!path.empty() && path[0] != res.source) return {};
    return path;
}

// ─────────────────────────────────────────────────────────────────────────────
std::pair<std::vector<int>, float>
Dijkstra::shortestPath(const Graph& g, int src, int dst) {
    auto res  = run(g, src);
    auto path = reconstructPath(res, dst);
    return {path, res.dist[dst]};
}

// ─────────────────────────────────────────────────────────────────────────────
std::vector<std::vector<float>> Dijkstra::allPairs(const Graph& g) {
    int n = g.n;
    std::vector<std::vector<float>> dist(n, std::vector<float>(n, 1e9f));
    for (int i = 0; i < n; i++) {
        auto res = run(g, i);
        dist[i]  = res.dist;
    }
    return dist;
}

// ─────────────────────────────────────────────────────────────────────────────
void Dijkstra::printResult(const Graph& g, const ShortestPathResult& res, int target) {
    auto path = reconstructPath(res, target);
    std::cout << "\n  ┌─ Dijkstra Result ─────────────────────────\n";
    std::cout <<   "  │  Source : " << g.nodes[res.source].name << "\n";
    std::cout <<   "  │  Target : " << g.nodes[target].name << "\n";
    if (path.empty()) {
        std::cout << "  │  Status : ✗ UNREACHABLE\n";
    } else {
        std::cout << "  │  Cost   : " << std::fixed << std::setprecision(1)
                  << res.dist[target] << " km (congestion-adjusted)\n";
        std::cout << "  │  Route  : ";
        for (int i = 0; i < (int)path.size(); i++) {
            if (i) std::cout << " → ";
            std::cout << g.nodes[path[i]].name;
        }
        std::cout << "\n";
    }
    std::cout << "  └────────────────────────────────────────────\n";
}
