#include "Graph.h"
#include <iomanip>

// ─────────────────────────────────────────────────────────────────────────────
//  Graph.cpp
// ─────────────────────────────────────────────────────────────────────────────

Graph::Graph(int numNodes) : n(numNodes) {
    nodes.resize(n);
    adj.resize(n);
}

int Graph::addNode(const std::string& name, float lat, float lon) {
    nodes.push_back({n, name, lat, lon});
    adj.push_back({});
    return n++;
}

void Graph::addEdge(int u, int v, int weight, float congestion) {
    adj[u].push_back({v, weight, congestion});
}

void Graph::addBidirectionalEdge(int u, int v, int weight, float congestion) {
    adj[u].push_back({v, weight, congestion});
    adj[v].push_back({u, weight, congestion});
}

float Graph::effectiveWeight(const Edge& e) const {
    return e.weight * e.congestion;
}

int Graph::edgeCount() const {
    int cnt = 0;
    for (auto& edges : adj) cnt += (int)edges.size();
    return cnt;
}

void Graph::print() const {
    std::cout << "\n╔══════════════════════════════════╗\n";
    std::cout <<   "║       DELIVERY ROAD NETWORK      ║\n";
    std::cout <<   "╚══════════════════════════════════╝\n";
    std::cout << "  Nodes: " << n << "  |  Edges: " << edgeCount() << "\n\n";
    for (int u = 0; u < n; u++) {
        std::cout << "  [" << u << "] " << nodes[u].name << "\n";
        for (auto& e : adj[u]) {
            std::cout << "       ──► [" << e.to << "] "
                      << nodes[e.to].name
                      << "  dist=" << e.weight << "km"
                      << "  cong=" << std::fixed << std::setprecision(1)
                      << e.congestion << "x\n";
        }
    }
}

// ─────────────────────────────────────────────────────────────────────────────
//  Sample: 12-node Delhi NCR delivery network
// ─────────────────────────────────────────────────────────────────────────────
Graph Graph::buildSampleNetwork() {
    Graph g;

    //  0  Depot (Central Warehouse, Okhla)
    //  1  Connaught Place
    //  2  Lajpat Nagar
    //  3  Dwarka Sector 10
    //  4  Rohini Sector 3
    //  5  Greater Kailash
    //  6  Noida Sector 18
    //  7  Noida Sector 62
    //  8  Gurgaon Cyber City
    //  9  Faridabad Old City
    // 10  Vasant Kunj
    // 11  Janakpuri

    g.addNode("Depot (Okhla)",       28.55f, 77.27f);   // 0
    g.addNode("Connaught Place",     28.63f, 77.22f);   // 1
    g.addNode("Lajpat Nagar",        28.57f, 77.24f);   // 2
    g.addNode("Dwarka Sec 10",       28.60f, 77.05f);   // 3
    g.addNode("Rohini Sec 3",        28.73f, 77.10f);   // 4
    g.addNode("Greater Kailash",     28.54f, 77.24f);   // 5
    g.addNode("Noida Sec 18",        28.57f, 77.32f);   // 6
    g.addNode("Noida Sec 62",        28.62f, 77.37f);   // 7
    g.addNode("Gurgaon Cyber City",  28.49f, 77.09f);   // 8
    g.addNode("Faridabad Old City",  28.41f, 77.31f);   // 9
    g.addNode("Vasant Kunj",         28.52f, 77.16f);   // 10
    g.addNode("Janakpuri",           28.63f, 77.09f);   // 11

    // (u, v, distance_km, congestion_factor)
    g.addBidirectionalEdge(0,  1,  12, 1.4f);  // Okhla → CP
    g.addBidirectionalEdge(0,  2,   5, 1.1f);  // Okhla → Lajpat
    g.addBidirectionalEdge(0,  5,   4, 1.0f);  // Okhla → GK
    g.addBidirectionalEdge(0,  6,  14, 1.2f);  // Okhla → Noida 18
    g.addBidirectionalEdge(0,  9,  18, 1.0f);  // Okhla → Faridabad
    g.addBidirectionalEdge(1,  2,   8, 1.3f);  // CP → Lajpat
    g.addBidirectionalEdge(1,  4,  22, 1.5f);  // CP → Rohini
    g.addBidirectionalEdge(1, 11,  15, 1.2f);  // CP → Janakpuri
    g.addBidirectionalEdge(2,  5,   4, 1.0f);  // Lajpat → GK
    g.addBidirectionalEdge(2,  6,  12, 1.1f);  // Lajpat → Noida 18
    g.addBidirectionalEdge(3,  8,   8, 1.0f);  // Dwarka → Gurgaon
    g.addBidirectionalEdge(3, 10,   9, 1.1f);  // Dwarka → Vasant Kunj
    g.addBidirectionalEdge(3, 11,  11, 1.2f);  // Dwarka → Janakpuri
    g.addBidirectionalEdge(4, 11,  14, 1.3f);  // Rohini → Janakpuri
    g.addBidirectionalEdge(5, 10,  10, 1.0f);  // GK → Vasant Kunj
    g.addBidirectionalEdge(6,  7,  10, 1.1f);  // Noida 18 → 62
    g.addBidirectionalEdge(7,  1,  20, 1.3f);  // Noida 62 → CP
    g.addBidirectionalEdge(8, 10,   7, 1.0f);  // Gurgaon → Vasant Kunj
    g.addBidirectionalEdge(9,  6,  16, 1.0f);  // Faridabad → Noida
    g.addBidirectionalEdge(10, 11,  12, 1.2f); // Vasant Kunj → Janakpuri
    g.addBidirectionalEdge(11,  1,  13, 1.3f); // Janakpuri → CP

    return g;
}
