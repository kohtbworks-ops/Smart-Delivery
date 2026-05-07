#pragma once
#include <vector>
#include <string>
#include <unordered_map>
#include <iostream>
#include <climits>

// ─────────────────────────────────────────────────────────────────────────────
//  Graph.h  —  Weighted directed graph (adjacency list)
//  Used for city/zone road network in delivery routing
// ─────────────────────────────────────────────────────────────────────────────

struct Edge {
    int   to;        // destination node index
    int   weight;    // road distance in km (or travel time in minutes)
    float congestion; // 1.0 = clear, >1.0 = traffic multiplier
};

struct Node {
    int         id;
    std::string name;   // e.g. "Connaught Place"
    float       lat;    // GPS latitude  (for A* heuristic)
    float       lon;    // GPS longitude (for A* heuristic)
};

class Graph {
public:
    int n; // number of nodes
    std::vector<Node>              nodes;
    std::vector<std::vector<Edge>> adj;   // adj[u] = list of edges from u

    Graph() : n(0) {}
    explicit Graph(int numNodes);

    // Node management
    int  addNode(const std::string& name, float lat = 0, float lon = 0);
    void addEdge(int u, int v, int weight, float congestion = 1.0f);
    void addBidirectionalEdge(int u, int v, int weight, float congestion = 1.0f);

    // Effective weight = weight * congestion (used by Dijkstra/A*)
    float effectiveWeight(const Edge& e) const;

    // Utility
    void  print() const;
    int   nodeCount() const { return n; }
    int   edgeCount() const;

    // Build a sample Delhi NCR delivery network (demo)
    static Graph buildSampleNetwork();
};
