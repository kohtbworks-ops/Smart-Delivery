// ═════════════════════════════════════════════════════════════════════════════
//  SmartDelivery — JSON Output Entry Point
//  Runs the full pipeline and emits a single JSON object to stdout.
//  Used by the Flask server to feed the frontend dashboard.
// ═════════════════════════════════════════════════════════════════════════════

#include <iostream>
#include <sstream>
#include <iomanip>
#include <vector>
#include <string>
#include <chrono>

#include "graph/Graph.h"
#include "graph/Dijkstra.h"
#include "graph/AStar.h"
#include "graph/TSP.h"
#include "logistics/Order.h"
#include "logistics/VehicleAssigner.h"
#include "logistics/RouteOptimizer.h"
#include "ml/ETAPredictor.h"
#include "utils/Timer.h"

// ── JSON helpers ──────────────────────────────────────────────────────────────
static std::string esc(const std::string& s) {
    std::string r; r.reserve(s.size());
    for (char c : s) {
        if (c == '"')  r += "\\\"";
        else if (c == '\\') r += "\\\\";
        else r += c;
    }
    return r;
}
static std::string jstr(const std::string& s) { return "\"" + esc(s) + "\""; }
static std::string jf(float v, int prec = 2) {
    std::ostringstream o; o << std::fixed << std::setprecision(prec) << v; return o.str();
}

// ── Benchmark helper ──────────────────────────────────────────────────────────
template<typename F>
double benchmarkMs(F fn, int runs) {
    auto t0 = std::chrono::high_resolution_clock::now();
    for (int i = 0; i < runs; i++) fn();
    auto t1 = std::chrono::high_resolution_clock::now();
    return std::chrono::duration<double, std::milli>(t1 - t0).count() / runs;
}

// ─────────────────────────────────────────────────────────────────────────────
int main() {
    // ── Build network ─────────────────────────────────────────────────────────
    Graph g = Graph::buildSampleNetwork();
    auto allDist = Dijkstra::allPairs(g);

    // ── Dijkstra: Depot → every node ─────────────────────────────────────────
    auto depotResult = Dijkstra::run(g, 0);

    // ── A*: CP (1) → Faridabad (9) ───────────────────────────────────────────
    auto astarResult = AStar::run(g, 1, 9);
    auto astarPath   = astarResult.path;

    // ── TSP 7-stop comparison ─────────────────────────────────────────────────
    std::vector<int> tspNodes = { 0, 1, 2, 5, 6, 9, 10 };
    int m = (int)tspNodes.size();
    std::vector<std::vector<float>> subDist(m, std::vector<float>(m, 0));
    for (int i = 0; i < m; i++)
        for (int j = 0; j < m; j++)
            subDist[i][j] = allDist[tspNodes[i]][tspNodes[j]];

    auto nnRes  = TSP::nearestNeighbor(subDist);
    auto hkRes  = TSP::heldKarp(subDist);
    auto optRes = TSP::twoOpt(subDist, nnRes);

    // ── Orders ────────────────────────────────────────────────────────────────
    std::vector<Order> orders = {
        Order(4821, "Connaught Place",     1,  12.0f, Priority::HIGH,   45),
        Order(4820, "Noida Sector 18",     6,   5.0f, Priority::HIGH,   30),
        Order(4819, "Lajpat Nagar",        2,  18.0f, Priority::HIGH,   60),
        Order(4818, "Dwarka Sector 10",    3,   7.0f, Priority::MEDIUM, 90),
        Order(4817, "Rohini Sector 3",     4,   9.0f, Priority::MEDIUM, 75),
        Order(4816, "Greater Kailash",     5,   4.0f, Priority::LOW,   120),
        Order(4815, "Vasant Kunj",        10,  11.0f, Priority::MEDIUM, 80),
        Order(4814, "Faridabad Old City",  9,   6.0f, Priority::LOW,   150),
        Order(4813, "Gurgaon Cyber City",  8,  15.0f, Priority::HIGH,   40),
        Order(4812, "Noida Sector 62",     7,   3.0f, Priority::LOW,   200),
    };
    std::sort(orders.begin(), orders.end());

    // ── Vehicles ──────────────────────────────────────────────────────────────
    std::vector<Vehicle> vehicles = {
        Vehicle(0, "VH-01", 40.0f, 0),
        Vehicle(1, "VH-02", 35.0f, 0),
        Vehicle(2, "VH-03", 30.0f, 0),
        Vehicle(3, "VH-04", 45.0f, 0),
    };

    auto assignRes = VehicleAssigner::assign(orders, vehicles);
    auto optRoutes = RouteOptimizer::optimizeAll(g, allDist, vehicles);

    // ── ETA Predictor ─────────────────────────────────────────────────────────
    ETAPredictor predictor;
    auto trainingData = ETAPredictor::generateTrainingData(200);
    // Redirect cout → cerr during training so JSON stdout stays clean
    std::streambuf* origCout = std::cout.rdbuf(std::cerr.rdbuf());
    predictor.train(trainingData, 600, 0.0001f);
    std::cout.rdbuf(origCout);

    // ── Benchmarks ────────────────────────────────────────────────────────────
    double bDijk  = benchmarkMs([&]{ Dijkstra::run(g, 0); }, 100);
    double bAstar = benchmarkMs([&]{ AStar::run(g, 1, 9); }, 100);
    double bAllP  = benchmarkMs([&]{ Dijkstra::allPairs(g); }, 20);
    double bNN    = benchmarkMs([&]{ TSP::nearestNeighbor(subDist); }, 500);
    double bHK    = benchmarkMs([&]{ TSP::heldKarp(subDist); }, 100);
    double b2opt  = benchmarkMs([&]{ TSP::twoOpt(subDist, nnRes); }, 200);
    double bETA   = benchmarkMs([&]{
        predictor.predict({12.0f, 1.3f, 0.9f, 9.0f, 15.0f, 3.0f}); }, 10000);

    // ══════════════════════════════════════════════════════════════════════════
    //  EMIT JSON
    // ══════════════════════════════════════════════════════════════════════════
    std::cout << "{\n";

    // ── nodes ─────────────────────────────────────────────────────────────────
    std::cout << "  \"nodes\": [\n";
    for (int i = 0; i < g.n; i++) {
        const auto& nd = g.nodes[i];
        std::cout << "    {\"id\":" << nd.id
                  << ",\"name\":" << jstr(nd.name)
                  << ",\"lat\":"  << jf(nd.lat,4)
                  << ",\"lon\":"  << jf(nd.lon,4) << "}";
        if (i < g.n-1) std::cout << ",";
        std::cout << "\n";
    }
    std::cout << "  ],\n";

    // ── edges ─────────────────────────────────────────────────────────────────
    std::cout << "  \"edges\": [\n";
    bool firstEdge = true;
    for (int u = 0; u < g.n; u++) {
        for (const auto& e : g.adj[u]) {
            if (u < e.to) { // undirected — emit once
                if (!firstEdge) std::cout << ",\n";
                std::cout << "    {\"u\":" << u << ",\"v\":" << e.to
                          << ",\"weight\":" << e.weight
                          << ",\"congestion\":" << jf(e.congestion,1) << "}";
                firstEdge = false;
            }
        }
    }
    std::cout << "\n  ],\n";

    // ── dijkstra shortest paths from depot ───────────────────────────────────
    std::cout << "  \"dijkstra\": {\n";
    std::cout << "    \"source\": 0,\n";
    std::cout << "    \"distances\": [";
    for (int i = 0; i < g.n; i++) {
        if (i) std::cout << ",";
        float d = depotResult.dist[i];
        if (d >= 1e8f) std::cout << "null";
        else std::cout << jf(d,1);
    }
    std::cout << "],\n";
    // Full path to each node
    std::cout << "    \"paths\": [\n";
    for (int i = 0; i < g.n; i++) {
        auto path = Dijkstra::reconstructPath(depotResult, i);
        std::cout << "      [";
        for (int k = 0; k < (int)path.size(); k++) {
            if (k) std::cout << ",";
            std::cout << path[k];
        }
        std::cout << "]";
        if (i < g.n-1) std::cout << ",";
        std::cout << "\n";
    }
    std::cout << "    ]\n";
    std::cout << "  },\n";

    // ── astar ─────────────────────────────────────────────────────────────────
    std::cout << "  \"astar\": {\n";
    std::cout << "    \"src\": 1, \"dst\": 9,\n";
    std::cout << "    \"cost\": " << jf(astarResult.cost,1) << ",\n";
    std::cout << "    \"path\": [";
    for (int k = 0; k < (int)astarPath.size(); k++) {
        if (k) std::cout << ",";
        std::cout << astarPath[k];
    }
    std::cout << "]\n  },\n";

    // ── tsp comparison ────────────────────────────────────────────────────────
    auto emitTour = [&](const TSPResult& res, const std::vector<int>& nids) {
        std::cout << "{\"algorithm\":" << jstr(res.algorithm)
                  << ",\"cost\":" << jf(res.totalCost,1)
                  << ",\"optimal\":" << (res.isOptimal ? "true" : "false")
                  << ",\"tour\":[";
        for (int k = 0; k < (int)res.tour.size(); k++) {
            if (k) std::cout << ",";
            std::cout << nids[res.tour[k]];
        }
        std::cout << "]}";
    };

    std::cout << "  \"tsp\": {\n";
    std::cout << "    \"stops\": [";
    for (int k = 0; k < (int)tspNodes.size(); k++) {
        if (k) std::cout << ","; std::cout << tspNodes[k];
    }
    std::cout << "],\n";
    std::cout << "    \"results\": [\n      ";
    emitTour(nnRes, tspNodes);
    std::cout << ",\n      ";
    emitTour(hkRes, tspNodes);
    std::cout << ",\n      ";
    emitTour(optRes, tspNodes);
    std::cout << "\n    ]\n  },\n";

    // ── orders ────────────────────────────────────────────────────────────────
    std::cout << "  \"orders\": [\n";
    for (int i = 0; i < (int)orders.size(); i++) {
        const auto& o = orders[i];
        std::cout << "    {\"id\":" << o.id
                  << ",\"destination\":" << jstr(o.destination)
                  << ",\"destNode\":" << o.destNode
                  << ",\"weight\":" << jf(o.weight,1)
                  << ",\"priority\":" << jstr(priorityStr(o.priority))
                  << ",\"timeWindow\":" << o.timeWindow
                  << ",\"assigned\":" << (o.assigned ? "true" : "false")
                  << ",\"vehicleId\":" << o.vehicleId << "}";
        if (i < (int)orders.size()-1) std::cout << ",";
        std::cout << "\n";
    }
    std::cout << "  ],\n";

    // ── vehicles ──────────────────────────────────────────────────────────────
    std::cout << "  \"vehicles\": [\n";
    for (int i = 0; i < (int)vehicles.size(); i++) {
        const auto& v = vehicles[i];
        const auto& r = optRoutes[i];
        // ETA
        float eta = 0;
        if (!v.orders.empty()) {
            DeliveryFeatures f {
                r.totalDistance, 1.3f, 0.9f, 9.0f,
                v.currentLoad, (float)v.orders.size()
            };
            eta = predictor.predict(f);
        }
        std::cout << "    {\"id\":" << v.id
                  << ",\"name\":" << jstr(v.name)
                  << ",\"capacity\":" << jf(v.capacity,1)
                  << ",\"load\":" << jf(v.currentLoad,1)
                  << ",\"loadPct\":" << jf(v.loadPercent(),1)
                  << ",\"depot\":" << v.depot
                  << ",\"orderCount\":" << (int)v.orders.size()
                  << ",\"routeDistance\":" << jf(r.totalDistance,1)
                  << ",\"eta\":" << jf(eta,1)
                  << ",\"stopSequence\":[";
        for (int k = 0; k < (int)r.stopSequence.size(); k++) {
            if (k) std::cout << ","; std::cout << r.stopSequence[k];
        }
        std::cout << "],\"nodeSequence\":[";
        for (int k = 0; k < (int)r.nodeSequence.size(); k++) {
            if (k) std::cout << ","; std::cout << r.nodeSequence[k];
        }
        std::cout << "]}";
        if (i < (int)vehicles.size()-1) std::cout << ",";
        std::cout << "\n";
    }
    std::cout << "  ],\n";

    // ── assignment summary ────────────────────────────────────────────────────
    std::cout << "  \"assignment\": {"
              << "\"assigned\":" << assignRes.assigned
              << ",\"pending\":" << assignRes.pending
              << ",\"utilizationPct\":" << jf(assignRes.utilizationPct,1) << "},\n";

    // ── ml weights ────────────────────────────────────────────────────────────
    std::cout << "  \"mlWeights\": [";
    for (int i = 0; i < 7; i++) {
        if (i) std::cout << ",";
        std::cout << jf(predictor.w[i],4);
    }
    std::cout << "],\n";

    // ── benchmarks ────────────────────────────────────────────────────────────
    auto bj = [](const std::string& name, const std::string& complexity, double ms) {
        return "{\"name\":" + jstr(name) +
               ",\"complexity\":" + jstr(complexity) +
               ",\"ms\":" + [&]{ std::ostringstream o; o << std::fixed << std::setprecision(4) << ms; return o.str(); }() + "}";
    };
    std::cout << "  \"benchmarks\": [\n";
    std::cout << "    " << bj("Dijkstra (single source)",   "O(E log V)",    bDijk)  << ",\n";
    std::cout << "    " << bj("A* (CP → Faridabad)",        "O(E log V)",    bAstar) << ",\n";
    std::cout << "    " << bj("Dijkstra all-pairs (12×12)", "O(V·E log V)",  bAllP)  << ",\n";
    std::cout << "    " << bj("TSP NearestNeighbor (7 stops)","O(V²)",       bNN)    << ",\n";
    std::cout << "    " << bj("TSP Held-Karp (7 stops)",    "O(2ⁿ·n²)",     bHK)    << ",\n";
    std::cout << "    " << bj("TSP 2-Opt refinement",       "O(V²)",         b2opt)  << ",\n";
    std::cout << "    " << bj("ETA prediction (single)",    "O(features)",   bETA)   << "\n";
    std::cout << "  ]\n";

    std::cout << "}\n";
    return 0;
}
