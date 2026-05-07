// ═════════════════════════════════════════════════════════════════════════════
//  SmartDelivery — Main Entry Point
//
//  Demonstrates the complete pipeline:
//   1. Build road network graph
//   2. Run Dijkstra / A* shortest path queries
//   3. Solve TSP for multi-stop routing (HeldKarp + NearestNeighbor + 2-Opt)
//   4. Assign orders to vehicles (Greedy Bin Packing)
//   5. Optimize per-vehicle routes (Dijkstra all-pairs + TSP)
//   6. Predict delivery ETAs (ML Linear Regression)
//   7. Benchmark all algorithms
//
//  Build:  g++ -std=c++17 -O2 -o SmartDelivery
//              main.cpp graph/Graph.cpp graph/Dijkstra.cpp
//              graph/AStar.cpp graph/TSP.cpp
// ═════════════════════════════════════════════════════════════════════════════

#include <iostream>
#include <iomanip>
#include <vector>
#include <string>

#include "graph/Graph.h"
#include "graph/Dijkstra.h"
#include "graph/AStar.h"
#include "graph/TSP.h"
#include "logistics/Order.h"
#include "logistics/VehicleAssigner.h"
#include "logistics/RouteOptimizer.h"
#include "ml/ETAPredictor.h"
#include "utils/Timer.h"

// ─────────────────────────────────────────────────────────────────────────────
void printBanner() {
    std::cout << R"(
 ╔═══════════════════════════════════════════════════════════════╗
 ║     SMART DELIVERY & LOGISTICS OPTIMIZATION SYSTEM           ║
 ║     DAA Project  |  C++17  |  Graph + ML Algorithms          ║
 ╚═══════════════════════════════════════════════════════════════╝
)";
}

void printSection(const std::string& title) {
    std::cout << "\n\n  ════════════════════════════════════════════════\n";
    std::cout <<     "   " << title << "\n";
    std::cout <<     "  ════════════════════════════════════════════════\n";
}

// ─────────────────────────────────────────────────────────────────────────────
int main() {
    printBanner();

    // ── STEP 1: Build Road Network ────────────────────────────────────────────
    printSection("STEP 1 ▸ Road Network Construction");
    Graph g = Graph::buildSampleNetwork();
    g.print();

    // ── STEP 2: Dijkstra Shortest Path ────────────────────────────────────────
    printSection("STEP 2 ▸ Dijkstra Shortest Path (O(E log V))");
    Timer t1("Dijkstra");

    // Depot (0) → Gurgaon (8)
    auto res1 = Dijkstra::run(g, 0);
    Dijkstra::printResult(g, res1, 8);
    t1.printElapsed();

    // Depot (0) → Rohini (4) — longer route
    auto res2 = Dijkstra::run(g, 0);
    Dijkstra::printResult(g, res2, 4);

    // ── STEP 3: A* Pathfinding ────────────────────────────────────────────────
    printSection("STEP 3 ▸ A* Pathfinding with Haversine Heuristic");
    Timer t2("A*");

    // Connaught Place (1) → Faridabad (9)
    auto aRes = AStar::run(g, 1, 9);
    AStar::printResult(g, aRes);
    t2.printElapsed();

    // ── STEP 4: TSP Comparison ────────────────────────────────────────────────
    printSection("STEP 4 ▸ TSP Algorithm Comparison");

    // Sub-problem: 6 stops { Depot, CP, Lajpat, GK, Noida18, Faridabad, Vasant Kunj }
    //              node IDs:  0      1    2       5    6        9          10
    std::vector<int> tspNodes = { 0, 1, 2, 5, 6, 9, 10 };
    int m = (int)tspNodes.size();
    auto allDist = Dijkstra::allPairs(g);

    // Build sub-matrix
    std::vector<std::vector<float>> subDist(m, std::vector<float>(m, 0));
    for (int i = 0; i < m; i++)
        for (int j = 0; j < m; j++)
            subDist[i][j] = allDist[tspNodes[i]][tspNodes[j]];

    std::vector<std::string> stopNames;
    for (int idx : tspNodes) stopNames.push_back(g.nodes[idx].name);

    Timer tNN("NearestNeighbor");
    auto nnRes = TSP::nearestNeighbor(subDist);
    tNN.printElapsed();

    Timer tHK("HeldKarp");
    auto hkRes = TSP::heldKarp(subDist);
    tHK.printElapsed();

    Timer t2o("2-Opt refinement");
    auto nnOpt = TSP::twoOpt(subDist, nnRes);
    t2o.printElapsed();

    TSP::printComparison({ nnRes, hkRes, nnOpt }, stopNames);

    // ── STEP 5: Order Creation ────────────────────────────────────────────────
    printSection("STEP 5 ▸ Order Queue — Priority Sorted");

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

    std::cout << "\n  Orders (before assignment — sorted by priority):\n";
    std::sort(orders.begin(), orders.end());
    for (const auto& o : orders)
        std::cout << "  ORD-" << o.id << "  " << std::setw(22) << std::left
                  << o.destination << "  " << priorityStr(o.priority)
                  << "  " << o.weight << "kg  T=" << o.timeWindow << "min\n";

    // ── STEP 6: Vehicle Assignment ────────────────────────────────────────────
    printSection("STEP 6 ▸ Vehicle Assignment — Greedy Bin-Packing");

    std::vector<Vehicle> vehicles = {
        Vehicle(0, "VH-01", 40.0f, 0),   // capacity 40 kg
        Vehicle(1, "VH-02", 35.0f, 0),
        Vehicle(2, "VH-03", 30.0f, 0),
        Vehicle(3, "VH-04", 45.0f, 0),
    };

    auto assignRes = VehicleAssigner::assign(orders, vehicles);
    VehicleAssigner::print(vehicles, orders);
    std::cout << "\n  Summary: " << assignRes.assigned << " assigned, "
              << assignRes.pending << " pending, "
              << "avg utilization=" << std::fixed << std::setprecision(1)
              << assignRes.utilizationPct << "%\n";

    // ── STEP 7: Route Optimization ────────────────────────────────────────────
    printSection("STEP 7 ▸ Route Optimization (Dijkstra + TSP)");

    Timer tRoute("RouteOptimizer");
    auto optRoutes = RouteOptimizer::optimizeAll(g, allDist, vehicles);
    tRoute.printElapsed();
    RouteOptimizer::printRoutes(g, optRoutes, vehicles);

    // ── STEP 8: ML ETA Prediction ─────────────────────────────────────────────
    printSection("STEP 8 ▸ ML Delivery Time Prediction (Linear Regression)");

    ETAPredictor predictor;

    // Train on synthetic data
    auto trainingData = ETAPredictor::generateTrainingData(200);
    predictor.train(trainingData, 600, 0.0001f);
    predictor.printWeights();

    // Predict ETAs for each optimized route
    std::cout << "\n  Per-vehicle ETA predictions:\n";
    for (int i = 0; i < (int)vehicles.size(); i++) {
        if (vehicles[i].orders.empty()) continue;
        DeliveryFeatures f {
            optRoutes[i].totalDistance,
            1.3f,                                         // traffic (morning)
            0.9f,                                         // good weather
            9.0f,                                         // 9 AM dispatch
            vehicles[i].currentLoad,
            (float)vehicles[i].orders.size()
        };
        predictor.printPrediction(vehicles[i].name + " route", f);
    }

    // ── STEP 9: Algorithm Benchmark ───────────────────────────────────────────
    printSection("STEP 9 ▸ Performance Benchmarks");
    std::cout << "\n";

    Timer::benchmark("Dijkstra (single source)", [&]() {
        Dijkstra::run(g, 0);
    }, 100);

    Timer::benchmark("A* (CP → Faridabad)", [&]() {
        AStar::run(g, 1, 9);
    }, 100);

    Timer::benchmark("Dijkstra all-pairs (12×12)", [&]() {
        Dijkstra::allPairs(g);
    }, 20);

    Timer::benchmark("TSP NearestNeighbor (7 stops)", [&]() {
        TSP::nearestNeighbor(subDist);
    }, 500);

    Timer::benchmark("TSP HeldKarp (7 stops)", [&]() {
        TSP::heldKarp(subDist);
    }, 100);

    Timer::benchmark("TSP 2-Opt refinement", [&]() {
        TSP::twoOpt(subDist, nnRes);
    }, 200);

    Timer::benchmark("ETA prediction (single)", [&]() {
        predictor.predict({12.0f, 1.3f, 0.9f, 9.0f, 15.0f, 3.0f});
    }, 10000);

    // ── Done ──────────────────────────────────────────────────────────────────
    std::cout << R"(

  ╔═══════════════════════════════════════════════════════════╗
  ║  ✓  All modules executed successfully                    ║
  ║  ✓  Dijkstra + A* + TSP (HeldKarp + NN + 2-Opt) done    ║
  ║  ✓  Vehicle assignment & route optimization complete     ║
  ║  ✓  ML model trained & ETA predictions generated        ║
  ╚═══════════════════════════════════════════════════════════╝
)";
    return 0;
}
