#pragma once
#include "Order.h"
#include <vector>
#include <algorithm>
#include <iostream>
#include <iomanip>

// ─────────────────────────────────────────────────────────────────────────────
//  VehicleAssigner.h / .cpp (header-only for simplicity)
//
//  DAA Concept: Greedy Bin-Packing + Priority Scheduling
//
//  Strategy:
//   1. Sort orders by priority DESC, then time-window ASC (urgency first)
//   2. For each order, find the vehicle with least wasted space that can fit it
//      (Best-Fit Decreasing — reduces fragmentation)
//   3. Unassigned orders → pending queue for next dispatch cycle
// ─────────────────────────────────────────────────────────────────────────────

struct AssignmentResult {
    int assigned;
    int pending;
    float utilizationPct;  // avg vehicle load %
};

class VehicleAssigner {
public:
    static AssignmentResult assign(std::vector<Order>& orders,
                                   std::vector<Vehicle>& vehicles) {
        // Step 1: Sort orders — Priority DESC, TimeWindow ASC
        std::sort(orders.begin(), orders.end());

        int assigned = 0, pending = 0;

        // Step 2: Best-Fit Decreasing bin-packing
        for (Order& order : orders) {
            Vehicle* bestFit = nullptr;
            float    minWaste = 1e9f;

            for (Vehicle& v : vehicles) {
                if (!v.canAccept(order)) continue;
                float waste = v.remainingCapacity() - order.weight;
                if (waste < minWaste) {
                    minWaste = waste;
                    bestFit  = &v;
                }
            }

            if (bestFit) {
                bestFit->assignOrder(order);
                bestFit->status = VehicleStatus::LOADING;
                assigned++;
            } else {
                pending++;
            }
        }

        // Step 3: Compute utilization
        float totalUtil = 0;
        int   active    = 0;
        for (const Vehicle& v : vehicles) {
            if (!v.orders.empty()) {
                totalUtil += v.loadPercent();
                active++;
            }
        }

        return { assigned, pending,
                 active > 0 ? totalUtil / active : 0.0f };
    }

    static void print(const std::vector<Vehicle>& vehicles,
                      const std::vector<Order>&   orders) {
        std::cout << "\n  ╔══════════════════════════════════════════════╗\n";
        std::cout <<   "  ║         VEHICLE ASSIGNMENT REPORT           ║\n";
        std::cout <<   "  ╠══════════════════════════════════════════════╣\n";

        for (const Vehicle& v : vehicles) {
            std::cout << "  ║  " << std::left << std::setw(8) << v.name
                      << "  ["  << statusStr(v.status) << "]\n";
            std::cout << "  ║    Load: " << std::fixed << std::setprecision(1)
                      << v.currentLoad << "/" << v.capacity << " kg  ("
                      << (int)v.loadPercent() << "%)\n";
            if (v.orders.empty()) {
                std::cout << "  ║    No orders assigned.\n";
            } else {
                for (const Order* o : v.orders) {
                    std::cout << "  ║    ├─ ORD-" << std::setw(4) << o->id
                              << "  " << std::setw(22) << o->destination
                              << "  " << priorityStr(o->priority)
                              << "  " << o->weight << "kg\n";
                }
            }
            std::cout << "  ║\n";
        }

        // Unassigned
        bool any = false;
        for (const Order& o : orders)
            if (!o.assigned) { any = true; break; }
        if (any) {
            std::cout << "  ║  ⚠ PENDING (no vehicle capacity):\n";
            for (const Order& o : orders)
                if (!o.assigned)
                    std::cout << "  ║    ORD-" << o.id << "  "
                              << o.destination << "  " << o.weight << "kg\n";
        }
        std::cout << "  ╚══════════════════════════════════════════════╝\n";
    }
};
