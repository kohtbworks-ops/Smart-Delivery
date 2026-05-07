#pragma once
#include <string>
#include <vector>

// ─────────────────────────────────────────────────────────────────────────────
//  Order.h  —  Delivery order with priority, weight, destination
// ─────────────────────────────────────────────────────────────────────────────

enum class Priority { HIGH = 3, MEDIUM = 2, LOW = 1 };

inline std::string priorityStr(Priority p) {
    switch (p) {
        case Priority::HIGH:   return "HIGH";
        case Priority::MEDIUM: return "MEDIUM";
        case Priority::LOW:    return "LOW";
    }
    return "UNKNOWN";
}

struct Order {
    int         id;
    std::string destination;   // name or address
    int         destNode;      // graph node index for routing
    float       weight;        // kg
    Priority    priority;
    int         timeWindow;    // latest delivery deadline in minutes from now
    bool        assigned;      // has been assigned to a vehicle
    int         vehicleId;     // assigned vehicle (-1 if none)
    float       predictedEta;  // filled by ETAPredictor

    Order(int id, std::string dest, int destNode, float weight,
          Priority priority, int timeWindow = 120)
        : id(id), destination(std::move(dest)), destNode(destNode),
          weight(weight), priority(priority), timeWindow(timeWindow),
          assigned(false), vehicleId(-1), predictedEta(0) {}

    // For sorting: higher priority first, then tighter deadlines first
    bool operator<(const Order& o) const {
        if (priority != o.priority) return priority > o.priority;
        return timeWindow < o.timeWindow;
    }
};

// ─────────────────────────────────────────────────────────────────────────────
//  Vehicle.h  —  Delivery vehicle with capacity and assigned route
// ─────────────────────────────────────────────────────────────────────────────

enum class VehicleStatus { IDLE, LOADING, IN_TRANSIT, RETURNING };

inline std::string statusStr(VehicleStatus s) {
    switch (s) {
        case VehicleStatus::IDLE:       return "IDLE";
        case VehicleStatus::LOADING:    return "LOADING";
        case VehicleStatus::IN_TRANSIT: return "IN TRANSIT";
        case VehicleStatus::RETURNING:  return "RETURNING";
    }
    return "UNKNOWN";
}

struct Vehicle {
    int          id;
    std::string  name;         // e.g. "VH-01"
    float        capacity;     // max load in kg
    float        currentLoad;  // kg currently loaded
    int          depot;        // home depot node index
    VehicleStatus status;
    std::vector<int>   route;      // ordered list of graph node IDs to visit
    std::vector<Order*> orders;    // assigned orders
    float        totalDistance;    // km driven this shift

    Vehicle(int id, std::string name, float capacity, int depot = 0)
        : id(id), name(std::move(name)), capacity(capacity),
          currentLoad(0), depot(depot),
          status(VehicleStatus::IDLE), totalDistance(0) {}

    float remainingCapacity() const { return capacity - currentLoad; }
    float loadPercent()       const { return 100.0f * currentLoad / capacity; }
    bool  canAccept(const Order& o) const { return remainingCapacity() >= o.weight; }

    void assignOrder(Order& o) {
        orders.push_back(&o);
        currentLoad  += o.weight;
        o.assigned    = true;
        o.vehicleId   = id;
        route.push_back(o.destNode);
    }
};
