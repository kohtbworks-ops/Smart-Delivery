# SmartDelivery — Combined C++ Backend + Web Frontend

## Quick Start

### 1. Build the C++ JSON binary
```bash
g++ -std=c++17 -O2 -o SmartDeliveryJSON \
    main_json.cpp graph/Graph.cpp graph/Dijkstra.cpp \
    graph/AStar.cpp graph/TSP.cpp
```

### 2. Install Flask (once)
```bash
pip3 install flask
```

### 3. Start the server
```bash
python3 server.py
```

### 4. Open browser
```
http://localhost:5000
```

## Architecture
```
Browser (dashboard.html)
    ↕  GET /api/data (JSON)
Flask server (server.py)
    ↕  subprocess.run()
C++ binary (SmartDeliveryJSON)
    — runs full pipeline —
    Graph + Dijkstra + A* + TSP + VehicleAssigner + RouteOptimizer + ETAPredictor
    — outputs JSON to stdout —
```

## What the Dashboard Shows
- Live Delhi NCR road network map with animated vehicle routes
- All 10 delivery orders sorted by priority
- TSP comparison: NearestNeighbor vs Held-Karp vs 2-Opt
- Fleet utilization bars
- Algorithm benchmark timings (real, from your CPU)
- ML ETA predictions per vehicle
- Dijkstra all-pairs shortest path table
- A* path visualization
- ML model weights from gradient descent training
# Smart-Delivery
# Smart-Delivery
