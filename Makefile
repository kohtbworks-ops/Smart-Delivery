# ─────────────────────────────────────────────────────────────────────────────
#  Makefile — Smart Delivery & Logistics Optimization
#  Build: make          → compiles all → ./SmartDelivery
#  Clean: make clean
# ─────────────────────────────────────────────────────────────────────────────

CXX      = g++
CXXFLAGS = -std=c++17 -O2 -Wall -Wextra -Wpedantic
TARGET   = SmartDelivery

SRCS = main.cpp             \
       graph/Graph.cpp      \
       graph/Dijkstra.cpp   \
       graph/AStar.cpp      \
       graph/TSP.cpp

OBJS = $(SRCS:.cpp=.o)

all: $(TARGET)

$(TARGET): $(OBJS)
	$(CXX) $(CXXFLAGS) -o $@ $^
	@echo ""
	@echo "  ✓ Build successful  →  ./$(TARGET)"
	@echo ""

%.o: %.cpp
	$(CXX) $(CXXFLAGS) -c -o $@ $<

clean:
	rm -f $(OBJS) $(TARGET)
	@echo "  ✓ Cleaned build artifacts"

run: all
	./$(TARGET)

.PHONY: all clean run
