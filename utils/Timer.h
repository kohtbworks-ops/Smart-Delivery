#pragma once
#include <chrono>
#include <string>
#include <iostream>
#include <iomanip>
#include <vector>
#include <functional>

// ─────────────────────────────────────────────────────────────────────────────
//  Timer.h  —  High-resolution benchmarking utility
// ─────────────────────────────────────────────────────────────────────────────

class Timer {
    using Clock = std::chrono::high_resolution_clock;
    using TP    = std::chrono::time_point<Clock>;

    TP          _start;
    std::string _label;

public:
    explicit Timer(std::string label = "") : _label(std::move(label)) {
        reset();
    }

    void reset() { _start = Clock::now(); }

    double elapsedMs() const {
        auto dur = Clock::now() - _start;
        return std::chrono::duration<double, std::milli>(dur).count();
    }

    double elapsedUs() const {
        auto dur = Clock::now() - _start;
        return std::chrono::duration<double, std::micro>(dur).count();
    }

    void printElapsed(const std::string& tag = "") const {
        double ms = elapsedMs();
        std::cout << "  ⏱  " << (tag.empty() ? _label : tag)
                  << " : " << std::fixed << std::setprecision(3)
                  << ms << " ms\n";
    }

    // Benchmark a function N times, return avg ms
    static double benchmark(const std::string& name,
                             std::function<void()> fn,
                             int runs = 5) {
        Timer t;
        double total = 0;
        for (int i = 0; i < runs; i++) {
            t.reset();
            fn();
            total += t.elapsedMs();
        }
        double avg = total / runs;
        std::cout << "  ⏱  " << std::left << std::setw(28) << name
                  << "avg " << std::fixed << std::setprecision(3)
                  << avg << " ms  (" << runs << " runs)\n";
        return avg;
    }
};

// ─────────────────────────────────────────────────────────────────────────────
//  MinHeap.h  —  Custom min-heap (priority queue)
//  Generic template — used internally by Dijkstra fallback
// ─────────────────────────────────────────────────────────────────────────────

template<typename T, typename Compare = std::less<T>>
class MinHeap {
    std::vector<T> _data;
    Compare        _cmp;

    void siftUp(int i) {
        while (i > 0) {
            int p = (i - 1) / 2;
            if (_cmp(_data[p], _data[i])) break; // parent is smaller (min-heap)
            std::swap(_data[p], _data[i]);
            i = p;
        }
    }

    void siftDown(int i) {
        int n = (int)_data.size();
        while (true) {
            int l = 2*i+1, r = 2*i+2, best = i;
            if (l < n && _cmp(_data[l], _data[best])) best = l;
            if (r < n && _cmp(_data[r], _data[best])) best = r;
            if (best == i) break;
            std::swap(_data[i], _data[best]);
            i = best;
        }
    }

public:
    bool empty()  const { return _data.empty(); }
    int  size()   const { return (int)_data.size(); }
    const T& top()const { return _data[0]; }

    void push(T val) {
        _data.push_back(std::move(val));
        siftUp((int)_data.size() - 1);
    }

    void pop() {
        _data[0] = std::move(_data.back());
        _data.pop_back();
        if (!_data.empty()) siftDown(0);
    }
};
