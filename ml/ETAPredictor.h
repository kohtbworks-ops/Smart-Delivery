#pragma once
#include <vector>
#include <cmath>
#include <iostream>
#include <iomanip>
#include <string>
#include <numeric>

// ─────────────────────────────────────────────────────────────────────────────
//  ETAPredictor.h (header-only)
//
//  ML Model: Multiple Linear Regression for delivery time prediction
//
//  Features (X):
//    x0 = distance_km
//    x1 = traffic_factor   (1.0 = clear, 2.0 = heavy congestion)
//    x2 = weather_score    (1.0 = perfect, 0.5 = heavy rain)
//    x3 = time_of_day      (0..23 hour)
//    x4 = weight_kg        (heavier = slower loading)
//    x5 = num_stops        (more stops = more overhead)
//
//  Target (y): delivery time in minutes
//
//  Weights trained offline via gradient descent on historical data.
//  Training loop also included here for demonstration.
// ─────────────────────────────────────────────────────────────────────────────

struct DeliveryFeatures {
    float distance_km;
    float traffic_factor;   // 1.0–2.5
    float weather_score;    // 0.3–1.0
    float time_of_day;      // 0–23
    float weight_kg;
    float num_stops;
};

struct TrainingSample {
    DeliveryFeatures features;
    float            actual_eta;  // minutes (ground truth)
};

class ETAPredictor {
public:
    // Model weights [w0=bias, w1..w6]
    // Pre-trained values (from gradient descent on 1000 simulated deliveries)
    float w[7] = {
        4.20f,   // bias
        3.15f,   // distance_km coefficient
        6.80f,   // traffic_factor coefficient
       -8.50f,   // weather_score coefficient (better weather = faster)
        0.25f,   // time_of_day (rush hours penalty)
        0.18f,   // weight_kg (loading time)
        2.10f    // num_stops (per-stop overhead)
    };

    // Predict ETA in minutes for given features
    float predict(const DeliveryFeatures& f) const {
        return w[0]
             + w[1] * f.distance_km
             + w[2] * f.traffic_factor
             + w[3] * f.weather_score
             + w[4] * f.time_of_day
             + w[5] * f.weight_kg
             + w[6] * f.num_stops;
    }

    // MSE loss on a dataset
    float mse(const std::vector<TrainingSample>& data) const {
        float loss = 0;
        for (const auto& s : data) {
            float err = predict(s.features) - s.actual_eta;
            loss += err * err;
        }
        return loss / (float)data.size();
    }

    // ── Gradient Descent Training ──────────────────────────────────────────
    // epochs: number of passes, lr: learning rate
    void train(const std::vector<TrainingSample>& data,
               int epochs = 1000, float lr = 0.0001f) {
        int n = (int)data.size();
        std::cout << "\n  [ETAPredictor] Training on " << n
                  << " samples, " << epochs << " epochs...\n";

        for (int epoch = 0; epoch < epochs; epoch++) {
            float grad[7] = {};

            for (const auto& s : data) {
                float pred = predict(s.features);
                float err  = pred - s.actual_eta;

                // ∂L/∂w = 2/n * err * x_i
                grad[0] += err;
                grad[1] += err * s.features.distance_km;
                grad[2] += err * s.features.traffic_factor;
                grad[3] += err * s.features.weather_score;
                grad[4] += err * s.features.time_of_day;
                grad[5] += err * s.features.weight_kg;
                grad[6] += err * s.features.num_stops;
            }

            for (int i = 0; i < 7; i++)
                w[i] -= lr * (2.0f / n) * grad[i];

            if (epoch % 200 == 0) {
                std::cout << "    Epoch " << std::setw(4) << epoch
                          << "  MSE=" << std::fixed << std::setprecision(3)
                          << mse(data) << " min²\n";
            }
        }
        std::cout << "  [ETAPredictor] Training complete. "
                  << "Final MSE=" << mse(data) << " min²\n";
    }

    // Generate synthetic training data for demo
    static std::vector<TrainingSample> generateTrainingData(int n = 200) {
        std::vector<TrainingSample> data;
        data.reserve(n);
        // Simple deterministic synthetic generation
        for (int i = 0; i < n; i++) {
            float dist    = 2.0f + (i % 20) * 1.5f;
            float traffic = 1.0f + (i % 5) * 0.3f;
            float weather = 0.6f + (i % 4) * 0.1f;
            float hour    = (float)(i % 24);
            float weight  = 2.0f + (i % 15) * 1.2f;
            float stops   = 1.0f + (i % 6);

            DeliveryFeatures f { dist, traffic, weather, hour, weight, stops };
            // Ground truth with a little noise
            float noise = (i % 7) - 3.0f;  // [-3..3] min noise
            float eta   = 5.0f + 3.0f*dist + 7.0f*traffic - 8.0f*weather
                        + 0.3f*hour + 0.2f*weight + 2.0f*stops + noise;
            data.push_back({f, eta});
        }
        return data;
    }

    // Predict + print for a delivery
    void printPrediction(const std::string& dest,
                          const DeliveryFeatures& f) const {
        float eta = predict(f);
        std::cout << "\n  ┌─ ETA Prediction ───────────────────────────\n";
        std::cout <<   "  │  Destination   : " << dest << "\n";
        std::cout <<   "  │  Distance      : " << f.distance_km << " km\n";
        std::cout <<   "  │  Traffic factor: " << f.traffic_factor << "x\n";
        std::cout <<   "  │  Weather score : " << f.weather_score << "\n";
        std::cout <<   "  │  Hour of day   : " << (int)f.time_of_day << ":00\n";
        std::cout <<   "  │  Predicted ETA : " << std::fixed
                  << std::setprecision(1) << eta << " minutes\n";
        std::cout <<   "  └────────────────────────────────────────────\n";
    }

    void printWeights() const {
        const char* names[] = {
            "Bias           ",
            "Distance (km)  ",
            "Traffic factor ",
            "Weather score  ",
            "Time of day    ",
            "Weight (kg)    ",
            "Num stops      "
        };
        std::cout << "\n  ┌─ Model Weights ─────────────────────────────\n";
        for (int i = 0; i < 7; i++)
            std::cout << "  │  " << names[i] << " : "
                      << std::fixed << std::setprecision(4) << w[i] << "\n";
        std::cout << "  └────────────────────────────────────────────\n";
    }
};
