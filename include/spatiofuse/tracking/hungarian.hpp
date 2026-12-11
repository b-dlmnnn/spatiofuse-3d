#pragma once

#include <vector>
#include <limits>
#include <algorithm>
#include <cmath>

namespace spatiofuse::tracking {

// Global Minimum Maliyetli Eslesme icin O(N^3) Macar (Kuhn-Munkres) Algoritmasi
class HungarianOptimizer {
public:
    // cost_matrix: [num_tracks x num_detections] boyutunda mesafe maliyet matrisi
    // Donus: Her track i icin eslesen detection indeksi (eslesme yoksa -1)
    static std::vector<int> solve(const std::vector<std::vector<double>>& cost_matrix, double max_cost_gate) {
        if (cost_matrix.empty() || cost_matrix[0].empty()) {
            return std::vector<int>(cost_matrix.size(), -1);
        }

        const size_t n_rows = cost_matrix.size();
        const size_t n_cols = cost_matrix[0].size();
        const size_t dim = std::max(n_rows, n_cols);
        const double INF = 1e9;

        // Kare matrise genislet (Dummy satir/sutunlar yuksek maliyetle doldurulur)
        std::vector<std::vector<double>> a(dim + 1, std::vector<double>(dim + 1, max_cost_gate * 2.0));
        for (size_t i = 0; i != n_rows; ++i) {
            for (size_t j = 0; j != n_cols; ++j) {
                a[i + 1][j + 1] = (cost_matrix[i][j] <= max_cost_gate) ? cost_matrix[i][j] : INF;
            }
        }

        std::vector<double> u(dim + 1, 0.0), v(dim + 1, 0.0);
        std::vector<size_t> p(dim + 1, 0), way(dim + 1, 0);

        for (size_t i = 1; i <= dim; ++i) {
            p[0] = i;
            size_t j0 = 0;
            std::vector<double> minv(dim + 1, INF);
            std::vector<bool> used(dim + 1, false);

            do {
                used[j0] = true;
                size_t i0 = p[j0];
                double delta = INF;
                size_t j1 = 0;

                for (size_t j = 1; j <= dim; ++j) {
                    if (!used[j]) {
                        double cur = a[i0][j] - u[i0] - v[j];
                        if (cur < minv[j]) {
                            minv[j] = cur;
                            way[j] = j0;
                        }
                        if (minv[j] < delta) {
                            delta = minv[j];
                            j1 = j;
                        }
                    }
                }

                for (size_t j = 0; j <= dim; ++j) {
                    if (used[j]) {
                        u[p[j]] += delta;
                        v[j] -= delta;
                    } else {
                        minv[j] -= delta;
                    }
                }
                j0 = j1;
            } while (p[j0] != 0);

            do {
                size_t j1 = way[j0];
                p[j0] = p[j1];
                j0 = j1;
            } while (j0 != 0);
        }

        std::vector<int> assignment(n_rows, -1);
        for (size_t j = 1; j <= dim; ++j) {
            if (p[j] >= 1 && p[j] <= n_rows && j >= 1 && j <= n_cols) {
                size_t r = p[j] - 1;
                size_t c = j - 1;
                if (cost_matrix[r][c] <= max_cost_gate) {
                    assignment[r] = static_cast<int>(c);
                }
            }
        }
        return assignment;
    }
};

} // namespace spatiofuse::tracking
