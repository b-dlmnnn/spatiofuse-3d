#pragma once

#include "spatiofuse/fusion/extrinsic_fusion.hpp"
#include "spatiofuse/tracking/kalman_tracker_3d.hpp"
#include <fstream>
#include <vector>
#include <string>
#include <cmath>
#include <algorithm>

namespace spatiofuse::fusion {

struct RGB { uint8_t r{0}, g{0}, b{0}; };

// Sifir bagimlilikli yuksek hizli PPM goruntu tamponu
class ImageCanvas {
public:
    ImageCanvas(int w, int h, RGB bg = {12, 16, 24}) : w_(w), h_(h), pixels_(w * h, bg) {}

    void setPixel(int x, int y, RGB c) {
        if (x >= 0 && x < w_ && y >= 0 && y < h_) {
            pixels_[y * w_ + x] = c;
        }
    }

    void drawCircle(int cx, int cy, int radius, RGB c) {
        for (int dy = -radius; dy <= radius; ++dy) {
            for (int dx = -radius; dx <= radius; ++dx) {
                if (dx * dx + dy * dy <= radius * radius) {
                    setPixel(cx + dx, cy + dy, c);
                }
            }
        }
    }

    void drawRect(int x0, int y0, int x1, int y1, RGB c) {
        for (int x = x0; x <= x1; ++x) { setPixel(x, y0, c); setPixel(x, y1, c); }
        for (int y = y0; y <= y1; ++y) { setPixel(x0, y, c); setPixel(x1, y, c); }
    }

    bool savePPM(const std::string& filename) const {
        std::ofstream out(filename, std::ios::binary);
        if (!out) return false;
        out << "P6\n" << w_ << " " << h_ << "\n255\n";
        out.write(reinterpret_cast<const char*>(pixels_.data()), pixels_.size() * 3);
        return true;
    }

    // Derinlige gore bilimsel Turbo/Jet renk haritasi (Yakin: Kirmizi -> Orta: Yesil -> Uzak: Mavi)
    static RGB depthToColor(double depth, double max_depth = 50.0) {
        double t = std::clamp(depth / max_depth, 0.0, 1.0);
        uint8_t r = static_cast<uint8_t>(255.0 * std::clamp(1.5 - std::abs(4.0 * t - 1.0), 0.0, 1.0));
        uint8_t g = static_cast<uint8_t>(255.0 * std::clamp(1.5 - std::abs(4.0 * t - 2.0), 0.0, 1.0));
        uint8_t b = static_cast<uint8_t>(255.0 * std::clamp(1.5 - std::abs(4.0 * t - 3.0), 0.0, 1.0));
        return {r, g, b};
    }

private:
    int w_, h_;
    std::vector<RGB> pixels_;
};

} // namespace spatiofuse::fusion
