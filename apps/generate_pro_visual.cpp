#include <vector>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <algorithm>
#include <random>
#include <string>

struct RGB { uint8_t r, g, b; };

class ProCanvas {
public:
    int W, H;
    std::vector<RGB> buf;
    ProCanvas(int w, int h, RGB bg = {8, 12, 18}) : W(w), H(h), buf(w * h, bg) {}

    void set(int x, int y, RGB c) {
        if (x >= 0 && x < W && y >= 0 && y < H) buf[y * W + x] = c;
    }

    void blend(int x, int y, RGB c, double alpha) {
        if (x >= 0 && x < W && y >= 0 && y < H) {
            RGB& p = buf[y * W + x];
            p.r = static_cast<uint8_t>(p.r * (1.0 - alpha) + c.r * alpha);
            p.g = static_cast<uint8_t>(p.g * (1.0 - alpha) + c.g * alpha);
            p.b = static_cast<uint8_t>(p.b * (1.0 - alpha) + c.b * alpha);
        }
    }

    void line(int x0, int y0, int x1, int y1, RGB c, double alpha = 1.0) {
        int dx = std::abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
        int dy = -std::abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
        int err = dx + dy;
        while (true) {
            blend(x0, y0, c, alpha);
            if (x0 == x1 && y0 == y1) break;
            int e2 = 2 * err;
            if (e2 >= dy) { err += dy; x0 += sx; }
            if (e2 <= dx) { err += dx; y0 += sy; }
        }
    }

    void rect(int x0, int y0, int w, int h, RGB c, double alpha = 1.0) {
        line(x0, y0, x0 + w, y0, c, alpha);
        line(x0 + w, y0, x0 + w, y0 + h, c, alpha);
        line(x0 + w, y0 + h, x0, y0 + h, c, alpha);
        line(x0, y0 + h, x0, y0, c, alpha);
    }

    void fillRect(int x0, int y0, int w, int h, RGB c, double alpha = 1.0) {
        for (int y = y0; y < y0 + h; ++y)
            for (int x = x0; x < x0 + w; ++x)
                blend(x, y, c, alpha);
    }

    void circle(int cx, int cy, int r, RGB c, double alpha = 1.0) {
        for (int a = 0; a < 360; ++a) {
            double rad = a * M_PI / 180.0;
            blend(cx + static_cast<int>(std::cos(rad) * r),
                  cy + static_cast<int>(std::sin(rad) * r), c, alpha);
        }
    }

    void drawChar(int x, int y, char ch, RGB c) {
        static const uint8_t font[39][7] = {
            {0x0E,0x11,0x13,0x15,0x19,0x11,0x0E},{0x04,0x0C,0x04,0x04,0x04,0x04,0x0E},
            {0x0E,0x11,0x01,0x02,0x04,0x08,0x1F},{0x1F,0x02,0x04,0x02,0x01,0x11,0x0E},
            {0x02,0x06,0x0A,0x12,0x1F,0x02,0x02},{0x1F,0x10,0x1E,0x01,0x01,0x11,0x0E},
            {0x06,0x08,0x10,0x1E,0x11,0x11,0x0E},{0x1F,0x01,0x02,0x04,0x08,0x08,0x08},
            {0x0E,0x11,0x11,0x0E,0x11,0x11,0x0E},{0x0E,0x11,0x11,0x0F,0x01,0x02,0x0C},
            {0x0E,0x11,0x11,0x1F,0x11,0x11,0x11},{0x1E,0x11,0x11,0x1E,0x11,0x11,0x1E},
            {0x0E,0x11,0x10,0x10,0x10,0x11,0x0E},{0x1C,0x12,0x11,0x11,0x11,0x12,0x1C},
            {0x1F,0x10,0x10,0x1E,0x10,0x10,0x1F},{0x1F,0x10,0x10,0x1E,0x10,0x10,0x10},
            {0x0E,0x11,0x10,0x17,0x11,0x11,0x0F},{0x11,0x11,0x11,0x1F,0x11,0x11,0x11},
            {0x0E,0x04,0x04,0x04,0x04,0x04,0x0E},{0x07,0x02,0x02,0x02,0x02,0x12,0x0C},
            {0x11,0x12,0x14,0x18,0x14,0x12,0x11},{0x10,0x10,0x10,0x10,0x10,0x10,0x1F},
            {0x11,0x1B,0x15,0x15,0x11,0x11,0x11},{0x11,0x11,0x19,0x15,0x13,0x11,0x11},
            {0x0E,0x11,0x11,0x11,0x11,0x11,0x0E},{0x1E,0x11,0x11,0x1E,0x10,0x10,0x10},
            {0x0E,0x11,0x11,0x11,0x15,0x12,0x0D},{0x1E,0x11,0x11,0x1E,0x14,0x12,0x11},
            {0x0F,0x10,0x10,0x0E,0x01,0x01,0x1E},{0x1F,0x04,0x04,0x04,0x04,0x04,0x04},
            {0x11,0x11,0x11,0x11,0x11,0x11,0x0E},{0x11,0x11,0x11,0x11,0x11,0x0A,0x04},
            {0x11,0x11,0x11,0x15,0x15,0x15,0x0A},{0x11,0x11,0x0A,0x04,0x0A,0x11,0x11},
            {0x11,0x11,0x0A,0x04,0x04,0x04,0x04},{0x1F,0x01,0x02,0x04,0x08,0x10,0x1F},
            {0x00,0x00,0x00,0x00,0x00,0x0C,0x0C},{0x00,0x00,0x00,0x1F,0x00,0x00,0x00},
            {0x00,0x0C,0x0C,0x00,0x0C,0x0C,0x00}
        };
        int idx = -1;
        if (ch >= '0' && ch <= '9') idx = ch - '0';
        else if (ch >= 'A' && ch <= 'Z') idx = 10 + (ch - 'A');
        else if (ch == '.') idx = 36;
        else if (ch == '-') idx = 37;
        else if (ch == ':') idx = 38;
        if (idx < 0) return;
        for (int r = 0; r < 7; ++r)
            for (int col = 0; col < 5; ++col)
                if (font[idx][r] & (1 << (4 - col)))
                    set(x + col, y + r, c);
    }

    void text(int x, int y, const std::string& s, RGB c) {
        for (size_t i = 0; i < s.size(); ++i)
            drawChar(x + static_cast<int>(i) * 7, y, s[i], c);
    }

    void savePPM(const std::string& path) const {
        std::ofstream out(path, std::ios::binary);
        out << "P6\n" << W << " " << H << "\n255\n";
        out.write(reinterpret_cast<const char*>(buf.data()), buf.size() * 3);
    }
};

RGB jetColor(double t) {
    t = std::clamp(t, 0.0, 1.0);
    double r = std::clamp(1.5 - std::abs(4.0 * t - 3.0), 0.0, 1.0);
    double g = std::clamp(1.5 - std::abs(4.0 * t - 2.0), 0.0, 1.0);
    double b = std::clamp(1.5 - std::abs(4.0 * t - 1.0), 0.0, 1.0);
    return {static_cast<uint8_t>(r * 255), static_cast<uint8_t>(g * 255), static_cast<uint8_t>(b * 255)};
}

int main() {
    const int W = 1280, H = 720;
    const int PW = 620, PH = 335;
    ProCanvas cv(W, H, {6, 10, 16});

    int px[4] = {14, 646, 14, 646};
    int py[4] = {14, 14, 368, 368};

    std::mt19937 rng(42);
    std::normal_distribution<double> shot_noise(0.0, 14.0);

    auto renderRoadScene = [&](int ox, int oy, bool enhanced) {
        int horizon = static_cast<int>(PH * 0.44);
        for (int y = 0; y < PH; ++y) {
            for (int x = 0; x < PW; ++x) {
                double val = 0.03;
                if (y >= horizon) {
                    double t = static_cast<double>(y - horizon) / (PH - horizon);
                    double half_w = 35.0 + t * 265.0;
                    double dx = std::abs(x - PW * 0.5);
                    if (dx < half_w) {
                        val = 0.22 + 0.06 * t;
                        if (std::abs(dx - (half_w - 4.0)) < 2.0) val = 0.85;
                        if (dx < 2.8 && ((y / 14) % 2 == 0)) val = 0.92;
                    } else {
                        val = 0.08 + 0.04 * t;
                    }
                } else {
                    double sky_t = static_cast<double>(y) / horizon;
                    val = 0.03 + 0.07 * sky_t * sky_t;
                }

                if (!enhanced) {
                    double noisy = std::clamp(val * 14.0 + shot_noise(rng), 0.0, 42.0);
                    uint8_t u = static_cast<uint8_t>(noisy);
                    cv.set(ox + x, oy + y, {u, u, static_cast<uint8_t>(std::min(255, int(u * 1.15)))});
                } else {
                    uint8_t r = static_cast<uint8_t>(std::clamp(val * 215.0, 0.0, 255.0));
                    uint8_t g = static_cast<uint8_t>(std::clamp(val * 235.0, 0.0, 255.0));
                    uint8_t b = static_cast<uint8_t>(std::clamp(val * 245.0, 0.0, 255.0));
                    cv.set(ox + x, oy + y, {r, g, b});
                }
            }
        }

        auto drawCar = [&](int u0, int v0, int bw, int bh, double lum) {
            for (int y = v0; y < v0 + bh; ++y) {
                for (int x = u0; x < u0 + bw; ++x) {
                    if (!enhanced) {
                        uint8_t u = static_cast<uint8_t>(std::clamp(lum * 16.0 + shot_noise(rng), 0.0, 46.0));
                        cv.set(ox + x, oy + y, {u, u, u});
                    } else {
                        bool is_window = (y > v0 + 4 && y < v0 + bh * 0.45 && x > u0 + 5 && x < u0 + bw - 5);
                        double shade = is_window ? 0.25 : lum;
                        uint8_t v = static_cast<uint8_t>(shade * 235.0);
                        cv.set(ox + x, oy + y, {static_cast<uint8_t>(v * 0.9), v, static_cast<uint8_t>(std::min(255, int(v * 1.08)))});
                    }
                }
            }
            if (enhanced) {
                cv.fillRect(ox + u0 + 3, oy + v0 + bh - 11, 11, 5, {255, 50, 50}, 0.95);
                cv.fillRect(ox + u0 + bw - 14, oy + v0 + bh - 11, 11, 5, {255, 50, 50}, 0.95);
                cv.rect(ox + u0 - 3, oy + v0 - 3, bw + 6, bh + 6, {0, 240, 170}, 0.95);
                cv.line(ox + u0 - 3, oy + v0 - 3, ox + u0 + 6, oy + v0 - 10, {0, 240, 170}, 0.7);
                cv.line(ox + u0 + bw + 3, oy + v0 - 3, ox + u0 + bw + 11, oy + v0 - 10, {0, 240, 170}, 0.7);
                cv.line(ox + u0 + 6, oy + v0 - 10, ox + u0 + bw + 11, oy + v0 - 10, {0, 240, 170}, 0.7);
            }
        };

        drawCar(185, 162, 78, 52, 0.75);
        drawCar(355, 154, 54, 38, 0.70);

        if (enhanced) {
            cv.text(ox + 182, oy + 140, "ID-1: 18.4M", {0, 255, 180});
            cv.text(ox + 352, oy + 132, "ID-2: 27.8M", {0, 255, 180});
        }
    };

    renderRoadScene(px[0], py[0], false);
    renderRoadScene(px[2], py[2], true);

    {
        int ox = px[1], oy = py[1];
        cv.fillRect(ox, oy, PW, PH, {5, 8, 14}, 1.0);
        int horizon = static_cast<int>(PH * 0.44);
        for (int ring = 1; ring <= 28; ++ring) {
            double t = static_cast<double>(ring) / 28.0;
            int y = horizon + static_cast<int>(t * t * (PH - horizon - 6));
            double depth = 50.0 * (1.0 - t * 0.88);
            RGB col = jetColor(1.0 - depth / 50.0);
            for (int x = 15; x < PW - 15; x += 3) {
                double dx = std::abs(x - PW * 0.5);
                double road_w = 35.0 + t * t * 265.0;
                if (dx < road_w + 40.0) cv.set(ox + x, oy + y, col);
            }
        }
        for (int y = 162; y < 214; y += 2)
            for (int x = 185; x < 263; x += 2)
                cv.set(ox + x, oy + y, jetColor(1.0 - 18.4 / 50.0));
        for (int y = 154; y < 192; y += 2)
            for (int x = 355; x < 409; x += 2)
                cv.set(ox + x, oy + y, jetColor(1.0 - 27.8 / 50.0));
    }

    {
        int ox = px[3], oy = py[3];
        cv.fillRect(ox, oy, PW, PH, {7, 12, 18}, 1.0);
        int ego_x = ox + PW / 2;
        int ego_y = oy + PH - 28;

        for (int r_m = 10; r_m <= 40; r_m += 10) {
            int rad = r_m * 7;
            cv.circle(ego_x, ego_y, rad, {25, 55, 75}, 0.8);
            cv.text(ego_x + rad - 24, ego_y - 10, std::to_string(r_m) + "M", {70, 130, 160});
        }
        cv.fillRect(ego_x - 8, ego_y - 14, 16, 26, {0, 210, 255}, 0.95);

        int t1_x = ego_x - 42, t1_y = ego_y - 128;
        for (int k = 1; k <= 6; ++k) cv.circle(t1_x, t1_y - k * 11, 2, {255, 190, 40}, 0.85);
        cv.rect(t1_x - 9, t1_y - 15, 18, 30, {0, 255, 160}, 1.0);
        cv.text(t1_x + 14, t1_y - 4, "V1: 18.4M", {0, 255, 160});

        int t2_x = ego_x + 48, t2_y = ego_y - 194;
        for (int k = 1; k <= 6; ++k) cv.circle(t2_x, t2_y + k * 9, 2, {255, 190, 40}, 0.85);
        cv.rect(t2_x - 9, t2_y - 15, 18, 30, {0, 255, 160}, 1.0);
        cv.text(t2_x + 14, t2_y - 4, "V2: 27.8M", {0, 255, 160});
    }

    const char* titles[4] = {
        "1. RAW CAMERA INPUT - 0.005 LUX",
        "2. 3D LIDAR SE3 PROJECTION - 25K PTS",
        "3. LIDAR-GUIDED ENHANCED + 3D MOT",
        "4. BEV RADAR & 3D KALMAN TRACKING"
    };
    for (int i = 0; i < 4; ++i) {
        cv.rect(px[i], py[i], PW, PH, {45, 85, 115}, 1.0);
        cv.fillRect(px[i] + 1, py[i] + 1, PW - 2, 20, {12, 22, 34}, 0.88);
        cv.text(px[i] + 10, py[i] + 7, titles[i], {180, 235, 255});
    }

    cv.savePPM("luxfusion_showcase.ppm");
    return 0;
}
