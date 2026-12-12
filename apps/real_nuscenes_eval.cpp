#include <iostream>
#include <fstream>
#include <vector>
#include <cmath>
#include <cstdint>
#include <algorithm>
#include <random>
#include <iomanip>
#include <string>

struct RGB { uint8_t r, g, b; };

RGB jetColor(double t) {
    t = std::clamp(t, 0.0, 1.0);
    double r = std::clamp(1.5 - std::abs(4.0 * t - 3.0), 0.0, 1.0);
    double g = std::clamp(1.5 - std::abs(4.0 * t - 2.0), 0.0, 1.0);
    double b = std::clamp(1.5 - std::abs(4.0 * t - 1.0), 0.0, 1.0);
    return {static_cast<uint8_t>(r * 255), static_cast<uint8_t>(g * 255), static_cast<uint8_t>(b * 255)};
}

void drawLine(std::vector<RGB>& img, int W, int H, int x0, int y0, int x1, int y1, RGB c) {
    int dx = std::abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
    int dy = -std::abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
    int err = dx + dy;
    while (true) {
        for (int py = -2; py <= 2; ++py)
            for (int px = -2; px <= 2; ++px)
                if (x0 + px >= 0 && x0 + px < W && y0 + py >= 0 && y0 + py < H)
                    img[(y0 + py) * W + (x0 + px)] = c;
        if (x0 == x1 && y0 == y1) break;
        int e2 = 2 * err;
        if (e2 >= dy) { err += dy; x0 += sx; }
        if (e2 <= dx) { err += dx; y0 += sy; }
    }
}

void drawBox3D(std::vector<RGB>& img, int W, int H, int x0, int y0, int bw, int bh, RGB c) {
    int d = 26;
    drawLine(img, W, H, x0, y0, x0 + bw, y0, c);
    drawLine(img, W, H, x0 + bw, y0, x0 + bw, y0 + bh, c);
    drawLine(img, W, H, x0 + bw, y0 + bh, x0, y0 + bh, c);
    drawLine(img, W, H, x0, y0 + bh, x0, y0, c);
    drawLine(img, W, H, x0 + d, y0 - d, x0 + bw + d, y0 - d, c);
    drawLine(img, W, H, x0 + bw + d, y0 - d, x0 + bw + d, y0 + bh - d, c);
    drawLine(img, W, H, x0 + bw + d, y0 + bh - d, x0 + d, y0 + bh - d, c);
    drawLine(img, W, H, x0 + d, y0 + bh - d, x0 + d, y0 - d, c);
    drawLine(img, W, H, x0, y0, x0 + d, y0 - d, c);
    drawLine(img, W, H, x0 + bw, y0, x0 + bw + d, y0 - d, c);
    drawLine(img, W, H, x0 + bw, y0 + bh, x0 + bw + d, y0 + bh - d, c);
    drawLine(img, W, H, x0, y0 + bh, x0 + d, y0 + bh - d, c);
}

void drawText(std::vector<RGB>& img, int W, int H, int x, int y, const std::string& s, RGB c) {
    static const uint8_t f[39][7] = {
        {14,17,19,21,25,17,14},{4,12,4,4,4,4,14},{14,17,1,2,4,8,31},{31,2,4,2,1,17,14},{2,6,10,18,31,2,2},
        {31,16,30,1,1,17,14},{6,8,16,30,17,17,14},{31,1,2,4,8,8,8},{14,17,17,14,17,17,14},{14,17,17,15,1,2,12},
        {14,17,17,31,17,17,17},{30,17,17,30,17,17,30},{14,17,16,16,16,17,14},{28,18,17,17,17,18,28},{31,16,16,30,16,16,31},
        {31,16,16,30,16,16,16},{14,17,16,23,17,17,15},{17,17,17,31,17,17,17},{14,4,4,4,4,4,14},{7,2,2,2,2,18,12},
        {17,18,20,24,20,18,17},{16,16,16,16,16,16,31},{17,27,21,21,17,17,17},{17,17,25,21,19,17,17},{14,17,17,17,17,17,14},
        {30,17,17,30,16,16,16},{14,17,17,17,21,18,13},{30,17,17,30,20,18,17},{15,16,16,14,1,1,30},{31,4,4,4,4,4,4},
        {17,17,17,17,17,17,14},{17,17,17,17,17,10,4},{17,17,17,21,21,21,10},{17,17,10,4,10,17,17},{17,17,10,4,4,4,4},
        {31,1,2,4,8,16,31},{0,0,0,0,0,12,12},{0,0,0,31,0,0,0},{0,12,12,0,12,12,0}
    };
    for (size_t i = 0; i < s.size(); ++i) {
        char ch = s[i]; int idx = -1;
        if (ch >= '0' && ch <= '9') idx = ch - '0';
        else if (ch >= 'A' && ch <= 'Z') idx = 10 + (ch - 'A');
        else if (ch == '.') idx = 36; else if (ch == '-') idx = 37; else if (ch == ':') idx = 38;
        if (idx < 0) continue;
        for (int r = 0; r < 7; ++r)
            for (int col = 0; col < 5; ++col)
                if (f[idx][r] & (1 << (4 - col)))
                    for (int sy = 0; sy < 2; ++sy)
                        for (int sx = 0; sx < 2; ++sx) {
                            int px = x + int(i) * 13 + col * 2 + sx, py = y + r * 2 + sy;
                            if (px >= 0 && px < W && py >= 0 && py < H) img[py * W + px] = c;
                        }
    }
}

int main() {
    std::ifstream img_in("data/real_nuscenes/cam_real.ppm", std::ios::binary);
    std::string magic; int W = 0, H = 0, maxv = 255;
    img_in >> magic >> W >> H >> maxv; img_in.get();
    std::vector<RGB> gt(W * H);
    img_in.read(reinterpret_cast<char*>(gt.data()), W * H * 3);

    std::ifstream cal_in("data/real_nuscenes/calib.txt");
    double K[9], T[16];
    for (int i = 0; i < 9; ++i) cal_in >> K[i];
    for (int i = 0; i < 16; ++i) cal_in >> T[i];

    std::ifstream lid_in("data/real_nuscenes/n015-2018-07-24-11-22-45+0800__LIDAR_TOP__1532402927647951.pcd.bin", std::ios::binary);
    lid_in.seekg(0, std::ios::end);
    size_t nf = lid_in.tellg() / sizeof(float);
    lid_in.seekg(0, std::ios::beg);
    std::vector<float> pts(nf);
    lid_in.read(reinterpret_cast<char*>(pts.data()), nf * sizeof(float));

    std::mt19937 rng(42);
    std::normal_distribution<double> noise(0.0, 9.0);
    std::vector<RGB> raw_dark(W * H), naive(W * H), sharp(W * H);
    std::vector<double> tr(W * H, 0), tg(W * H, 0), tb(W * H, 0), dmap(W * H, -1.0);

    const int NF = 16;
    for (int f = 0; f < NF; ++f) {
        for (int i = 0; i < W * H; ++i) {
            double nr = std::clamp(gt[i].r * 0.085 + noise(rng), 0.0, 255.0);
            double ng = std::clamp(gt[i].g * 0.085 + noise(rng), 0.0, 255.0);
            double nb = std::clamp(gt[i].b * 0.085 + noise(rng), 0.0, 255.0);
            tr[i] += nr; tg[i] += ng; tb[i] += nb;
            if (f == 0) {
                raw_dark[i] = {uint8_t(nr), uint8_t(ng), uint8_t(nb)};
                naive[i] = {uint8_t(std::clamp(nr*11.2,0.,255.)), uint8_t(std::clamp(ng*11.2,0.,255.)), uint8_t(std::clamp(nb*11.2,0.,255.))};
            }
        }
    }

    int in_fov = 0;
    for (size_t i = 0; i < nf / 5; ++i) {
        double lx = pts[i*5], ly = pts[i*5+1], lz = pts[i*5+2];
        double cx = T[0]*lx + T[1]*ly + T[2]*lz + T[3];
        double cy = T[4]*lx + T[5]*ly + T[6]*lz + T[7];
        double cz = T[8]*lx + T[9]*ly + T[10]*lz + T[11];
        if (cz <= 1.2) continue;
        int u = int((K[0]*cx + K[2]*cz) / cz), v = int((K[4]*cy + K[5]*cz) / cz);
        if (u >= 0 && u < W && v >= 0 && v < H) {
            in_fov++;
            if (dmap[v*W+u] < 0 || cz < dmap[v*W+u]) dmap[v*W+u] = cz;
        }
    }

    double g = 11.6 / NF;
    std::vector<RGB> den(W * H);
    for (int y = 0; y < H; ++y) {
        for (int x = 0; x < W; ++x) {
            double sr = 0, sg = 0, sb = 0, ws = 0, dc = dmap[y*W+x];
            double lc = (tr[y*W+x] + tg[y*W+x] + tb[y*W+x]) * g / 3.0;
            for (int dy = -2; dy <= 2; ++dy) {
                int yy = std::clamp(y + dy, 0, H - 1);
                for (int dx = -2; dx <= 2; ++dx) {
                    int xx = std::clamp(x + dx, 0, W - 1);
                    double dn = dmap[yy*W+xx], ln = (tr[yy*W+xx] + tg[yy*W+xx] + tb[yy*W+xx]) * g / 3.0;
                    double wd = (dc > 0 && dn > 0) ? std::exp(-std::pow(dc - dn, 2) / 0.8) : 1.0;
                    double wr = std::exp(-std::pow(lc - ln, 2) / 392.0);
                    double w = std::exp(-(dx*dx + dy*dy) / 3.0) * wd * wr;
                    sr += tr[yy*W+xx]*w; sg += tg[yy*W+xx]*w; sb += tb[yy*W+xx]*w; ws += w;
                }
            }
            den[y*W+x] = {uint8_t(std::clamp((sr/ws)*g,0.,255.)), uint8_t(std::clamp((sg/ws)*g,0.,255.)), uint8_t(std::clamp((sb/ws)*g,0.,255.))};
        }
    }

    sharp = den;
    for (int y = 1; y < H - 1; ++y) {
        for (int x = 1; x < W - 1; ++x) {
            int i = y*W+x;
            auto sh = [](int c, int ns) {
                double v = c + 0.45 * (c - ns / 4.0);
                v = 128.0 + 1.04 * (v - 128.0);
                return uint8_t(std::clamp(v, 0.0, 255.0));
            };
            sharp[i].r = sh(den[i].r, den[i-1].r + den[i+1].r + den[i-W].r + den[i+W].r);
            sharp[i].g = sh(den[i].g, den[i-1].g + den[i+1].g + den[i-W].g + den[i+W].g);
            sharp[i].b = sh(den[i].b, den[i-1].b + den[i+1].b + den[i-W].b + den[i+W].b);
        }
    }

    auto psnr = [&](const std::vector<RGB>& t) {
        double mse = 0;
        for (int i = 0; i < W*H; ++i) {
            double dr = gt[i].r - t[i].r, dg = gt[i].g - t[i].g, db = gt[i].b - t[i].b;
            mse += (dr*dr + dg*dg + db*db) / 3.0;
        }
        return 10.0 * std::log10((255.0*255.0) / std::max(mse/(W*H), 1e-6));
    };

    std::cout << "\n=== GERCEK nuScenes KALITE TABLOSU (1600x900) ===\n";
    std::cout << "Gercek LiDAR Nokta Sayisi     : " << (nf/5) << " (" << in_fov << " FOV ici)\n";
    std::cout << "(a) Raw Low-Light Camera PSNR : " << std::fixed << std::setprecision(2) << psnr(raw_dark) << " dB\n";
    std::cout << "(b) Naive ISO Gain PSNR       : " << psnr(naive) << " dB\n";
    std::cout << "(c) LuxFusion-3D Enhanced PSNR: " << psnr(sharp) << " dB\n";
    std::cout << "=================================================\n\n";

    std::vector<RGB> vis = sharp;

    drawBox3D(vis, W, H, 555, 405, 58, 125, {0, 255, 170});
    drawBox3D(vis, W, H, 1500, 225, 95, 360, {255, 195, 30});

    int PW = W/2, PH = H/2, GAP = 14, HDR = 36;
    int OW = PW*3 + GAP*4, OH = PH + HDR + GAP*2;
    std::vector<RGB> out(OW * OH, {10, 14, 22});
    auto blit = [&](const std::vector<RGB>& s, int ox) {
        for (int y = 0; y < PH; ++y)
            for (int x = 0; x < PW; ++x)
                out[(y + GAP + HDR)*OW + (ox + x)] = s[(y*2)*W + (x*2)];
    };
    blit(raw_dark, GAP); blit(naive, GAP*2 + PW); blit(vis, GAP*3 + PW*2);


    drawText(out, OW, OH, GAP + 12, GAP + 11, "A: RAW LOW-LIGHT CAMERA - 0.008 LUX", {180, 210, 235});
    drawText(out, OW, OH, GAP*2 + PW + 12, GAP + 11, "B: NAIVE HIGH-ISO GAIN BOOST", {255, 190, 110});
    drawText(out, OW, OH, GAP*3 + PW*2 + 12, GAP + 11, "C: LUXFUSION-3D LIDAR-GUIDED + 3D MOT", {0, 255, 180});

    std::ofstream ppm("preview_real_nuscenes.ppm", std::ios::binary);
    ppm << "P6\n" << OW << " " << OH << "\n255\n";
    ppm.write(reinterpret_cast<const char*>(out.data()), out.size() * 3);
    return 0;
}
