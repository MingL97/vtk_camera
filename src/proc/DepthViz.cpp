#include "proc/DepthViz.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace rgbd {
namespace {

void jet(double t, uint8_t out[3]) {
  out[0] = static_cast<uint8_t>(255 * std::min(1.0, std::max(0.0, 1.5 - std::fabs(4 * t - 3))));
  out[1] = static_cast<uint8_t>(255 * std::min(1.0, std::max(0.0, 1.5 - std::fabs(4 * t - 2))));
  out[2] = static_cast<uint8_t>(255 * std::min(1.0, std::max(0.0, 1.5 - std::fabs(4 * t - 1))));
}

void hsvRgb(double hh, double s, double v, uint8_t out[3]) {
  const double c = v * s, x = c * (1.0 - std::fabs(std::fmod(hh / 60.0, 2.0) - 1.0));
  double r = 0, g = 0, b = 0;
  if (hh < 60) { r = c; g = x; }
  else if (hh < 120) { r = x; g = c; }
  else if (hh < 180) { g = c; b = x; }
  else if (hh < 240) { g = x; b = c; }
  else if (hh < 300) { r = x; b = c; }
  else { r = c; b = x; }
  const double m = v - c;
  out[0] = static_cast<uint8_t>(255 * (r + m));
  out[1] = static_cast<uint8_t>(255 * (g + m));
  out[2] = static_cast<uint8_t>(255 * (b + m));
}
}  // namespace

void colorizeDepth(const uint16_t* depth, int w, int h, int mode,
                   std::vector<uint8_t>* rgb) {
  rgb->assign(static_cast<size_t>(w) * h * 3, 0);
  if (mode == CM_GRAY) {
    for (size_t i = 0; i < static_cast<size_t>(w) * h; ++i) {
      const uint16_t d = depth[i];
      const uint8_t v = d ? static_cast<uint8_t>(std::min(255, static_cast<int>(d / 16))) : 0;
      (*rgb)[i * 3] = (*rgb)[i * 3 + 1] = (*rgb)[i * 3 + 2] = v;
    }
    return;
  }
  if (mode == CM_JET) {
    uint8_t c[3];
    for (size_t i = 0; i < static_cast<size_t>(w) * h; ++i) {
      const uint16_t d = depth[i];
      uint8_t* o = rgb->data() + i * 3;
      if (!d) { o[0] = 220; o[1] = 30; o[2] = 220; continue; }
      if (d > 4000) { o[0] = o[1] = o[2] = 130; continue; }
      jet((d - 300) / 3700.0, c);
      o[0] = c[0]; o[1] = c[1]; o[2] = c[2];
    }
    return;
  }

  // CM_REGION：2x 降采样网格上做深度约束的连通域（BFS），每域一个饱和色
  const int gw = w / 2, gh = h / 2;
  if (gw <= 0 || gh <= 0) return;
  std::vector<int16_t> cid(static_cast<size_t>(gw) * gh, -1);
  std::vector<uint8_t> compCol;  // 3/comp
  const double tol = 45.0;       // 邻域深度差容差(mm)：大于此视为不同物体表面
  int next = 0;
  std::vector<int> stack;
  stack.reserve(4096);
  const auto depthG = [&](int x, int y) -> uint16_t {
    return depth[static_cast<size_t>(2 * y) * w + 2 * x];
  };
  for (int sy = 0; sy < gh; ++sy) {
    for (int sx = 0; sx < gw; ++sx) {
      const size_t s0 = static_cast<size_t>(sy) * gw + sx;
      if (cid[s0] >= 0) continue;
      const uint16_t d0 = depthG(sx, sy);
      if (!d0) { cid[s0] = -2; continue; }  // -2 = 访问过的无效
      const int id = next++;
      double sum = 0; int cnt = 0;
      stack.clear(); stack.push_back(static_cast<int>(s0));
      cid[s0] = id;
      while (!stack.empty()) {
        const int p = stack.back(); stack.pop_back();
        const int px = p % gw, py = p / gw;
        sum += depthG(px, py); ++cnt;
        const int nb[4][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
        for (auto& q : nb) {
          const int nx = px + q[0], ny = py + q[1];
          if (nx < 0 || ny < 0 || nx >= gw || ny >= gh) continue;
          const size_t ni = static_cast<size_t>(ny) * gw + nx;
          if (cid[ni] != -1) continue;
          const uint16_t dn = depthG(nx, ny);
          if (!dn) { cid[ni] = -2; continue; }
          if (std::fabs(static_cast<int>(dn) - static_cast<int>(depthG(px, py))) > tol) continue;
          cid[ni] = id;
          stack.push_back(static_cast<int>(ni));
        }
      }
      // 太小团块判噪声：涂黑（不参与上色），避免雪花点各占一色
      uint8_t col[3] = {0, 0, 0};
      if (cnt >= 30) {
        const double hue = std::fmod(id * 137.508, 360.0);  // 黄金角配色，相邻域必不同色
        hsvRgb(hue, 0.72, 0.95, col);
      }
      compCol.insert(compCol.end(), {col[0], col[1], col[2]});
    }
  }
  // 上采样回原分辨率（最近邻，块状感反而有"论文图"味）
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      const int gx = x / 2, gy = y / 2;
      const int id = cid[static_cast<size_t>(gy) * gw + gx];
      uint8_t* o = rgb->data() + (static_cast<size_t>(y) * w + x) * 3;
      if (id >= 0 && static_cast<size_t>(id) * 3 + 2 < compCol.size()) {
        o[0] = compCol[id * 3]; o[1] = compCol[id * 3 + 1]; o[2] = compCol[id * 3 + 2];
      } else {
        o[0] = 12; o[1] = 12; o[2] = 16;  // 无效/噪声：近黑
      }
    }
  }
}

}  // namespace rgbd
