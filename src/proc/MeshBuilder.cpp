#include "proc/MeshBuilder.h"

#include <algorithm>
#include <cmath>

#include "ai/Segmenter.h"

namespace rgbd {

MeshData buildMesh(const Frame& f, const MeshOptions& o) {
  MeshData m;
  if (f.width <= 2 || f.height <= 2 || f.depth_mm.empty()) return m;
  const int W = f.width, H = f.height, S = std::max(1, o.stride);
  const int gw = (W - 1) / S + 1, gh = (H - 1) / S + 1;

  // 顶点有效性：非零 + 量程 + 跳变过滤后由成面检查兜底
  std::vector<float> zf(static_cast<size_t>(gw) * gh, 0.f);
  std::vector<int> vid(static_cast<size_t>(W) * H, -1);  // 像素→顶点 反查（仅采样位）
  const double fx = f.depthK.fx, fy = f.depthK.fy;
  const double cx = f.depthK.cx, cy = f.depthK.cy;
  float bnd[6] = {1e30f, -1e30f, 1e30f, -1e30f, 1e30f, -1e30f};

  m.xyz.reserve(static_cast<size_t>(gw) * gh * 3);
  m.rgb.reserve(static_cast<size_t>(gw) * gh * 3);
  const bool hasRgb = o.useRgb && f.rgb.size() == static_cast<size_t>(W) * H * 3;

  for (int gy = 0; gy < gh; ++gy) {
    const int py = gy * S;
    if (py >= H) break;
    for (int gx = 0; gx < gw; ++gx) {
      const int px = gx * S;
      if (px >= W) break;
      const uint16_t d = f.depth_mm[static_cast<size_t>(py) * W + px];
      if (!d) continue;
      const double z = d * 0.001;
      if (z < 0.15 || z > o.maxZ) continue;
      const int id = static_cast<int>(m.xyz.size() / 3);
      vid[static_cast<size_t>(py) * W + px] = id;
      zf[static_cast<size_t>(gy) * gw + gx] = static_cast<float>(z);
      const float X = static_cast<float>((px - cx) * z / fx);
      const float Y = static_cast<float>((py - cy) * z / fy);
      m.xyz.insert(m.xyz.end(), {X, Y, static_cast<float>(z)});
      if (o.classMap) {
        const int16_t sem = o.classMap[static_cast<size_t>(py) * W + px];
        if (sem >= 0) {
          uint8_t pc[3];
          classPalette(sem, pc);
          m.rgb.insert(m.rgb.end(), {pc[0], pc[1], pc[2]});
        } else {
          m.rgb.insert(m.rgb.end(), {60, 60, 70});  // AI 背景：深灰
        }
      } else if (hasRgb) {
        const int sx = std::min(W - 1, std::max(0, px + o.rgbDx));
        const int sy = std::min(H - 1, std::max(0, py + o.rgbDy));
        const uint8_t* s = f.rgb.data() + (static_cast<size_t>(sy) * W + sx) * 3;
        m.rgb.insert(m.rgb.end(), {s[0], s[1], s[2]});
      } else {
        const unsigned char g = static_cast<unsigned char>(
            std::min(255.0, 255.0 - z * 50.0));
        m.rgb.insert(m.rgb.end(), {g, g, g});
      }
      bnd[0] = std::min(bnd[0], X); bnd[1] = std::max(bnd[1], X);
      bnd[2] = std::min(bnd[2], Y); bnd[3] = std::max(bnd[3], Y);
      bnd[4] = std::min(bnd[4], static_cast<float>(z));
      bnd[5] = std::max(bnd[5], static_cast<float>(z));
    }
  }
  if (m.xyz.size() < 12) { m.tris.clear(); return m; }
  for (int i = 0; i < 6; ++i) m.bounds[i] = bnd[i];

  // 成面：采样网格相邻四顶点，四角深度两两跳变 <= jumpMm 才出两个三角形
  m.tris.reserve(static_cast<size_t>(gw) * gh * 4);
  const auto depthAt = [&](int gx, int gy) -> uint16_t {
    return f.depth_mm[static_cast<size_t>(gy * S) * W + gx * S];
  };
  for (int gy = 0; gy + 1 < gh; ++gy) {
    for (int gx = 0; gx + 1 < gw; ++gx) {
      const int i00 = vid[static_cast<size_t>(gy * S) * W + gx * S];
      const int i10 = vid[static_cast<size_t>(gy * S) * W + (gx + 1) * S];
      const int i01 = vid[static_cast<size_t>((gy + 1) * S) * W + gx * S];
      const int i11 = vid[static_cast<size_t>((gy + 1) * S) * W + (gx + 1) * S];
      if (i00 < 0 || i10 < 0 || i01 < 0 || i11 < 0) continue;
      const uint16_t d00 = depthAt(gx, gy), d10 = depthAt(gx + 1, gy);
      const uint16_t d01 = depthAt(gx, gy + 1), d11 = depthAt(gx + 1, gy + 1);
      const uint16_t dmin = std::min(std::min(d00, d10), std::min(d01, d11));
      const uint16_t dmax = std::max(std::max(d00, d10), std::max(d01, d11));
      if (static_cast<int>(dmax) - static_cast<int>(dmin) > o.jumpMm) continue;
      m.tris.insert(m.tris.end(), {i00, i10, i11, i00, i11, i01});
    }
  }
  return m;
}

}  // namespace rgbd
