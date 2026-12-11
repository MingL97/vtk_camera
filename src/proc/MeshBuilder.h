#pragma once
// 有序深度图 → 三角网格（组织化点云的直接三角化，不需要位姿）。
// 定位：M1 的"即时表面"；带位姿的 TSDF 体素融合在二期（docs/01 F-09 二期项）。
#include <vector>

#include "core/Frame.h"

namespace rgbd {

struct MeshOptions {
  int stride = 2;      // 采样步长（像素），2 → 320x240 顶点网格
  int jumpMm = 45;     // 四角深度跳变超过此值不成面（防止把空洞边/毛刺连进网格）
  bool useRgb = true;  // 彩色可用则用真实颜色，否则深度灰阶
  double maxZ = 4.0;   // 量程上限（同点云，防远景垃圾撑爆取景框）
  int rgbDx = -20, rgbDy = 40;  // 视差常数补偿（--dump 实测）
  const int16_t* classMap = nullptr;  // F-12 AI 类图，非空则顶点按类上色
};

struct MeshData {
  std::vector<float> xyz;             // 顶点，3/点
  std::vector<unsigned char> rgb;     // 3/点
  std::vector<int> tris;              // 索引，3/三角
  float bounds[6] = {0, 0, 0, 0, 0, 0};
  bool empty() const { return tris.empty(); }
};

MeshData buildMesh(const Frame& f, const MeshOptions& o);

}  // namespace rgbd
