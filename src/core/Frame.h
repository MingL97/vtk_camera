#pragma once
// 统一的帧格式：所有下游（点云生成/重建/AI/渲染）只认这个结构，不认识相机型号。
#include <array>
#include <cstdint>
#include <vector>

namespace rgbd {

struct Intrinsics {
  // 缺省值仅为占位！必须用你 Astra 子型号的真实标定值替换
  // （来源：OrbbecViewer 信息面板 / SDK 每帧属性，勿抄死网络帖子）
  double fx = 575.0, fy = 575.0, cx = 320.0, cy = 240.0;
};

struct RigidTransform {  // depth 相机坐标系 -> color 相机坐标系
  std::array<double, 9> R{1, 0, 0, 0, 1, 0, 0, 0, 1};
  std::array<double, 3> t{0, 0, 0};
};

struct Frame {
  int width = 0, height = 0;          // 深度图尺寸
  int rgbWidth = 0, rgbHeight = 0;    // 彩色独立尺寸（UVC/Astra 可能小于深度）
  std::vector<uint16_t> depth_mm;  // 行优先，单位毫米，0 = 无效
  std::vector<uint8_t> rgb;        // rgbWidth*rgbHeight*3，可为空
  double timestamp_s = 0.0;        // 单调时钟，秒
  Intrinsics depthK, colorK;
  RigidTransform depthToColor;
};

}  // namespace rgbd
