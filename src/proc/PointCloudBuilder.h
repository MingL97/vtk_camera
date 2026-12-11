#pragma once
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include "core/Frame.h"

namespace rgbd {

struct BuildOptions {
  bool median3 = true;      // 深度图中值滤波（结构光边缘噪声第一道闸）
  bool holeFill = true;     // 小空洞邻域填补
  double voxel = 0.01;      // 体素降采样格边长（米），<=0 关闭
  bool colorByHeight = false;  // false 且有彩色时 → 真实颜色（近距有视差鬼影，标定后消除）
  int edgeSkipMm = 60;      // 边缘跳变剔除：与 4 邻域深度差超此毫米数判为毛刺（0=关）
  double maxZ = 4.0;        // 量程上限（一代 Astra 4m 外基本是噪声，收紧防垃圾点撑爆取景框）
  int rgbDx = -20, rgbDy = 40;  // 彩色头视差常数补偿（--dump 边缘互相关实测 2026-12-10）
  // F-12：AI 语义图（与深度图同尺寸，-1=背景，>=0=COCO类）。非空时优先按类上色
  const int16_t* classMap = nullptr;
};

// depth(毫米图) -> 相机系点云：先图像域滤波，再反投影（顺序很重要）
// cleanOut 非空时输出"滤波后深度图"（A/B 对比用）
pcl::PointCloud<pcl::PointXYZRGB>::Ptr buildCloud(
    const Frame& f, const BuildOptions& opt, std::vector<uint16_t>* cleanOut = nullptr);

// 只做图像域清洗、不建点云（A/B 视图独立于显示模式，修 2026-12-10：
// 之前挂在 buildCloud 上导致网格模式下"已清洗"页空白）
void cleanDepthOnly(const Frame& f, const BuildOptions& opt, std::vector<uint16_t>* out);

}  // namespace rgbd
