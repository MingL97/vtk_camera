#pragma once
#include <cstdint>
#include <vector>

namespace rgbd {

// 深度伪彩模式
enum DepthColormap {
  CM_GRAY = 0,    // 灰度（0~4m）
  CM_JET = 1,     // 距离 jet：蓝近红远，无效=品红
  CM_REGION = 2,  // 分物体：深度连通区域各上一色（脚本 demo 经典效果）
};

// depth(mm) → RGB888（3 字节/像素）。REGION 模式内部 2x 降采样做连通域，快。
void colorizeDepth(const uint16_t* depth, int w, int h, int mode,
                   std::vector<uint8_t>* rgb);

}  // namespace rgbd
