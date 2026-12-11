#pragma once
// F-11：ONNX Runtime 实例分割后端（yolov8-seg 家族，CPU EP）。
// 依赖缺失（HAVE_ORT 关）时编译为桩，run() 返回 false 带说明。
#include <string>
#include <vector>

#include <opencv2/core.hpp>

namespace rgbd {

struct SegInstance {
  int cls = -1;             // COCO 类 id（0..79）
  float score = 0.f;
  cv::Rect box;             // 原图像素坐标
  cv::Mat mask;             // CV_8UC1，与原图同尺寸，{0,255}
  std::string className;
};

// 固定类配色（黄金角），与 2D/3D/CSV 共用，保证同一类到处同色
void classPalette(int cls, unsigned char out[3]);

class Segmenter {
 public:
  ~Segmenter();
  bool load(const std::string& modelPath, std::string* err);
  bool ready() const { return ready_; }
  // rgb 输入 CV_8UC3（RGB 序）。out 按 score 降序。
  bool run(const cv::Mat& rgb, std::vector<SegInstance>* out, std::string* err,
           float confThresh = 0.35f, float nmsIou = 0.45f);
  int inputSize() const { return inputSize_; }

 private:
  struct Impl;
  Impl* impl_ = nullptr;
  bool ready_ = false;
  int inputSize_ = 640;
};

}  // namespace rgbd
