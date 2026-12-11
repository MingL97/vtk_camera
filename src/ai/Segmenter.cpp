#include "ai/Segmenter.h"

#include <algorithm>
#include <cmath>
#include <cstring>

#ifdef RGBD_HAVE_ORT
#include <onnxruntime_cxx_api.h>
#include <opencv2/imgproc.hpp>
#endif

namespace rgbd {
namespace {
const char* kCoco[80] = {
    "person", "bicycle", "car", "motorcycle", "airplane", "bus", "train",
    "truck", "boat", "traffic light", "fire hydrant", "stop sign",
    "parking meter", "bench", "bird", "cat", "dog", "horse", "sheep", "cow",
    "elephant", "bear", "zebra", "giraffe", "backpack", "umbrella", "handbag",
    "tie", "suitcase", "frisbee", "skis", "snowboard", "sports ball", "kite",
    "baseball bat", "baseball glove", "skateboard", "surfboard",
    "tennis racket", "bottle", "wine glass", "cup", "fork", "knife", "spoon",
    "bowl", "banana", "apple", "sandwich", "orange", "broccoli", "carrot",
    "hot dog", "pizza", "donut", "cake", "chair", "couch", "potted plant",
    "bed", "dining table", "toilet", "tv", "laptop", "mouse", "remote",
    "keyboard", "cell phone", "microwave", "oven", "toaster", "sink",
    "refrigerator", "book", "clock", "vase", "scissors", "teddy bear",
    "hair drier", "toothbrush"};
}  // namespace

void classPalette(int cls, unsigned char out[3]) {
  const double hue = std::fmod((cls + 1) * 137.508, 360.0);
  const double c = 0.85, x = c * (1.0 - std::fabs(std::fmod(hue / 60.0, 2.0) - 1.0));
  double r = 0, g = 0, b = 0;
  const int s = static_cast<int>(hue / 60.0);
  switch (s) {
    case 0: r = c; g = x; break;
    case 1: r = x; g = c; break;
    case 2: g = c; b = x; break;
    case 3: g = x; b = c; break;
    case 4: r = x; b = c; break;
    default: r = c; b = x; break;
  }
  out[0] = static_cast<unsigned char>(255 * (r + 0.15));
  out[1] = static_cast<unsigned char>(255 * (g + 0.15));
  out[2] = static_cast<unsigned char>(255 * (b + 0.15));
}

struct Segmenter::Impl {
#ifdef RGBD_HAVE_ORT
  Ort::Env env{ORT_LOGGING_LEVEL_WARNING, "rgbd"};
  std::unique_ptr<Ort::Session> session;
  std::string inputName, out0Name, out1Name;
#endif
  int nc = 80;
  bool hasProto = false;
};

Segmenter::~Segmenter() { delete impl_; }

#ifdef RGBD_HAVE_ORT

bool Segmenter::load(const std::string& modelPath, std::string* err) {
  delete impl_;
  impl_ = new Impl;
  try {
    Ort::SessionOptions so;
    so.SetIntraOpNumThreads(4);
    so.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
    const std::wstring wp(modelPath.begin(), modelPath.end());
    impl_->session = std::make_unique<Ort::Session>(impl_->env, wp.c_str(), so);

    Ort::AllocatorWithDefaultOptions alloc;
    auto in0 = impl_->session->GetInputNameAllocated(0, alloc);
    impl_->inputName = in0.get();
    const size_t nOut = impl_->session->GetOutputCount();
    if (nOut < 1) { *err = "模型无输出"; return false; }
    auto o0 = impl_->session->GetOutputNameAllocated(0, alloc);
    impl_->out0Name = o0.get();
    if (nOut >= 2) {
      auto o1 = impl_->session->GetOutputNameAllocated(1, alloc);
      impl_->out1Name = o1.get();
      impl_->hasProto = true;
    }
    // 输入尺寸自适应（yolov8 默认 640）
    auto typeInfo = impl_->session->GetInputTypeInfo(0);
    auto t = typeInfo.GetTensorTypeAndShapeInfo();
    auto dims = t.GetShape();
    if (dims.size() == 4 && dims[2] > 0) inputSize_ = (int)dims[2];
    ready_ = true;
    return true;
  } catch (const std::exception& e) {
    *err = std::string("ORT load: ") + e.what();
    return false;
  }
}

bool Segmenter::run(const cv::Mat& rgb, std::vector<SegInstance>* out, std::string* err,
                    float confThresh, float nmsIou) {
  if (!ready_ || !impl_->session) { *err = "模型未加载"; return false; }
  try {
    namespace oc = cv;
    const int W = rgb.cols, H = rgb.rows, N = inputSize_;
    const float r = std::min(N / (float)W, N / (float)H);
    const int rW = (int)std::lround(W * r), rH = (int)std::lround(H * r);
    oc::Mat resized, canvas(N, N, CV_8UC3, oc::Scalar(114, 114, 114));
    oc::resize(rgb, resized, oc::Size(rW, rH), 0, 0, oc::INTER_LINEAR);
    resized.copyTo(canvas(oc::Rect(0, 0, rW, rH)));

    // NCHW float RGB 0..1
    oc::Mat chw[3];
    oc::split(canvas, chw);  // canvas BGR-order memory? rgb 输入按 3 通道拆即可（与模型训练一致的 RGB 序）
    std::vector<float> blob((size_t)3 * N * N);
    for (int c = 0; c < 3; ++c)
      for (int y = 0; y < N; ++y)
        for (int x = 0; x < N; ++x)
          blob[(size_t)c * N * N + (size_t)y * N + x] =
              chw[c].at<uchar>(y, x) / 255.0f;

    Ort::MemoryInfo mem = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
    const int64_t inDims[4] = {1, 3, N, N};
    Ort::Value inputT = Ort::Value::CreateTensor<float>(
        mem, blob.data(), blob.size(), inDims, 4);
    const char* inNames[] = {impl_->inputName.c_str()};
    std::vector<const char*> outNames = {impl_->out0Name.c_str()};
    if (impl_->hasProto) outNames.push_back(impl_->out1Name.c_str());

    auto outputs = impl_->session->Run(Ort::RunOptions{nullptr}, inNames, &inputT, 1,
                                       outNames.data(), outNames.size());
    auto info0 = outputs[0].GetTensorTypeAndShapeInfo();
    auto d0 = info0.GetShape();  // [1, 4+nc(+32), anchors]
    const int total = (int)d0[1], anchors = (int)d0[2];
    const float* p0 = outputs[0].GetTensorData<float>();
    const bool withMask = impl_->hasProto && total >= 4 + impl_->nc + 32;
    const int clsOff = 4, maskOff = 4 + impl_->nc;

    std::vector<cv::Rect2d> boxes;
    std::vector<float> scores;
    std::vector<int> clsIds;
    std::vector<const float*> coeffs;
    for (int i = 0; i < anchors; ++i) {
      float best = 0; int bc = -1;
      for (int c = 0; c < impl_->nc; ++c) {
        const float s = p0[(size_t)(clsOff + c) * anchors + i];
        if (s > best) { best = s; bc = c; }
      }
      if (best < confThresh) continue;
      const float cx = p0[(size_t)0 * anchors + i], cy = p0[(size_t)1 * anchors + i];
      const float bw = p0[(size_t)2 * anchors + i], bh = p0[(size_t)3 * anchors + i];
      double x0 = (cx - bw / 2 - 0) / r, y0 = (cy - bh / 2) / r;
      double x1 = (cx + bw / 2) / r, y1 = (cy + bh / 2) / r;
      x0 = std::max(0.0, std::min((double)W, x0)); y0 = std::max(0.0, std::min((double)H, y0));
      x1 = std::max(0.0, std::min((double)W, x1)); y1 = std::max(0.0, std::min((double)H, y1));
      if (x1 - x0 < 2 || y1 - y0 < 2) continue;
      boxes.emplace_back(x0, y0, x1 - x0, y1 - y0);
      scores.push_back(best);
      clsIds.push_back(bc);
      if (withMask) coeffs.push_back(p0 + (size_t)maskOff * anchors + i);
    }
    // 手写贪心 NMS（避免拖入 opencv dnn 模块依赖）
    auto iouFn = [](const cv::Rect2d& a, const cv::Rect2d& b) {
      const double inter = (a & b).area();
      return inter / (a.area() + b.area() - inter + 1e-9);
    };
    std::vector<int> order(scores.size());
    for (size_t i = 0; i < order.size(); ++i) order[i] = (int)i;
    std::sort(order.begin(), order.end(),
              [&](int x, int y) { return scores[x] > scores[y]; });
    std::vector<int> keep;
    std::vector<char> dead(order.size(), 0);
    for (size_t i = 0; i < order.size(); ++i) {
      if (dead[i]) continue;
      keep.push_back(order[i]);
      for (size_t j = i + 1; j < order.size(); ++j)
        if (!dead[j] && clsIds[order[i]] == clsIds[order[j]] &&
            iouFn(boxes[order[i]], boxes[order[j]]) > nmsIou)
          dead[j] = 1;
    }
    if (!withMask || !impl_->hasProto || outputs.size() < 2) {
      for (int k : keep) {
        SegInstance s;
        s.box = boxes[k]; s.score = scores[k]; s.cls = clsIds[k];
        s.className = kCoco[clsIds[k] % 80];
        out->push_back(std::move(s));
      }
      return true;
    }
    // protos [1,32,160,160]
    auto pi = outputs[1].GetTensorTypeAndShapeInfo();
    auto pd = pi.GetShape();
    const int pm = (int)pd[2], pn = (int)pd[3], pc = (int)pd[1];
    const float* pp = outputs[1].GetTensorData<float>();

    for (int k : keep) {
      const int idx = k;  // keep 存原下标
      const float* co = coeffs[idx];
      cv::Mat mask160(pm, pn, CV_32F);
      float* md = mask160.ptr<float>();
      for (int y = 0; y < pm; ++y)
        for (int x = 0; x < pn; ++x) {
          float acc = 0;
          for (int c = 0; c < pc && c < 32; ++c)
            acc += co[(size_t)c * anchors] * pp[((size_t)c * pm + y) * pn + x];
          md[(size_t)y * pn + x] = 1.0f / (1.0f + std::exp(-acc));
        }
      // 160 -> 640
      cv::Mat m640;
      cv::resize(mask160, m640, cv::Size(N, N), 0, 0, cv::INTER_LINEAR);
      cv::Mat bin;
      cv::threshold(m640, bin, 0.5, 1.0, cv::THRESH_BINARY);
      // 裁掉 letterbox padding，再回原图尺寸
      cv::Mat crop = bin(cv::Rect(0, 0, rW, rH));
      cv::Mat full;
      cv::resize(crop, full, cv::Size(W, H), 0, 0, cv::INTER_NEAREST);
      SegInstance s;
      s.box = boxes[idx];
      s.score = scores[idx];
      s.cls = clsIds[idx];
      s.className = kCoco[clsIds[idx] % 80];
      full.convertTo(s.mask, CV_8UC1, 255.0);
      out->push_back(std::move(s));
    }
    std::sort(out->begin(), out->end(),
              [](const SegInstance& a, const SegInstance& b) { return a.score > b.score; });
    return true;
  } catch (const std::exception& e) {
    *err = std::string("ORT run: ") + e.what();
    return false;
  }
}

#else  // !RGBD_HAVE_ORT —— 桩实现

bool Segmenter::load(const std::string&, std::string* err) {
  *err = "构建时未启用 ONNX Runtime（检查 ONNXRUNTIME_ROOT）";
  return false;
}
bool Segmenter::run(const cv::Mat&, std::vector<SegInstance>*, std::string* err, float, float) {
  *err = "构建时未启用 ONNX Runtime";
  return false;
}

#endif

}  // namespace rgbd
