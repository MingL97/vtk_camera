#pragma once
// F-16 普通 UVC 摄像头源（仅可见光）。
// Windows = Media Foundation；Linux 二期以 v4l2 同接口实现（P3 例外：平台 API 限于适配层）。
#include <string>

#include "camera/ICameraSource.h"

namespace rgbd {

class UvcCameraSource : public ICameraSource {
 public:
  ~UvcCameraSource() override;
  bool open(std::string* err) override;
  void close() override;
  bool next(Frame* out, int timeoutMs) override;
  std::string name() const override { return "UVC (可见光)"; }
  void setDeviceIndex(int i) { devIndex_ = i; }

 private:
  struct Impl;
  Impl* impl_ = nullptr;
  int devIndex_ = 0;
};

}  // namespace rgbd
