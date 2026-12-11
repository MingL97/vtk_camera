#pragma once
// 合成数据源：无相机也能全流程压测 采集→滤波→反投影→渲染 路径（防回归的核心测试资产）。
#include "camera/ICameraSource.h"

namespace rgbd {

class FakeSource : public ICameraSource {
 public:
  bool open(std::string* err) override;
  void close() override {}
  bool next(Frame* out, int timeoutMs) override;
  std::string name() const override { return "Fake (合成波形)"; }

 private:
  int seq_ = 0;
};

}  // namespace rgbd
