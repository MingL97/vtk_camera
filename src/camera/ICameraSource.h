#pragma once
// 采集层抽象：换相机 = 加一个实现类，下游零改动。
#include <string>

#include "core/Frame.h"

namespace rgbd {

class ICameraSource {
 public:
  virtual ~ICameraSource() = default;
  virtual bool open(std::string* err) = 0;
  virtual void close() = 0;
  // timeoutMs=0 表示只取当前缓冲的最新帧，没有立刻返回 false
  virtual bool next(Frame* out, int timeoutMs) = 0;
  virtual std::string name() const = 0;
};

}  // namespace rgbd
