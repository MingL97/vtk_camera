#pragma once
#include <OpenNI.h>
#include <mutex>
#include <vector>

#include "camera/ICameraSource.h"

namespace rgbd {

// Astra（OpenNI2 路线）。此版本 OpenNI.h 无带超时的 readFrame，
// 采用官方推荐的 NewFrameListener 事件模式：监听线程写缓存，next() 取最新帧。
class OpenNI2Source : public ICameraSource {
 public:
  ~OpenNI2Source() override;
  bool open(std::string* err) override;
  void close() override;
  bool next(Frame* out, int timeoutMs) override;  // timeoutMs 忽略（覆盖式最新帧）
  std::string name() const override { return "OpenNI2 (Astra)"; }
  bool hasColor() const { return color_ok_; }
  void setDeviceUri(const std::string& uri) { uri_ = uri; }  // 空=自动选第一台
  // 热插拔死局解锁：shutdown 释放进程内全部设备表/线程，下次 open 重新 initialize。
  // 只应在确认无活动流后由重连线程调用（2026-12-11 C1 复验）
  static void resetDriver();

 private:
  class FrameSink;  // NewFrameListener 实现，friend 访问缓存

  static bool pickDepthMode(const openni::SensorInfo* info, openni::VideoMode* out);
  bool pickColorMode(const openni::SensorInfo* info, openni::VideoMode* out);  // 会记 colorFmt_

  openni::Device dev_;
  openni::VideoStream depth_, color_;
  std::string uri_;
  bool opened_ = false;
  bool color_ok_ = false;
  int colorFmt_ = openni::PIXEL_FORMAT_RGB888;  // pickColorMode 决策结果

  std::mutex mtx_;
  bool newDepth_ = false;
  int dw_ = 0, dh_ = 0;
  double dts_ = 0.0;
  std::vector<uint16_t> depthBuf_;
  std::vector<uint8_t> colorBuf_;
  int cw_ = 0, ch_ = 0;
  bool colorFresh_ = false;

  // 诊断计数（close 时打印）
  int cbDepth_ = 0, cbColor_ = 0, cbColorBad_ = 0, cbNull_ = 0;
  int lastColorBytes_ = 0, lastColorW_ = 0, lastColorH_ = 0;

  // R-1 标定：orbbec 扩展属性 OBEXTENSION_ID_CAM_PARAMS（l=深度IR，r=彩色，r2l=彩色→深度）
  bool calibValid_ = false;
  Intrinsics depthK_{575.0, 575.0, 320.0, 240.0};
  Intrinsics colorK_{575.0, 575.0, 320.0, 240.0};
  RigidTransform d2c_{};

  class FrameSink;
  // 每【流】一个监听器实例：OpenNI.h 把回调句柄存在监听器自身成员里，
  // 同一实例注册两条流会互相覆盖句柄 → 注销时 AV（已踩过）
  FrameSink* sinkDepth_ = nullptr;
  FrameSink* sinkColor_ = nullptr;
};

}  // namespace rgbd
