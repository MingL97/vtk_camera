#include "camera/OpenNI2Source.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <thread>

namespace rgbd {
namespace {
bool g_openni_inited = false;
}  // namespace

void OpenNI2Source::resetDriver() {
  openni::OpenNI::shutdown();
  g_openni_inited = false;
}

namespace {

// VideoMode 在此版本 OpenNI.h 里是 getFps()
int modeCost(const openni::VideoMode& m, int w, int h, int fps) {
  return std::abs(m.getResolutionX() - w) * 1000 +
         std::abs(m.getResolutionY() - h) * 10 +
         std::abs(m.getFps() - fps);
}
}  // namespace

class OpenNI2Source::FrameSink : public openni::VideoStream::NewFrameListener {
 public:
  explicit FrameSink(OpenNI2Source* owner) : owner_(owner) {}

 protected:
  void onNewFrame(openni::VideoStream& stream) override {
    openni::VideoFrameRef ref;
    if (stream.readFrame(&ref) != openni::STATUS_OK) return;
    // 注意：回调传入的是临时 VideoStream 包装对象，不能按地址比较，必须按传感器类型
    const bool isDepth =
        stream.getSensorInfo().getSensorType() == openni::SENSOR_DEPTH;
    if (!ref.getData() || ref.getWidth() <= 0 || ref.getHeight() <= 0 ||
        ref.getWidth() > 4096 || ref.getHeight() > 4096) {
      ++owner_->cbNull_;
      return;  // 断流瞬间可能给出空帧
    }
    std::lock_guard<std::mutex> lk(owner_->mtx_);
    if (isDepth) {
      ++owner_->cbDepth_;
      const int w = ref.getWidth(), h = ref.getHeight();
      owner_->depthBuf_.resize(static_cast<size_t>(w) * h);
      std::memcpy(owner_->depthBuf_.data(), ref.getData(),
                  owner_->depthBuf_.size() * sizeof(uint16_t));
      owner_->dw_ = w; owner_->dh_ = h;
      owner_->dts_ = ref.getTimestamp() / 1e6;  // 微秒 -> 秒
      owner_->newDepth_ = true;
    } else {  // color
      ++owner_->cbColor_;
      const int w = ref.getWidth(), h = ref.getHeight();
      const int bytes = ref.getDataSize();
      owner_->lastColorBytes_ = bytes;
      owner_->lastColorW_ = w; owner_->lastColorH_ = h;
      if (w <= 0 || h <= 0) { ++owner_->cbColorBad_; return; }
      const uint8_t* src = static_cast<const uint8_t*>(ref.getData());
      if (bytes == w * h * 3) {  // RGB888 直存
        owner_->colorBuf_.assign(src, src + bytes);
      } else if (bytes == w * h * 2) {  // YUYV → RGB
        owner_->colorBuf_.resize(static_cast<size_t>(w) * h * 3);
        for (int i = 0; i < w * h / 2; ++i) {
          const int y0 = src[i * 4], u = src[i * 4 + 1], y1 = src[i * 4 + 2], v = src[i * 4 + 3];
          const int c0 = y0 - 16, c1 = y1 - 16, cu = u - 128, cv = v - 128;
          auto conv = [&](int yy, int o) {
            int r = (298 * yy + 409 * cv + 128) >> 8;
            int g = (298 * yy - 100 * cu - 208 * cv + 128) >> 8;
            int b = (298 * yy + 516 * cu + 128) >> 8;
            uint8_t* d = owner_->colorBuf_.data() + static_cast<size_t>(o) * 3;
            d[0] = static_cast<uint8_t>(r < 0 ? 0 : (r > 255 ? 255 : r));
            d[1] = static_cast<uint8_t>(g < 0 ? 0 : (g > 255 ? 255 : g));
            d[2] = static_cast<uint8_t>(b < 0 ? 0 : (b > 255 ? 255 : b));
          };
          conv(c0, i * 2);
          conv(c1, i * 2 + 1);
        }
      } else {  // 其他格式（JPEG/MJPEG）一期不接
        ++owner_->cbColorBad_;
        return;
      }
      owner_->cw_ = w; owner_->ch_ = h;
      owner_->colorFresh_ = true;
    }
  }

 private:
  OpenNI2Source* owner_;
};

bool OpenNI2Source::pickDepthMode(const openni::SensorInfo* info, openni::VideoMode* out) {
  if (!info) return false;
  const auto& modes = info->getSupportedVideoModes();
  int best = 1 << 30;
  for (int i = 0; i < modes.getSize(); ++i) {
    if (modes[i].getPixelFormat() != openni::PIXEL_FORMAT_DEPTH_1_MM) continue;
    int c = modeCost(modes[i], 640, 480, 30);
    if (c < best) { *out = modes[i]; best = c; }
  }
  return best < (1 << 30);
}

bool OpenNI2Source::pickColorMode(const openni::SensorInfo* info, openni::VideoMode* out) {
  if (!info) return false;
  const auto& modes = info->getSupportedVideoModes();
  int bestRgb = 1 << 12, bestYuv = 1 << 12;
  openni::VideoMode mRgb, mYuv;
  for (int i = 0; i < modes.getSize(); ++i) {
    const int c = modeCost(modes[i], 640, 480, 30);
    if (modes[i].getPixelFormat() == openni::PIXEL_FORMAT_RGB888 && c < bestRgb) {
      bestRgb = c; mRgb = modes[i];
    } else if (modes[i].getPixelFormat() == openni::PIXEL_FORMAT_YUYV && c < bestYuv) {
      bestYuv = c; mYuv = modes[i];
    }
  }
  if (bestRgb < (1 << 12)) { colorFmt_ = openni::PIXEL_FORMAT_RGB888; *out = mRgb; return true; }
  if (bestYuv < (1 << 12)) { colorFmt_ = openni::PIXEL_FORMAT_YUYV; *out = mYuv; return true; }
  return false;
}

bool OpenNI2Source::open(std::string* err) {
  if (!g_openni_inited) {
    if (openni::OpenNI::initialize() != openni::STATUS_OK) {
      *err = std::string("OpenNI::initialize 失败: ") + openni::OpenNI::getExtendedError();
      return false;
    }
    g_openni_inited = true;
  }
  openni::Array<openni::DeviceInfo> list;
  openni::OpenNI::enumerateDevices(&list);
  if (list.getSize() == 0) {
    *err = "未发现 OpenNI2 设备：先装驱动（PCL 3rdParty/OpenNI2/OpenNI-Windows-x64-2.2.msi）";
    return false;
  }

  // 逐台尝试，以深度流能否创建为准（此版本 DeviceInfo 无 isSensorCapable）；
  // uri_ 非空时只打开选中的那台
  bool openedDev = false;
  for (int i = 0; i < list.getSize(); ++i) {
    if (!uri_.empty() && uri_ != list[i].getUri()) continue;
    if (dev_.open(list[i].getUri()) != openni::STATUS_OK) continue;
    if (depth_.create(dev_, openni::SENSOR_DEPTH) == openni::STATUS_OK) { openedDev = true; break; }
    dev_.close();
  }
  if (!openedDev) {
    *err = uri_.empty()
        ? std::string("深度流创建失败: ") + openni::OpenNI::getExtendedError()
        : "所选 OpenNI2 设备不可用（已拔出或被占用），请重新设备检测";
    return false;
  }

  openni::VideoMode dm;
  if (!pickDepthMode(dev_.getSensorInfo(openni::SENSOR_DEPTH), &dm)) {
    *err = "无 DEPTH_1_MM 模式（把枚举结果发我，加适配分支）"; close(); return false;
  }
  depth_.setVideoMode(dm);

  // R-1 标定（在不早于 setVideoMode、不晚于 start 的时机尝试）：
  // ① orbbec 扩展属性 CAM_PARAMS ② FOV 反算近似内参（cx,cy 取中心）③ 占位值
  OBCameraParams cp;
  int ds = sizeof(cp);
  memset(&cp, 0, ds);
  const openni::Status rcCp =
      dev_.getProperty(openni::OBEXTENSION_ID_CAM_PARAMS, (uint8_t*)&cp, &ds);
  if (rcCp == openni::STATUS_OK && cp.l_intr_p[0] > 1.0f) {
    calibValid_ = true;
    depthK_ = {cp.l_intr_p[0], cp.l_intr_p[1], cp.l_intr_p[2], cp.l_intr_p[3]};
    if (cp.r_intr_p[0] > 1.0f)
      colorK_ = {cp.r_intr_p[0], cp.r_intr_p[1], cp.r_intr_p[2], cp.r_intr_p[3]};
    const float* q = cp.r2l_r;  // color(right)->depth(left)，取逆得 depth->color
    d2c_.R = {q[0], q[3], q[6], q[1], q[4], q[7], q[2], q[5], q[8]};
    const float* t = cp.r2l_t;
    d2c_.t = {-(q[0] * t[0] + q[3] * t[1] + q[6] * t[2]),
              -(q[1] * t[0] + q[4] * t[1] + q[7] * t[2]),
              -(q[2] * t[0] + q[5] * t[1] + q[8] * t[2])};
    printf("CALIB src=CAM_PARAMS depth fx=%.1f fy=%.1f cx=%.1f cy=%.1f | color fx=%.1f\n",
           depthK_.fx, depthK_.fy, depthK_.cx, depthK_.cy, colorK_.fx);
  } else {
    float hfov = 0, vfov = 0;
    const openni::Status rcH =
        depth_.getProperty<float>(openni::STREAM_PROPERTY_HORIZONTAL_FOV, &hfov);
    const openni::Status rcV =
        depth_.getProperty<float>(openni::STREAM_PROPERTY_VERTICAL_FOV, &vfov);
    if (rcH == openni::STATUS_OK && rcV == openni::STATUS_OK && hfov > 0.1f && vfov > 0.1f) {
      depthK_.fx = (dm.getResolutionX() / 2.0) / std::tan(hfov * 0.5);
      depthK_.fy = (dm.getResolutionY() / 2.0) / std::tan(vfov * 0.5);
      depthK_.cx = dm.getResolutionX() / 2.0;
      depthK_.cy = dm.getResolutionY() / 2.0;
      colorK_ = depthK_;  // 近似：彩色内参暂同深度（无标定，彩色点云对齐会偏）
      calibValid_ = true;
      printf("CALIB src=FOV-approx hfov=%.1fdeg vfov=%.1fdeg -> fx=%.1f fy=%.1f\n",
             hfov * 57.2958f, vfov * 57.2958f, depthK_.fx, depthK_.fy);
    } else {
      calibValid_ = false;
      printf("CALIB src=placeholder (CAM_PARAMS rc=%d, FOV rc=%d/%d) err=%s\n",
             (int)rcCp, (int)rcH, (int)rcV, openni::OpenNI::getExtendedError());
    }
  }

  if (!sinkDepth_) sinkDepth_ = new FrameSink(this);
  depth_.addNewFrameListener(sinkDepth_);
  if (depth_.start() != openni::STATUS_OK) {
    *err = std::string("深度流启动失败: ") + openni::OpenNI::getExtendedError(); close(); return false;
  }

  if (color_.create(dev_, openni::SENSOR_COLOR) == openni::STATUS_OK) {
    // 一代 Astra 走 USB2：深度+彩色并发时高带宽模式会"start 成功但零回调"。
    // 策略：候选格式逐个试，每个 start 后实测 1.2s 回调计数。
    struct Cand { int fmt, w, h; const char* tag; };
    const Cand cands[] = {
      {openni::PIXEL_FORMAT_YUYV, 640, 480, "YUYV640"},
      {openni::PIXEL_FORMAT_RGB888, 320, 240, "RGB320"},
      {openni::PIXEL_FORMAT_YUYV, 320, 240, "YUV320"},
      {openni::PIXEL_FORMAT_RGB888, 640, 480, "RGB640"},
    };
    const openni::SensorInfo* ci = dev_.getSensorInfo(openni::SENSOR_COLOR);
    if (!sinkColor_) sinkColor_ = new FrameSink(this);
    for (const Cand& cd : cands) {
      bool found = false;
      openni::VideoMode cm;
      if (ci) {
        const auto& cms = ci->getSupportedVideoModes();
        int bestFpsDiff = 1000;
        for (int i = 0; i < cms.getSize(); ++i) {
          if (cms[i].getPixelFormat() != cd.fmt) continue;
          if (cms[i].getResolutionX() != cd.w || cms[i].getResolutionY() != cd.h) continue;
          const int diff = std::abs(cms[i].getFps() - 30);
          if (diff < bestFpsDiff) { bestFpsDiff = diff; cm = cms[i]; found = true; }
        }
      }
      if (!found) { printf("COLOR probe skip %s (no mode)\n", cd.tag); continue; }
      color_.setVideoMode(cm);
      color_.addNewFrameListener(sinkColor_);
      if (color_.start() != openni::STATUS_OK) {
        printf("COLOR probe %s start fail: %s\n", cd.tag, openni::OpenNI::getExtendedError());
        color_.removeNewFrameListener(sinkColor_);
        continue;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(1200));
      int cb = 0;
      {
        std::lock_guard<std::mutex> lk(mtx_);
        cb = cbColor_;
      }
      if (cb > 0) {
        color_ok_ = true;
        colorFmt_ = cd.fmt;
        printf("COLOR probe OK %s (bytes/cb=%d)\n", cd.tag, lastColorBytes_);
        break;
      }
      printf("COLOR probe %s no callback, next candidate\n", cd.tag);
      color_.stop();
      color_.removeNewFrameListener(sinkColor_);
    }
    if (!color_ok_) color_.destroy();
  } else {
    printf("COLOR create fail: %s\n", openni::OpenNI::getExtendedError());
  }
  opened_ = true;
  return true;
}

void OpenNI2Source::close() {
  if (sinkDepth_ && depth_.isValid()) depth_.removeNewFrameListener(sinkDepth_);
  if (sinkColor_ && color_.isValid()) color_.removeNewFrameListener(sinkColor_);
  if (depth_.isValid()) { depth_.stop(); depth_.destroy(); }
  if (color_ok_ && color_.isValid()) { color_.stop(); color_.destroy(); }
  if (opened_) {
    printf("LISTENER cbDepth=%d cbColor=%d colorBad=%d null=%d lastColor=%dx%d bytes=%d\n",
           cbDepth_, cbColor_, cbColorBad_, cbNull_, lastColorW_, lastColorH_, lastColorBytes_);
  }
  delete sinkDepth_; sinkDepth_ = nullptr;
  delete sinkColor_; sinkColor_ = nullptr;
  dev_.close();
  opened_ = false;
  color_ok_ = false;
  std::lock_guard<std::mutex> lk(mtx_);
  newDepth_ = false;
  colorFresh_ = false;
}

OpenNI2Source::~OpenNI2Source() { close(); }

bool OpenNI2Source::next(Frame* out, int /*timeoutMs*/) {
  if (!opened_) return false;
  std::lock_guard<std::mutex> lk(mtx_);
  if (!newDepth_) return false;
  newDepth_ = false;
  out->width = dw_;
  out->height = dh_;
  out->depth_mm = depthBuf_;
  out->timestamp_s = dts_;
  out->depthK = depthK_;
  out->colorK = colorK_;
  out->depthToColor = d2c_;
  if (color_ok_ && colorFresh_ && cw_ > 0) {
    out->rgb = colorBuf_;
    out->rgbWidth = cw_;
    out->rgbHeight = ch_;
  } else {
    out->rgb.clear();
    out->rgbWidth = out->rgbHeight = 0;
  }
  return true;
}

}  // namespace rgbd
