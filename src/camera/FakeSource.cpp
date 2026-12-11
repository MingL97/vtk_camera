#include "camera/FakeSource.h"

#include <cmath>

namespace rgbd {

bool FakeSource::open(std::string* err) { (void)err; seq_ = 0; return true; }

bool FakeSource::next(Frame* out, int /*timeoutMs*/) {
  constexpr int W = 640, H = 480;
  out->width = W;
  out->height = H;
  out->rgbWidth = out->rgbHeight = 0;
  out->rgb.clear();
  out->depth_mm.resize(static_cast<size_t>(W) * H);
  out->timestamp_s = seq_ / 30.0;
  out->depthK = {570.0, 570.0, 320.0, 240.0};
  const double ph = seq_ * 0.1;
  for (int y = 0; y < H; ++y) {
    for (int x = 0; x < W; ++x) {
      double z = 1200.0 + 500.0 * std::sin(x / 55.0 + ph) * std::cos(y / 70.0 - ph * 0.7);
      if ((x + y) % 97 == 0) z = 0;  // 人造空洞，考验补洞
      out->depth_mm[static_cast<size_t>(y) * W + x] =
          static_cast<uint16_t>(z < 0 ? 0 : z);
    }
  }
  ++seq_;
  return true;
}

}  // namespace rgbd
