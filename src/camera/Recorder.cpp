#include "camera/Recorder.h"

#include <cstring>
#include <thread>

namespace rgbd {
namespace {
const char kMagic[8] = {'R', 'G', 'B', 'D', 'L', 'A', 'B', '2'};  // v2: 帧含独立 rgb 尺寸

void putCalib(FILE* fp, const Frame& f) {
  const double v[20] = {f.depthK.fx, f.depthK.fy, f.depthK.cx, f.depthK.cy,
                        f.colorK.fx, f.colorK.fy, f.colorK.cx, f.colorK.cy,
                        f.depthToColor.R[0], f.depthToColor.R[1], f.depthToColor.R[2],
                        f.depthToColor.R[3], f.depthToColor.R[4], f.depthToColor.R[5],
                        f.depthToColor.R[6], f.depthToColor.R[7], f.depthToColor.R[8],
                        f.depthToColor.t[0], f.depthToColor.t[1], f.depthToColor.t[2]};
  fwrite(v, sizeof(double), 20, fp);
}
void getCalib(FILE* fp, Frame* f) {
  double v[20];
  fread(v, sizeof(double), 20, fp);
  f->depthK = {v[0], v[1], v[2], v[3]};
  f->colorK = {v[4], v[5], v[6], v[7]};
  for (int i = 0; i < 9; ++i) f->depthToColor.R[i] = v[8 + i];
  for (int i = 0; i < 3; ++i) f->depthToColor.t[i] = v[17 + i];
}
}  // namespace

// ---------------- Recorder ----------------
bool Recorder::open(const std::string& path) {
  close();
  fp_ = fopen(path.c_str(), "wb");
  if (!fp_) return false;
  fwrite(kMagic, 1, 8, fp_);
  return true;
}

bool Recorder::write(const Frame& f) {
  if (!fp_) return false;
  fwrite(&f.timestamp_s, sizeof(double), 1, fp_);
  const int32_t w = f.width, h = f.height;
  fwrite(&w, 4, 1, fp_);
  fwrite(&h, 4, 1, fp_);
  const int32_t rw = f.rgbWidth > 0 ? f.rgbWidth : w;
  const int32_t rh = f.rgbHeight > 0 ? f.rgbHeight : h;
  fwrite(&rw, 4, 1, fp_);
  fwrite(&rh, 4, 1, fp_);
  const uint32_t rgbLen = static_cast<uint32_t>(f.rgb.size());
  fwrite(&rgbLen, 4, 1, fp_);
  if (rgbLen) fwrite(f.rgb.data(), 1, rgbLen, fp_);
  const uint32_t depLen = static_cast<uint32_t>(f.depth_mm.size() * 2);
  fwrite(&depLen, 4, 1, fp_);
  if (depLen) fwrite(f.depth_mm.data(), 1, depLen, fp_);
  putCalib(fp_, f);
  return true;
}

void Recorder::close() {
  if (fp_) { fclose(fp_); fp_ = nullptr; }
}

// ---------------- ReplaySource ----------------
bool ReplaySource::open(std::string* err) {
  fp_ = fopen(path_.c_str(), "rb");
  if (!fp_) { *err = "打不开文件: " + path_; return false; }
  char magic[8];
  if (fread(magic, 1, 8, fp_) != 8 || memcmp(magic, kMagic, 8) != 0) {
    *err = "不是 RGBDLAB2 录制文件（v1 旧录像已不兼容，需重录）"; close(); return false;
  }
  // 预扫描帧偏移建索引
  offsets_.clear();
  for (;;) {
    long pos = ftell(fp_);
    double ts; int32_t w, h, rw, rh; uint32_t rl, dl;
    if (fread(&ts, 8, 1, fp_) != 1 || fread(&w, 4, 1, fp_) != 1 ||
        fread(&h, 4, 1, fp_) != 1 || fread(&rw, 4, 1, fp_) != 1 ||
        fread(&rh, 4, 1, fp_) != 1 || fread(&rl, 4, 1, fp_) != 1) break;
    fseek(fp_, rl, SEEK_CUR);
    if (fread(&dl, 4, 1, fp_) != 1) break;
    fseek(fp_, dl + 20 * sizeof(double), SEEK_CUR);
    offsets_.push_back(pos);
  }
  if (offsets_.empty()) { *err = "文件里没有帧"; close(); return false; }
  fseek(fp_, offsets_[0], SEEK_SET);
  idx_ = 0;
  return true;
}

void ReplaySource::close() {
  if (fp_) { fclose(fp_); fp_ = nullptr; }
  offsets_.clear();
  idx_ = 0;
}

bool ReplaySource::readOne(FILE* fp, Frame* out) {
  double ts; int32_t w, h, rw, rh; uint32_t rl, dl;
  if (fread(&ts, 8, 1, fp) != 1 || fread(&w, 4, 1, fp) != 1 ||
      fread(&h, 4, 1, fp) != 1 || fread(&rw, 4, 1, fp) != 1 ||
      fread(&rh, 4, 1, fp) != 1 || fread(&rl, 4, 1, fp) != 1) return false;
  out->width = w; out->height = h; out->timestamp_s = ts;
  out->rgbWidth = rw; out->rgbHeight = rh;
  out->rgb.resize(rl);
  if (rl && fread(out->rgb.data(), 1, rl, fp) != rl) return false;
  if (fread(&dl, 4, 1, fp) != 1) return false;
  out->depth_mm.resize(dl / 2);
  if (dl && fread(out->depth_mm.data(), 1, dl, fp) != dl) return false;
  getCalib(fp, out);
  return true;
}

bool ReplaySource::next(Frame* out, int timeoutMs) {
  if (!fp_ || idx_ >= offsets_.size()) {
    if (!loop_ || !fp_) return false;
    fseek(fp_, offsets_[0], SEEK_SET);
    idx_ = 0;
    t0_ = 0;
  }
  fseek(fp_, offsets_[idx_], SEEK_SET);
  if (!readOne(fp_, out)) return false;
  ++idx_;
  // 假实时节拍：按 ~30fps 重放
  (void)timeoutMs;
  std::this_thread::sleep_for(std::chrono::milliseconds(30));
  return true;
}

}  // namespace rgbd
