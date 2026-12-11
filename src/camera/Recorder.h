#pragma once
// 自记录格式 RGBDLAB1：帧 = [ts][w][h][rgb][depth][标定 20×f64]
// 标定信息必须与数据一起落盘，否则换相机后旧数据变砖。
#include <cstdio>
#include <string>
#include <vector>

#include "camera/ICameraSource.h"

namespace rgbd {

class Recorder {
 public:
  ~Recorder() { close(); }
  bool open(const std::string& path);
  bool write(const Frame& f);
  void close();

 private:
  FILE* fp_ = nullptr;
};

class ReplaySource : public ICameraSource {
 public:
  ~ReplaySource() override { close(); }
  bool open(std::string* err) override;
  void close() override;
  bool next(Frame* out, int timeoutMs) override;  // timeoutMs 在此仅作节拍用（sleep 假实时）
  std::string name() const override { return "Replay " + path_; }
  void setLoop(bool v) { loop_ = v; }
  void setPath(const std::string& p) { path_ = p; }

 private:
  bool readOne(FILE* fp, Frame* out);

  std::string path_;
  FILE* fp_ = nullptr;
  std::vector<long> offsets_;
  size_t idx_ = 0;
  double t0_ = 0.0;
  bool loop_ = true;
};

}  // namespace rgbd
