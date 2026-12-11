#include "proc/PointCloudBuilder.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "ai/Segmenter.h"

namespace rgbd {
namespace {

// OpenCV 版图像域清洗（F-07 决议落地）：
// 中值 = cv::medianBlur(3, CV_16U)；补洞 = 有效像素均值回填（boxFilter 双除）
std::vector<uint16_t> cleanDepth(const std::vector<uint16_t>& src, int w, int h,
                                 bool median, bool fill) {
  cv::Mat cur(h, w, CV_16UC1, const_cast<uint16_t*>(src.data()));
  if (median) cv::medianBlur(cur, cur, 3);
  if (fill) {
    cv::Mat valid;
    cv::compare(cur, 0, valid, cv::CMP_GT);  // 8U 掩码
    cv::Mat f32, vf;
    cur.convertTo(f32, CV_32F);
    valid.convertTo(vf, CV_32F);
    cv::Mat num, den;
    cv::multiply(f32, vf, num);
    cv::boxFilter(num, num, CV_32F, {5, 5});
    cv::boxFilter(vf, den, CV_32F, {5, 5});
    cv::Mat hole = (den >= 0.35) & (cur == 0);  // 5x5 内有效占比≈40%+ 的小洞
    cv::Mat avg32, avg16;
    cv::divide(num, den + 1e-6, avg32);
    avg32.convertTo(avg16, CV_16UC1);
    avg16.copyTo(cur, hole);
  }
  return std::vector<uint16_t>(cur.begin<uint16_t>(), cur.end<uint16_t>());
}

// 高度 [0.2, 4.0] 米 -> 蓝(远)到红(近) 渐变，直观看出深度
void heightColor(double z, uint8_t* rgb) {
  double t = std::clamp((z - 0.2) / 3.8, 0.0, 1.0);
  double h = (1.0 - t) * 240.0;  // hue 度
  double c = 1.0, hh = h / 60.0, x = c * (1.0 - std::fabs(std::fmod(hh, 2.0) - 1.0));
  double r1, g1, b1;
  int s = static_cast<int>(hh);
  switch (s) {
    case 0: r1 = c; g1 = x; b1 = 0; break;
    case 1: r1 = x; g1 = c; b1 = 0; break;
    case 2: r1 = 0; g1 = c; b1 = x; break;
    case 3: r1 = 0; g1 = x; b1 = c; break;
    case 4: r1 = x; g1 = 0; b1 = c; break;
    default: r1 = c; g1 = 0; b1 = x; break;
  }
  rgb[0] = static_cast<uint8_t>(r1 * 255);
  rgb[1] = static_cast<uint8_t>(g1 * 255);
  rgb[2] = static_cast<uint8_t>(b1 * 255);
}

struct VoxelAcc {
  double sx = 0, sy = 0, sz = 0;
  uint32_t cr = 0, cg = 0, cb = 0, n = 0;
};

inline int64_t gkey(int a, int b, int c) {
  return (static_cast<int64_t>(a + 32768) << 34) ^
         (static_cast<int64_t>(b + 32768) << 17) ^
         static_cast<int64_t>(c + 32768);
}

}  // namespace

void cleanDepthOnly(const Frame& f, const BuildOptions& opt, std::vector<uint16_t>* out) {
  if (f.width <= 0 || f.height <= 0 ||
      f.depth_mm.size() != static_cast<size_t>(f.width) * f.height) return;
  *out = (opt.median3 || opt.holeFill)
             ? cleanDepth(f.depth_mm, f.width, f.height, opt.median3, opt.holeFill)
             : f.depth_mm;
}

pcl::PointCloud<pcl::PointXYZRGB>::Ptr buildCloud(
    const Frame& f, const BuildOptions& opt, std::vector<uint16_t>* cleanOut) {
  auto cloud = pcl::make_shared<pcl::PointCloud<pcl::PointXYZRGB>>();
  if (f.width <= 0 || f.height <= 0 || f.depth_mm.size() !=
      static_cast<size_t>(f.width) * f.height) return cloud;

  const std::vector<uint16_t> depth = (opt.median3 || opt.holeFill)
      ? cleanDepth(f.depth_mm, f.width, f.height, opt.median3, opt.holeFill)
      : f.depth_mm;
  if (cleanOut) *cleanOut = depth;

  const double fx = f.depthK.fx, fy = f.depthK.fy, cx = f.depthK.cx, cy = f.depthK.cy;
  std::unordered_map<int64_t, VoxelAcc> voxels;
  if (opt.voxel > 0) voxels.reserve(f.width * f.height / 8);

  const int skipMm = opt.edgeSkipMm > 0 ? opt.edgeSkipMm : 0;
  for (int y = 0; y < f.height; ++y) {
    for (int x = 0; x < f.width; ++x) {
      uint16_t d = depth[y * f.width + x];
      if (!d) continue;
      // 边缘毛刺剔除：结构光在物体内缩一圈错误深度，与邻域跳变即弃
      if (skipMm && x > 0 && y > 0 && x + 1 < f.width && y + 1 < f.height) {
        int jump = 0;
        const int dd = static_cast<int>(d);
        auto chk = [&](uint16_t nb) {
          if (!nb) return;
          const int diff = dd - static_cast<int>(nb);
          if (diff > jump) jump = diff; else if (-diff > jump) jump = -diff;
        };
        chk(depth[y * f.width + x - 1]);
        chk(depth[y * f.width + x + 1]);
        chk(depth[(y - 1) * f.width + x]);
        chk(depth[(y + 1) * f.width + x]);
        if (jump > skipMm) continue;
      }
      double z = d * 0.001;
      if (z < 0.15 || z > opt.maxZ) continue;
      double px = (x - cx) * z / fx;
      double py = (y - cy) * z / fy;
      uint8_t col[3] = {200, 200, 200};
      const int16_t sem = opt.classMap ? opt.classMap[y * f.width + x] : -1;
      if (sem >= 0) classPalette(sem, col);  // F-12：AI 类色优先
      else if (opt.colorByHeight) heightColor(z, col);
      else if (f.rgb.size() == static_cast<size_t>(f.width) * f.height * 3) {
        const int sx = std::min(f.width - 1, std::max(0, x + opt.rgbDx));
        const int sy = std::min(f.height - 1, std::max(0, y + opt.rgbDy));
        col[0] = f.rgb[(sy * f.width + sx) * 3];
        col[1] = f.rgb[(sy * f.width + sx) * 3 + 1];
        col[2] = f.rgb[(sy * f.width + sx) * 3 + 2];
      }
      if (opt.voxel > 0) {
        int gx = static_cast<int>(std::floor(px / opt.voxel));
        int gy = static_cast<int>(std::floor(py / opt.voxel));
        int gz = static_cast<int>(std::floor(z / opt.voxel));
        VoxelAcc& a = voxels[gkey(gx, gy, gz)];
        a.sx += px; a.sy += py; a.sz += z;
        a.cr += col[0]; a.cg += col[1]; a.cb += col[2]; ++a.n;
      } else {
        pcl::PointXYZRGB p;
        p.x = static_cast<float>(px); p.y = static_cast<float>(py); p.z = static_cast<float>(z);
        p.r = col[0]; p.g = col[1]; p.b = col[2];
        cloud->points.push_back(p);
      }
    }
  }
  cloud->width = static_cast<uint32_t>(cloud->points.size());
  cloud->height = 1;
  if (opt.voxel > 0) {
    cloud->reserve(voxels.size());
    for (auto& kv : voxels) {
      VoxelAcc& a = kv.second;
      pcl::PointXYZRGB p;
      p.x = static_cast<float>(a.sx / a.n); p.y = static_cast<float>(a.sy / a.n);
      p.z = static_cast<float>(a.sz / a.n);
      p.r = static_cast<uint8_t>(a.cr / a.n); p.g = static_cast<uint8_t>(a.cg / a.n);
      p.b = static_cast<uint8_t>(a.cb / a.n);
      cloud->points.push_back(p);
    }
    cloud->width = static_cast<uint32_t>(cloud->points.size());
  }
  return cloud;
}

}  // namespace rgbd
