// --dump：无人值守自采自检。打开 Astra 采集 N 秒 → 导出
// rgb.png / depth.png / cloud.ply / mesh.obj / mesh_render.png（VTK 离屏渲染）
// 供 agent 或人直接比对"可见光 vs 3D 数据"的真实差距。
#include <pcl/io/ply_io.h>

#include <vtkActor.h>
#include <vtkCamera.h>
#include <vtkCellArray.h>
#include <vtkDataSetMapper.h>
#include <vtkFloatArray.h>
#include <vtkImageData.h>
#include <vtkNew.h>
#include <vtkPNGWriter.h>
#include <vtkPointData.h>
#include <vtkPoints.h>
#include <vtkPolyData.h>
#include <vtkPolyDataNormals.h>
#include <vtkProperty.h>
#include <vtkRenderer.h>
#include <vtkRenderWindow.h>
#include <vtkUnsignedCharArray.h>
#include <vtkWindowToImageFilter.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <thread>

#include "camera/OpenNI2Source.h"
#include "proc/DepthViz.h"
#include "proc/MeshBuilder.h"
#include "proc/PointCloudBuilder.h"

namespace rgbd {
namespace {

bool saveImagePng(const std::vector<uint8_t>& rgb, int w, int h, const char* path) {
  vtkNew<vtkImageData> img;
  img->SetDimensions(w, h, 1);
  vtkNew<vtkUnsignedCharArray> px;
  px->SetNumberOfComponents(3);
  px->SetNumberOfTuples(static_cast<vtkIdType>(w) * h);
  // VTK 图像 y=0 在底部，PNG 行序在顶部：按行翻转写入（此前存出的 PNG 垂直镜像，
  // 导致误判"相机倒置"，2026-12-10 用户纠正）
  unsigned char* dst = static_cast<unsigned char*>(px->GetVoidPointer(0));
  for (int r = 0; r < h; ++r)
    std::memcpy(dst + static_cast<size_t>(h - 1 - r) * w * 3,
                rgb.data() + static_cast<size_t>(r) * w * 3,
                static_cast<size_t>(w) * 3);
  img->GetPointData()->SetScalars(px);
  vtkNew<vtkPNGWriter> wr;
  wr->SetFileName(path);
  wr->SetInputData(img);
  wr->Write();
  return true;
}

bool renderMeshPng(const MeshData& m, const char* path, int w, int h, bool frontView) {
  const size_t nv = m.xyz.size() / 3, nt = m.tris.size() / 3;
  if (!nv || !nt) return false;
  vtkNew<vtkFloatArray> pos;
  pos->SetNumberOfComponents(3);
  pos->SetNumberOfTuples(static_cast<vtkIdType>(nv));
  std::memcpy(pos->GetVoidPointer(0), m.xyz.data(), m.xyz.size() * sizeof(float));
  vtkNew<vtkUnsignedCharArray> col;
  col->SetNumberOfComponents(3);
  col->SetName("colors");
  col->SetNumberOfTuples(static_cast<vtkIdType>(nv));
  std::memcpy(col->GetVoidPointer(0), m.rgb.data(), m.rgb.size());
  vtkNew<vtkPoints> pts;
  pts->SetData(pos);
  vtkNew<vtkCellArray> polys;
  vtkIdType tri[3];
  for (size_t t = 0; t < nt; ++t) {
    tri[0] = m.tris[t * 3]; tri[1] = m.tris[t * 3 + 1]; tri[2] = m.tris[t * 3 + 2];
    polys->InsertNextCell(3, tri);
  }
  vtkNew<vtkPolyData> pd;
  pd->SetPoints(pts);
  pd->SetPolys(polys);
  pd->GetPointData()->SetScalars(col);
  vtkNew<vtkPolyDataNormals> normals;
  normals->SetInputData(pd);
  normals->ComputePointNormalsOn();
  normals->ComputeCellNormalsOff();
  vtkNew<vtkDataSetMapper> mapper;
  mapper->SetInputConnection(normals->GetOutputPort());
  mapper->ScalarVisibilityOn();
  mapper->SetScalarModeToUsePointFieldData();
  mapper->SelectColorArray("colors");
  vtkNew<vtkActor> actor;
  actor->SetMapper(mapper);
  vtkNew<vtkRenderer> ren;
  ren->AddActor(actor);
  ren->SetBackground(0.95, 0.95, 0.97);
  vtkNew<vtkRenderWindow> rw;
  rw->SetOffScreenRendering(1);
  rw->SetSize(w, h);
  rw->AddRenderer(ren);
  if (frontView) {
    // 从深度相机光心沿 +Z 看：与 rgb.png 像素级同构，直接对比彩色对位
    const double cy = (m.bounds[2] + m.bounds[3]) * 0.5;
    const double cx = (m.bounds[0] + m.bounds[1]) * 0.5;
    vtkCamera* cam = ren->GetActiveCamera();
    cam->SetParallelProjection(1);
    cam->SetPosition(cx, cy, 0.0);
    cam->SetFocalPoint(cx, cy, 1.0);
    cam->SetViewUp(0.0, -1.0, 0.0);
    cam->SetParallelScale((m.bounds[3] - m.bounds[2]) * 0.5 * 1.02 + 1e-6);
    cam->SetClippingRange(0.01, 20.0);
  } else {
    double rb[6];
    for (int i = 0; i < 6; ++i) rb[i] = m.bounds[i];
    ren->ResetCamera(rb);
    ren->GetActiveCamera()->Azimuth(25);
    ren->GetActiveCamera()->Elevation(15);
    ren->ResetCameraClippingRange();
  }
  rw->Render();
  rw->Render();
  vtkNew<vtkWindowToImageFilter> w2i;
  w2i->SetInput(rw);
  w2i->ReadFrontBufferOff();
  w2i->Update();
  vtkNew<vtkPNGWriter> wr;
  wr->SetFileName(path);
  wr->SetInputConnection(w2i->GetOutputPort());
  wr->Write();
  return true;
}
}  // namespace

int runDump(const char* outDir, double seconds) {
  std::filesystem::create_directories(outDir);
  OpenNI2Source src;
  std::string err;
  printf("DUMP: opening OpenNI2 ...\n");
  if (!src.open(&err)) { printf("DUMP open FAIL: %s\n", err.c_str()); return 2; }

  Frame best, last;
  bool haveBest = false;
  int cnt = 0, rgbCnt = 0;
  auto t0 = std::chrono::steady_clock::now();
  while (std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() < seconds) {
    Frame f;
    if (src.next(&f, 10)) {
      ++cnt;
      last = f;
      if (!f.rgb.empty()) { best = f; haveBest = true; ++rgbCnt; }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  src.close();
  if (!haveBest && cnt) best = last;
  if (!cnt) { printf("DUMP: no frames captured\n"); return 3; }
  printf("DUMP frames=%d rgb=%d size=%dx%d\n", cnt, rgbCnt, best.width, best.height);

  // 1) 可见光
  if (!best.rgb.empty()) {
    const std::string p = std::string(outDir) + "/rgb.png";
    saveImagePng(best.rgb, best.rgbWidth ? best.rgbWidth : best.width,
                 best.rgbHeight ? best.rgbHeight : best.height, p.c_str());
    printf("saved %s\n", p.c_str());
  }
  // 2) 深度伪彩 + 分物体着色（脚本 demo 同款）
  {
    std::vector<uint8_t> rgbv;
    colorizeDepth(best.depth_mm.data(), best.width, best.height, CM_REGION, &rgbv);
    const std::string prg = std::string(outDir) + "/depth_region.png";
    saveImagePng(rgbv, best.width, best.height, prg.c_str());
    printf("saved %s\n", prg.c_str());
  }
  {
    auto jet = [](double t, uint8_t out[3]) {
      out[0] = static_cast<uint8_t>(255 * std::min(1.0, std::max(0.0, 1.5 - std::fabs(4 * t - 3))));
      out[1] = static_cast<uint8_t>(255 * std::min(1.0, std::max(0.0, 1.5 - std::fabs(4 * t - 2))));
      out[2] = static_cast<uint8_t>(255 * std::min(1.0, std::max(0.0, 1.5 - std::fabs(4 * t - 1))));
    };
    std::vector<uint8_t> g(static_cast<size_t>(best.width) * best.height * 3);
    for (size_t i = 0; i < g.size() / 3; ++i) {
      const uint16_t d = best.depth_mm[i];
      uint8_t* o = g.data() + i * 3;
      if (!d) { o[0] = 220; o[1] = 30; o[2] = 220; continue; }  // 品红=无效
      if (d > 4000) { o[0] = o[1] = o[2] = 130; continue; }     // 灰=超量程
      double t = (d - 300) / 3700.0;
      jet(std::min(1.0, std::max(0.0, t)), o);                  // 蓝近红远
    }
    const std::string p = std::string(outDir) + "/depth.png";
    saveImagePng(g, best.width, best.height, p.c_str());
    printf("saved %s\n", p.c_str());
  }
  // 3) 点云 PLY（真实颜色优先）
  {
    BuildOptions opt;
    opt.voxel = 0.005;
    opt.colorByHeight = best.rgb.empty();
    auto cloud = buildCloud(best, opt);
    const std::string p = std::string(outDir) + "/cloud.ply";
    pcl::io::savePLYFileBinary(p, *cloud);
    printf("saved %s (%zu pts)\n", p.c_str(), cloud->size());
  }
  // 4) 网格 OBJ + 5) 离屏渲染 PNG
  {
    MeshOptions mo;
    mo.stride = 2;
    mo.jumpMm = 90;  // 45 对布料/噪声过严（一代Astra±3~6cm），90 保覆盖率
    MeshData m = buildMesh(best, mo);
    const std::string po = std::string(outDir) + "/mesh.obj";
    if (FILE* fp = fopen(po.c_str(), "w")) {
      fprintf(fp, "# rgbd_lab dump\n");
      for (size_t i = 0; i + 2 < m.xyz.size(); i += 3)
        fprintf(fp, "v %g %g %g\n", m.xyz[i], m.xyz[i + 1], m.xyz[i + 2]);
      for (size_t t = 0; t + 2 < m.tris.size(); t += 3)
        fprintf(fp, "f %d %d %d\n", m.tris[t] + 1, m.tris[t + 1] + 1, m.tris[t + 2] + 1);
      fclose(fp);
      printf("saved %s (%zu tris)\n", po.c_str(), m.tris.size() / 3);
    }
    const std::string pr = std::string(outDir) + "/mesh_render.png";
    if (renderMeshPng(m, pr.c_str(), 960, 640, false)) printf("saved %s\n", pr.c_str());
    const std::string pf = std::string(outDir) + "/mesh_front.png";
    if (renderMeshPng(m, pf.c_str(), 640, 480, true)) printf("saved %s\n", pf.c_str());
  }
  // 覆盖率统计（maxZ 内有效像素比）
  {
    size_t valid = 0;
    for (auto d : best.depth_mm)
      if (d && d <= 4000) ++valid;
    printf("COVERAGE valid=%zu/%zu (%.1f%%)\n", valid, best.depth_mm.size(),
           100.0 * valid / best.depth_mm.size());
  }
  // 6) 定量：彩色边缘 vs 深度边缘 的错位（互相关搜最佳平移）
  if (!best.rgb.empty() && best.rgbWidth == best.width && best.rgbHeight == best.height) {
    const int W = best.width, H = best.height;
    std::vector<float> eD(static_cast<size_t>(W) * H, 0.f), eC(static_cast<size_t>(W) * H, 0.f);
    for (int y = 1; y < H - 1; ++y) {
      for (int x = 1; x < W - 1; ++x) {
        const size_t i = static_cast<size_t>(y) * W + x;
        const uint16_t d = best.depth_mm[i];
        if (d) {
          const float gx = std::fabs(static_cast<int>(d) - best.depth_mm[i - 1]);
          const float gy = std::fabs(static_cast<int>(d) - best.depth_mm[i - W]);
          eD[i] = std::min(255.f, (gx + gy) / 4.f);
        }
        const uint8_t* p = best.rgb.data() + i * 3;
        const uint8_t* pl = p - 3;
        const uint8_t* pu = p - static_cast<size_t>(W) * 3;
        const float lum = p[0] + p[1] + p[2];
        const float cx = std::fabs(lum - (pl[0] + pl[1] + pl[2]));
        const float cy = std::fabs(lum - (pu[0] + pu[1] + pu[2]));
        eC[i] = std::min(255.f, (cx + cy) / 12.f);
      }
    }
    float tot = 0;
    for (auto v : eD) tot += v;
    int bestDx = 0, bestDy = 0;
    double bestScore = -1, zeroScore = 0;
    for (int dy = -40; dy <= 40; dy += 4)
      for (int dx = -40; dx <= 40; dx += 4) {
        double s = 0;
        for (int y = 44; y < H - 44; y += 2)
          for (int x = 44; x < W - 44; x += 2) {
            const size_t i = static_cast<size_t>(y) * W + x;
            const size_t j = static_cast<size_t>(y + dy) * W + (x + dx);
            s += std::min(eD[i], eC[j]);
          }
        if (dx == 0 && dy == 0) zeroScore = s;
        if (s > bestScore) { bestScore = s; bestDx = dx; bestDy = dy; }
      }
    printf("ALIGN depth-edge能量=%.0f 最佳平移=(%+d,%+d)px 相关=%.1f%% (零位移=%.1f%%)\n",
           tot, bestDx, bestDy, 100.0 * bestScore / (zeroScore + 1e-9), 100.0);
    printf("（平移=彩色头与深度头的物理基线视差；标定外参接入后应接近物体距离相关值）\n");
  }
  printf("DUMP DONE dir=%s\n", outDir);
  return 0;
}

}  // namespace rgbd
