#include "ui/ViewerWidget.h"

#include <vtkCamera.h>
#include <vtkInteractorStyleTrackballCamera.h>
#include <vtkPointData.h>
#include <vtkProperty.h>
#include <vtkRenderWindow.h>

#include <QtGlobal>

#include <algorithm>
#include <cmath>
#include <vector>

#include "core/Log.h"



namespace rgbd {
namespace {

// 抗离群包围盒：先采样求坐标中位数，只让"离中位数 3m 内"的点参与取景；
// 远景飞点/垃圾像素不会再把手头场景挤成一坨（2026-12-10 用户反馈"数据好小"）
void robustBounds(const float* p, size_t n, double out[6]) {
  for (int i = 0; i < 3; ++i) { out[i * 2] = 1e30; out[i * 2 + 1] = -1e30; }
  if (!n) { for (int i = 0; i < 6; ++i) out[i] = 0; return; }
  std::vector<float> sx, sy, sz;
  const size_t stride = std::max<size_t>(1, n / 2000);
  for (size_t i = 0; i < n; i += stride) {
    sx.push_back(p[i * 3]); sy.push_back(p[i * 3 + 1]); sz.push_back(p[i * 3 + 2]);
  }
  auto med = [](std::vector<float>& v) {
    std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
    return v[v.size() / 2];
  };
  const float mx = med(sx), my = med(sy), mz = med(sz);
  for (size_t i = 0; i < n; ++i) {
    const double x = p[i * 3], y = p[i * 3 + 1], z = p[i * 3 + 2];
    if (std::fabs(x - mx) > 3.0 || std::fabs(y - my) > 3.0 || std::fabs(z - mz) > 3.0)
      continue;
    if (x < out[0]) out[0] = x; if (x > out[1]) out[1] = x;
    if (y < out[2]) out[2] = y; if (y > out[3]) out[3] = y;
    if (z < out[4]) out[4] = z; if (z > out[5]) out[5] = z;
  }
  if (out[1] < out[0]) {  // 全被离群判剔除：退化为普通盒
    for (int i = 0; i < 3; ++i) { out[i * 2] = 1e30; out[i * 2 + 1] = -1e30; }
    for (size_t i = 0; i < n; ++i)
      for (int k = 0; k < 3; ++k) {
        const double v = p[i * 3 + k];
        if (v < out[k * 2]) out[k * 2] = v;
        if (v > out[k * 2 + 1]) out[k * 2 + 1] = v;
      }
  }
}
}  // namespace

// 把相机放到"深度相机原位"：从 -Z 侧朝 +Z 看，view-up=(0,-1,0)（相机系 Y 向下）。
// VTK 默认相机从 +Z 往回看会上下颠倒+左右镜像——3D"反的"真因（2026-12-11 用户反馈）
namespace {
void placeLikeSourceCamera(vtkRenderer* r, const double bnd[6]) {
  const double ex = bnd[1] - bnd[0], ey = bnd[3] - bnd[2], ez = bnd[5] - bnd[4];
  const double diag = std::sqrt(ex * ex + ey * ey + ez * ez);
  const double cx = (bnd[0] + bnd[1]) * 0.5, cy = (bnd[2] + bnd[3]) * 0.5,
               cz = (bnd[4] + bnd[5]) * 0.5;
  vtkCamera* cam = r->GetActiveCamera();
  cam->SetPosition(cx, cy, cz - std::max(0.6, diag * 1.1));
  cam->SetFocalPoint(cx, cy, cz);
  cam->SetViewUp(0.0, -1.0, 0.0);
  cam->SetParallelProjection(0);
  r->ResetCameraClippingRange();
}
}  // namespace

ViewerWidget::ViewerWidget(QWidget* parent) : QVTKOpenGLNativeWidget(parent) {
  renderWindow()->AddRenderer(renderer_);
  renderer_->SetBackground(0.96, 0.96, 0.97);  // iOS 浅色，与 #F2F2F7 一致

  // ---- 点云层 ----
  positions_->SetNumberOfComponents(3);
  colors_->SetNumberOfComponents(3);
  colors_->SetName("colors");
  points_->SetData(positions_);
  polyData_->SetPoints(points_);
  polyData_->GetPointData()->SetScalars(colors_);
  glyph_->SetInputData(polyData_);
  mapper_->SetInputConnection(glyph_->GetOutputPort());
  mapper_->ScalarVisibilityOn();
  mapper_->SetScalarModeToUsePointFieldData();
  mapper_->SelectColorArray("colors");
  actor_->SetMapper(mapper_);
  actor_->GetProperty()->SetPointSize(3.0f);
  renderer_->AddActor(actor_);

  // ---- 网格层 ----
  meshPos_->SetNumberOfComponents(3);
  meshCol_->SetNumberOfComponents(3);
  meshCol_->SetName("colors");
  meshPoints_->SetData(meshPos_);
  meshPoly_->SetPoints(meshPoints_);
  meshPoly_->GetPointData()->SetScalars(meshCol_);
  meshNormals_->SetInputData(meshPoly_);
  meshNormals_->ComputePointNormalsOn();
  meshNormals_->ComputeCellNormalsOff();
  meshMapper_->SetInputConnection(meshNormals_->GetOutputPort());
  meshMapper_->ScalarVisibilityOn();
  meshMapper_->SetScalarModeToUsePointFieldData();
  meshMapper_->SelectColorArray("colors");
  meshActor_->SetMapper(meshMapper_);
  renderer_->AddActor(meshActor_);

  actor_->SetVisibility(mode_ == MODE_CLOUD || mode_ == MODE_BOTH);
  meshActor_->SetVisibility(mode_ == MODE_MESH || mode_ == MODE_BOTH);

  auto* istyle = vtkInteractorStyleTrackballCamera::New();
  interactor()->SetInteractorStyle(istyle);
  istyle->Delete();

  // 方向罗盘：X=红 Y=绿 Z=蓝（注意本相机系 Y 向下、Z 向前）
  axes_->SetTotalLength(0.12, 0.12, 0.12);
  axes_->SetConeRadius(0.12);
  axesWidget_->SetInteractor(interactor());
  axesWidget_->SetOrientationMarker(axes_);
  axesWidget_->SetViewport(0.0, 0.0, 0.22, 0.22);  // 左下角
  axesWidget_->SetEnabled(1);                        // 必须先 enable
  axesWidget_->InteractiveOff();                     // 再改交互（否则 VTK 报警告）
}

void ViewerWidget::setAxesVisible(bool on) {
  axesWidget_->SetEnabled(on ? 1 : 0);
  renderWindow()->Render();
}

void ViewerWidget::setDark(bool on) {
  dark_ = on;
  if (on) renderer_->SetBackground(0.105, 0.110, 0.125);
  else renderer_->SetBackground(0.96, 0.96, 0.97);
  renderWindow()->Render();
}

void ViewerWidget::setCloud(const pcl::PointCloud<pcl::PointXYZRGB>::ConstPtr& cloud) {
  if (mode_ == MODE_MESH) return;  // 纯网格模式不维护点云缓冲
  const size_t n = cloud ? cloud->size() : 0;

  positions_->SetNumberOfTuples(static_cast<vtkIdType>(n));
  colors_->SetNumberOfTuples(static_cast<vtkIdType>(n));
  if (n) {
    float* p = static_cast<float*>(positions_->GetVoidPointer(0));
    unsigned char* c = static_cast<unsigned char*>(colors_->GetVoidPointer(0));
    for (size_t i = 0; i < n; ++i) {
      const auto& pt = cloud->points[i];
      p[i * 3] = pt.x; p[i * 3 + 1] = pt.y; p[i * 3 + 2] = pt.z;
      c[i * 3] = pt.r; c[i * 3 + 1] = pt.g; c[i * 3 + 2] = pt.b;
    }
  }
  colors_->SetName("colors");
  positions_->Modified();
  colors_->Modified();
  points_->Modified();
  polyData_->Modified();

  if (n) {
    double rb[6];
    robustBounds(static_cast<const float*>(positions_->GetVoidPointer(0)), n, rb);
    for (int i = 0; i < 6; ++i) lastBnd_[i] = static_cast<float>(rb[i]);
    if (first_ && ++settled_ >= 10) {  // 数据稳定后（第10帧）定型初始取景
      placeLikeSourceCamera(renderer_, rb);  // 与 RGB 照片同构视角（非 VTK 默认朝向）
      first_ = false;
    }
  }
  // QVTKOpenGLNativeWidget 的 update() 不保证触发重绘（2026-12-11 用户反馈
  // "只有点击才刷新"）；AV 真因（数组悬空）已根治，直接 Render() 是安全正解
  renderWindow()->Render();
}

void ViewerWidget::setMesh(const MeshData& mesh) {
  if (mode_ == MODE_CLOUD) return;
  const size_t nv = mesh.xyz.size() / 3;
  const size_t nt = mesh.tris.size() / 3;

  meshPos_->SetNumberOfTuples(static_cast<vtkIdType>(nv));
  meshCol_->SetNumberOfTuples(static_cast<vtkIdType>(nv));
  if (nv) {
    float* p = static_cast<float*>(meshPos_->GetVoidPointer(0));
    unsigned char* c = static_cast<unsigned char*>(meshCol_->GetVoidPointer(0));
    std::copy(mesh.xyz.begin(), mesh.xyz.end(), p);
    std::copy(mesh.rgb.begin(), mesh.rgb.end(), c);
  }
  meshPolys_->Reset();
  vtkIdType tri[3];
  for (size_t t = 0; t < nt; ++t) {
    tri[0] = mesh.tris[t * 3];
    tri[1] = mesh.tris[t * 3 + 1];
    tri[2] = mesh.tris[t * 3 + 2];
    meshPolys_->InsertNextCell(3, tri);
  }

  meshCol_->SetName("colors");
  meshPos_->Modified();
  meshCol_->Modified();
  meshPoints_->Modified();
  meshPoly_->SetPolys(meshPolys_);
  meshPoly_->Modified();

  if (nv) {
    double rb[6];
    robustBounds(static_cast<const float*>(meshPos_->GetVoidPointer(0)), nv, rb);
    for (int i = 0; i < 6; ++i) lastBnd_[i] = static_cast<float>(rb[i]);
    if (first_ && ++settled_ >= 10) {
      placeLikeSourceCamera(renderer_, rb);
      first_ = false;
    }
  }
  renderWindow()->Render();
}

void ViewerWidget::setSurfaceMode(int mode) {
  if (mode == mode_) return;
  mode_ = mode;
  actor_->SetVisibility(mode_ == MODE_CLOUD || mode_ == MODE_BOTH);
  meshActor_->SetVisibility(mode_ == MODE_MESH || mode_ == MODE_BOTH);
  renderWindow()->Render();
}

void ViewerWidget::resetView() {
  double db[6] = {lastBnd_[0], lastBnd_[1], lastBnd_[2],
                  lastBnd_[3], lastBnd_[4], lastBnd_[5]};
  if (lastBnd_[1] > lastBnd_[0]) placeLikeSourceCamera(renderer_, db);
  renderWindow()->Render();
}

}  // namespace rgbd
