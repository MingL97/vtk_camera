#pragma once
#include <QVTKOpenGLNativeWidget.h>
#include <vtkActor.h>
#include <vtkAxesActor.h>
#include <vtkCellArray.h>
#include <vtkDataSetMapper.h>
#include <vtkFloatArray.h>
#include <vtkNew.h>
#include <vtkOrientationMarkerWidget.h>
#include <vtkPoints.h>
#include <vtkPolyData.h>
#include <vtkPolyDataNormals.h>
#include <vtkRenderer.h>
#include <vtkUnsignedCharArray.h>
#include <vtkVertexGlyphFilter.h>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include "proc/MeshBuilder.h"

namespace rgbd {

// 表面模式
enum SurfaceMode { MODE_CLOUD = 0, MODE_MESH = 1, MODE_BOTH = 2 };

// 点云渲染：points → vtkVertexGlyphFilter → mapper（手工 SetCells 已证有毒，见 docs）。
// 网格层：MeshData → InsertNextCell(3,ids)（repro mode8 验证过的安全路径）→ 法线 → mapper。
class ViewerWidget : public QVTKOpenGLNativeWidget {
 public:
  explicit ViewerWidget(QWidget* parent = nullptr);
  void setCloud(const pcl::PointCloud<pcl::PointXYZRGB>::ConstPtr& cloud);
  void setMesh(const MeshData& mesh);
  void setSurfaceMode(int mode);
  void setAxesVisible(bool on);
  void setDark(bool on);
  void resetView();

 private:
  // 点云层
  vtkNew<vtkRenderer> renderer_;
  vtkNew<vtkPolyData> polyData_;
  vtkNew<vtkPoints> points_;
  vtkNew<vtkFloatArray> positions_;
  vtkNew<vtkUnsignedCharArray> colors_;
  vtkNew<vtkVertexGlyphFilter> glyph_;
  vtkNew<vtkDataSetMapper> mapper_;
  vtkNew<vtkActor> actor_;
  // 网格层
  vtkNew<vtkPolyData> meshPoly_;
  vtkNew<vtkPoints> meshPoints_;
  vtkNew<vtkFloatArray> meshPos_;
  vtkNew<vtkUnsignedCharArray> meshCol_;
  vtkNew<vtkCellArray> meshPolys_;
  vtkNew<vtkPolyDataNormals> meshNormals_;
  vtkNew<vtkDataSetMapper> meshMapper_;
  vtkNew<vtkActor> meshActor_;
  // 左下角方向罗盘（X红/Y绿/Z蓝，跟随相机视角旋转、位置固定）
  vtkNew<vtkAxesActor> axes_;
  vtkNew<vtkOrientationMarkerWidget> axesWidget_;

  bool first_ = true;
  int settled_ = 0;  // 前若干帧数据不稳，第 10 帧才定型初始取景
  float lastBnd_[6] = {0, 0, 0, 0, 0, 0};
  int mode_ = MODE_MESH;
  bool dark_ = false;
};

}  // namespace rgbd
