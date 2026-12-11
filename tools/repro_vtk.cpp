// 独立最小复现：离线 vtkRenderWindow + 5万点@30fps×4s，参数化切换渲染方案定位 AV
// 用法: repro_vtk <mode> ，mode:
//   1 = points+glyph+dataSetMapper+SetScalars(colors)  (当前 app 组合)
//   2 = 同上，但 colors 作为 AddArray + SelectColorArray
//   3 = points + 手工 verts(nc=1) + dataSetMapper，无 glyph
//   4 = points 无 cells + vtkDataSetMapper（顶点可见性路线）
#include <vtkNew.h>
#include <vtkPointData.h>
#include <vtkProperty.h>
#include <vtkPoints.h>
#include <vtkFloatArray.h>
#include <vtkUnsignedCharArray.h>
#include <vtkPolyData.h>
#include <vtkCellArray.h>
#include <vtkDataSetMapper.h>
#include <vtkVertexGlyphFilter.h>
#include <vtkActor.h>
#include <vtkRenderer.h>
#include <vtkRenderWindow.h>
#include <vtkRenderWindowInteractor.h>
#include <vtkInformation.h>
#include <vtkPolyDataNormals.h>
#include <vtkTriangle.h>
#include <vector>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <thread>

static void fillArrays(vtkFloatArray* pos, vtkUnsignedCharArray* col, int n, double ph) {
  pos->SetNumberOfComponents(3);
  pos->SetNumberOfTuples(n);
  col->SetNumberOfComponents(3);
  col->SetNumberOfTuples(n);
  float* p = static_cast<float*>(pos->GetVoidPointer(0));
  unsigned char* c = static_cast<unsigned char*>(col->GetVoidPointer(0));
  for (int i = 0; i < n; ++i) {
    double t = i * 0.0001 + ph;
    p[i * 3] = static_cast<float>(std::sin(t) * 2.0);
    p[i * 3 + 1] = static_cast<float>(std::cos(t * 1.3) * 2.0);
    p[i * 3 + 2] = static_cast<float>((i % 512) / 128.0 + std::sin(ph));
    c[i * 3] = static_cast<unsigned char>(i & 0xFF);
    c[i * 3 + 1] = static_cast<unsigned char>((i >> 3) & 0xFF);
    c[i * 3 + 2] = static_cast<unsigned char>((i >> 6) & 0xFF);
  }
  pos->Modified();
  col->Modified();
}

int main(int argc, char** argv) {
  const int mode = argc > 1 ? std::atoi(argv[1]) : 1;
  const int n = (mode == 8) ? 320 * 320 : 50000;
  printf("repro mode=%d n=%d\n", mode, n);

  vtkNew<vtkPoints> points;
  vtkNew<vtkFloatArray> pos;
  vtkNew<vtkUnsignedCharArray> col;
  col->SetName("colors");
  vtkNew<vtkCellArray> verts;
  vtkNew<vtkIdTypeArray> conn;
  vtkNew<vtkPolyData> pd;

  vtkNew<vtkVertexGlyphFilter> glyph;
  vtkNew<vtkDataSetMapper> mapper;
  vtkNew<vtkActor> actor;
  vtkNew<vtkRenderer> ren;
  vtkNew<vtkRenderWindow> rw;

  rw->SetOffScreenRendering(1);
  rw->AddRenderer(ren);
  ren->SetBackground(0.9, 0.9, 0.95);

  switch (mode) {
    case 1:
      pd->SetPoints(points);
      pd->GetPointData()->SetScalars(col);
      glyph->SetInputData(pd);
      mapper->SetInputConnection(glyph->GetOutputPort());
      mapper->ScalarVisibilityOn();
      mapper->SetScalarModeToUsePointFieldData();
      mapper->SelectColorArray("colors");
      break;
    case 2:
      pd->SetPoints(points);
      pd->GetPointData()->AddArray(col);
      glyph->SetInputData(pd);
      mapper->SetInputConnection(glyph->GetOutputPort());
      mapper->ScalarVisibilityOn();
      mapper->SetScalarModeToUsePointFieldData();
      mapper->SelectColorArray("colors");
      break;
    case 3:
      conn->SetNumberOfValues(n);
      for (int i = 0; i < n; ++i) conn->SetValue(i, i);
      verts->SetCells(1, conn);
      pd->SetPoints(points);
      pd->SetVerts(verts);
      pd->GetPointData()->SetScalars(col);
      mapper->SetInputData(pd);
      mapper->ScalarVisibilityOn();
      break;
    default:  // 4
      pd->SetPoints(points);
      pd->GetPointData()->SetScalars(col);
      mapper->SetInputData(pd);
      mapper->ScalarVisibilityOn();
      actor->GetProperty()->SetPointSize(3);
      break;
  }

  // mode 8：三角网格走 InsertNextCell(3, ids) 老式 API + 法线滤波
  vtkNew<vtkPolyDataNormals> normals;
  if (mode == 8) {
    pd->SetPoints(points);
    pd->GetPointData()->SetScalars(col);
    verts->Reset();
    const int grid = 320;  // grid*grid 顶点 → ~2*grid^2 三角
    for (int gy = 0; gy + 1 < grid; ++gy)
      for (int gx = 0; gx + 1 < grid; ++gx) {
        const vtkIdType a = gy * grid + gx, b = a + 1, c = a + grid, d = c + 1;
        const vtkIdType t1[3] = {a, b, d}, t2[3] = {a, d, c};
        verts->InsertNextCell(3, t1);
        verts->InsertNextCell(3, t2);
      }
    pd->SetPolys(verts);
    normals->SetInputData(pd);
    normals->ComputePointNormalsOn();
    normals->ComputeCellNormalsOff();
    mapper->SetInputConnection(normals->GetOutputPort());
    mapper->ScalarVisibilityOn();
    mapper->SetScalarModeToUsePointFieldData();
    mapper->SelectColorArray("colors");
  }
  actor->SetMapper(mapper);
  ren->AddActor(actor);

  // mode>=5：像 app 那样每次换 interactor（屏幕渲染路径）
  vtkNew<vtkRenderWindowInteractor> it;
  if (mode >= 7) { rw->SetInteractor(it); it->Initialize(); }

  std::vector<float> xyz(static_cast<size_t>(n) * 3);
  std::vector<unsigned char> rgb(static_cast<size_t>(n) * 3);
  auto t0 = std::chrono::steady_clock::now();
  int frame = 0;
  while (true) {
    double el = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    if (el > 4.0) break;
    if (mode >= 5) {
      // app 精确模式：外部 vector 填充 → SetArray(save=1) → points->SetData
      for (int i = 0; i < n; ++i) {
        double t = i * 0.0001 + el;
        xyz[i * 3] = static_cast<float>(std::sin(t) * 2.0);
        xyz[i * 3 + 1] = static_cast<float>(std::cos(t * 1.3) * 2.0);
        xyz[i * 3 + 2] = static_cast<float>((i % 512) / 128.0 + std::sin(el));
        rgb[i * 3] = static_cast<unsigned char>(i & 0xFF);
        rgb[i * 3 + 1] = static_cast<unsigned char>((i >> 3) & 0xFF);
        rgb[i * 3 + 2] = static_cast<unsigned char>((i >> 6) & 0xFF);
      }
      pos->SetNumberOfComponents(3);
      pos->SetArray(xyz.data(), static_cast<vtkIdType>(n) * 3, 1);
      points->SetData(pos);
      col->SetNumberOfComponents(3);
      col->SetArray(rgb.data(), static_cast<vtkIdType>(n) * 3, 1);
      col->SetName("colors");
    } else {
      fillArrays(pos, col, n, el);
      points->SetData(pos);
      col->Modified();
    }
    points->Modified();
    pd->Modified();
    if (mode == 4 || mode == 6) {
      double db[6] = {-2, 2, -2, 2, -1, 6};
      ren->ResetCamera(db);
    }
    rw->Render();
    ++frame;
    std::this_thread::sleep_for(std::chrono::milliseconds(33));
    if ((frame & 0x1F) == 0) printf("frame %d ok\n", frame);
    fflush(stdout);
  }
  printf("REPRO DONE mode=%d frames=%d\n", mode, frame);
  return 0;
}
