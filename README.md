# RGBD Lab

基于 Astra 深度相机的 RGB-D 三维感知工作台：采集 → 预处理 → 三维重建 → AI 语义分析，Qt + C++，Windows/Linux。

## 工作流程（文档先行）

| 阶段 | 文档 | 状态 |
|---|---|---|
| 1. 功能定义 | [docs/01_功能需求.md](docs/01_功能需求.md) | ✅ v1.3 定稿 |
| 2. 架构设计 | [docs/02_架构设计.md](docs/02_架构设计.md) | ✅ v0.2 定稿（Q1~Q3 批准） |
| 3. UI 设计 | [docs/03_UI设计.md](docs/03_UI设计.md) | ✅ v0.7（随迭代滚动更新） |
| 4. M1 验收 | [docs/04_M1验收报告.md](docs/04_M1验收报告.md) | ✅ **M1 已关账（2026-12-11）** |
| 5. M2 计划 | [docs/05_M2计划.md](docs/05_M2计划.md) | 🔄 进行中（M2-0 录制压缩起步） |
| 决策记录 | docs/adr/（重要决定一条一个文件） | 持续 |

## 构建命令（已验证，D0 通过 2026-12-09）

```
cmake -S . -B build -A x64 -DCMAKE_TOOLCHAIN_FILE=toolchain/noop.cmake
cmake --build build --config Release
.\run_dev.ps1
```

三个已排掉的坑（重装/迁移环境时会再遇到）：
1. **必须绕开 vcpkg 全局工具链**（noop.cmake）：否则 find_package(Boost) 被 vcpkg 的 1.86 劫持，PCL 找不到配套 Boost
2. **D:\VTK 需给缺失的 vtkWrapPython-9.1.exe 补空桩**（targets 文件引用但安装时没带；仅存在性检查）
3. **不要链接 `${VTK_LIBRARIES}`**：PCLConfig 会覆写该变量（不含 GUISupportQt），必须用显式 `VTK::模块名`
4. **QVTK 渲染入口（2026-12-11 翻案）**：当初疑似"Render() 双入口竞争"的 AV，真因是数组悬空（见第 5 条）。
   改用 update() 反而引入功能回归——QVTKOpenGLNativeWidget 的 update() 不可靠触发 paintGL，画面只在鼠标事件时刷新。
   正解 = 数组修好后直接 `renderWindow()->Render()`（回归：openni 15s 浸泡含 dock 拖拽零崩溃）
5. **VTK 数组生命周期**：向 `vtkPoints/vtkPolyData` 喂数据只允许"成员数组 + 原地填充(SetNumberOfTuples+GetVoidPointer) + Modified()"；
   `SetArray(外部指针)` / 每帧 `SetData(换数组)` 在 9.1 上会让 glyph/mapper 的浅引用悬空（dock 拖出浮动即触发同款 AV，
   冒烟已含 setFloating 动作回归）
6. **设备 open 必须离 UI 线程**：部分 UVC 模组（如 IR 摄像头）的 MF ActivateObject/SetCurrentMediaType 可长时间阻塞，
   同步 open 会冻结整个窗口（2026-12-10 实测）。现在 start() 后台线程 open + 150ms 轮询 + 6s 提示，
   UVC 打开各步骤打印 `UVC open: step=...` 到日志，卡在哪一步一眼可见
7. **日志**：GUI 自动写 `build/Release/logs/app_*.log`（START/STOP/RUN fps/崩溃异常码+模块）；
   `VC_TRACE=1` 渲染逐步 trace；冒烟：`--test-gui-fake/-openni/-uvc [秒]`、`--dump [秒] [目录]`、`--test-ort [模型]`
8. **启动必须走 run_dev.ps1**：系统 PATH 存在 Anaconda 的 Qt/VC 运行时，裸启动会加载错版本 DLL 报
   0xC0000139(entrypoint not found)——排查启动崩溃先查 PATH 再查代码；发布用 windeployqt+整包根治
9. **Windows 导入库三分法**：SHARED IMPORTED 的 IMPORTED_LOCATION=dll、IMPORTED_IMPLIB=lib（放反报 NOTFOUND.obj）；
   vcpkg 树混用只点名拷 opencv_core4/imgproc4、onnxruntime+providers_shared，禁整目录拷贝防同名 DLL 冲突
10. **相机系坐标（X右/Y下/Z前）直接进 VTK 会"上下颠倒+左右镜像"**：VTK 默认相机从 +Z 往回看。
    正解是初始取景把相机摆回源位置（position=中心-d*Z，focal=中心，ViewUp=(0,-1,0)），与 RGB 照片同构视角；
    别去翻数据坐标——点云/网格文件导出要保持相机系约定一致（placeLikeSourceCamera）

## 现有代码说明

`src/` 与 `CMakeLists.txt` 是环境探测期间预写的**工程验证 spike**（采集→点云→渲染→录放链路），
未经编译验证。**功能范围讨论定稿前不动它**，定稿后按架构设计决定保留、改造或删除。

## 本机环境事实（2026-12-09 探测）

| 组件 | 路径 / 说明 |
|---|---|
| 编译器 | VS2022 Community 17.14（MSVC x64），CMake 3.31，Ninja，vcpkg(C:\src\vcpkg) |
| Qt | **5.15.2 msvc2019_64** @ `D:\software\QT5.15.2\5.15.2\msvc2019_64`（另有 6.8.3，暂不用：VTK9.1 的 Qt 集成按 Qt5 编译；环境变量 QTDIR 指向旧 5.14.2，忽略） |
| PCL | 1.12.1 AllInOne @ `D:\software\PCL 1.12.1`（3rdParty 含 Boost/Eigen/FLANN/Qhull/VTK9.1/**OpenNI2 2.2 x64**） |
| VTK | 9.1 @ `D:\VTK`（含 vtkGUISupportQt / vtkRenderingQt；注：targets 引用了缺失的 vtkWrapPython exe，配置前需补桩） |
| 相机 | 奥比中光 Astra 系列（子型号待确认），走 OpenNI2；驱动 msi 在 PCL 3rdParty 内 |
| GPU | 未检测到 NVIDIA（待确认），推理候选 ONNX Runtime CPU/DirectML |

## 阶段路线（草案，以功能文档为准）

1. 采集与实时可视化 + 录制回放
2. TSDF 三维重建
3. AI 语义理解（分割反投影）
4. 远期：SLAM / 3DGS / 机载集成
