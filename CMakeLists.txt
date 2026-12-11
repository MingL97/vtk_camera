cmake_minimum_required(VERSION 3.20)
project(rgbd_lab LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# ---------------------------------------------------------------------------
# 依赖路径（本机默认值，可用 -D 覆盖）
# ---------------------------------------------------------------------------
set(QT5_DIR       "D:/software/QT5.15.2/5.15.2/msvc2019_64"  CACHE PATH "Qt5 msvc kit")
set(PCL_ROOT_DIR  "D:/software/PCL 1.12.1"                    CACHE PATH "PCL AllInOne root")
set(VTK_DIR       "D:/VTK/lib/cmake/vtk-9.1"                  CACHE PATH "VTK cmake dir")

# orbbec 官方 OpenNI SDK fork（Redist 含 orbbec.dll 设备插件 + OBEXTENSION_ID_CAM_PARAMS 标定属性）
# PCL 自带的 OpenNI2 2.2 无奥比插件，仅留给 PCLConfig 找 Redist 用
set(OPENNI2_HOME "D:/software/OpenNI_2.3.0.86_202210111950_4c8f5aa4_beta6_windows_x64/OpenNI_2.3.0.86_202210111950_4c8f5aa4_beta6_windows/Win64-Release/sdk"
    CACHE PATH "orbbec OpenNI SDK root (…/Win64-Release/sdk)")
set(BOOST_ROOT   "${PCL_ROOT_DIR}/3rdParty/Boost"    CACHE PATH "Boost root (PCL 3rdParty)")

# PCLConfig.cmake 通过环境变量/缓存项定位 3rdParty
set(QHULL_ROOT   "${PCL_ROOT_DIR}/3rdParty/Qhull")
set(FLANN_ROOT   "${PCL_ROOT_DIR}/3rdParty/FLANN")
set(EIGEN_ROOT   "${PCL_ROOT_DIR}/3rdParty/Eigen3")
list(APPEND EIGEN_ROOT "${PCL_ROOT_DIR}/3rdParty/Eigen")
set(PCL_DIR      "${PCL_ROOT_DIR}/cmake")
set(ENV{OPENNI2_REDIST} "${PCL_ROOT_DIR}/3rdParty/OpenNI2/Redist")

list(APPEND CMAKE_PREFIX_PATH "${QT5_DIR}")

# ---------------------------------------------------------------------------
# 查找依赖（顺序重要：Qt5 必须在 VTK 之前，GUISupportQt 需要它）
# ---------------------------------------------------------------------------
# vcpkg 已装的 OpenCV 4.10：只指 OpenCV_DIR，绝不动 CMAKE_PREFIX_PATH/工具链
# ——否则 PCLConfig 的 find_package(Boost) 可能又摸到 vcpkg 的 1.86（历史事故）
set(VCPKG_X64 "C:/src/vcpkg/installed/x64-windows" CACHE PATH "vcpkg installed tree")
set(OpenCV_DIR "${VCPKG_X64}/share/opencv4" CACHE PATH "")
# OpenCVConfig 内部 find_dependency(zlib/libpng/...) 需要 vcpkg 树可见：
# 临时加入前缀、找到立即还原——避免后续 PCLConfig::find_package(Boost) 被 vcpkg 1.86 劫持
set(_saved_prefix ${CMAKE_PREFIX_PATH})
list(APPEND CMAKE_PREFIX_PATH "${VCPKG_X64}")
find_package(OpenCV REQUIRED COMPONENTS core imgproc)
set(CMAKE_PREFIX_PATH ${_saved_prefix})
message(STATUS "OpenCV ${OpenCV_VERSION} @ ${OpenCV_INSTALL_PATH}")

# ONNX Runtime（微软官方 release 包，x64 CPU EP；缺失时自动禁用 AI 模块）
set(ONNXRUNTIME_ROOT "D:/code/agent/cpp-yolo-detector/third_party/onnxruntime" CACHE PATH "ORT root")
if(EXISTS "${ONNXRUNTIME_ROOT}/lib/onnxruntime.lib")
  add_library(onnxruntime::onnxruntime SHARED IMPORTED)
  set_target_properties(onnxruntime::onnxruntime PROPERTIES
    IMPORTED_IMPLIB "${ONNXRUNTIME_ROOT}/lib/onnxruntime.lib"
    IMPORTED_LOCATION "${ONNXRUNTIME_ROOT}/lib/onnxruntime.dll"
    INTERFACE_INCLUDE_DIRECTORIES "${ONNXRUNTIME_ROOT}/include")
  set(HAVE_ORT ON)
  message(STATUS "ONNXRuntime @ ${ONNXRUNTIME_ROOT}")
else()
  set(HAVE_ORT OFF)
  message(STATUS "ONNXRuntime not found; AI module disabled")
endif()

# ---- RPLIDAR 官方 SDK（vendor 浅克隆，静态库；协议协商/电机/HQ解包都在这层）----
set(RPLIDAR_SDK_DIR "${CMAKE_CURRENT_SOURCE_DIR}/vendor/rplidar_sdk" CACHE PATH "")
if(EXISTS "${RPLIDAR_SDK_DIR}/sdk/src/sl_lidar_driver.cpp")
  add_library(rplidar_sdk STATIC
    "${RPLIDAR_SDK_DIR}/sdk/src/rplidar_driver.cpp"
    "${RPLIDAR_SDK_DIR}/sdk/src/sl_async_transceiver.cpp"
    "${RPLIDAR_SDK_DIR}/sdk/src/sl_crc.cpp"
    "${RPLIDAR_SDK_DIR}/sdk/src/sl_lidar_driver.cpp"
    "${RPLIDAR_SDK_DIR}/sdk/src/sl_lidarprotocol_codec.cpp"
    "${RPLIDAR_SDK_DIR}/sdk/src/sl_serial_channel.cpp"
    "${RPLIDAR_SDK_DIR}/sdk/src/sl_tcp_channel.cpp"
    "${RPLIDAR_SDK_DIR}/sdk/src/sl_udp_channel.cpp"
    "${RPLIDAR_SDK_DIR}/sdk/src/hal/thread.cpp"
    "${RPLIDAR_SDK_DIR}/sdk/src/dataunpacker/dataunpacker.cpp"
    "${RPLIDAR_SDK_DIR}/sdk/src/dataunpacker/unpacker/handler_capsules.cpp"
    "${RPLIDAR_SDK_DIR}/sdk/src/dataunpacker/unpacker/handler_hqnode.cpp"
    "${RPLIDAR_SDK_DIR}/sdk/src/dataunpacker/unpacker/handler_normalnode.cpp")
  if(WIN32)
    target_sources(rplidar_sdk PRIVATE
      "${RPLIDAR_SDK_DIR}/sdk/src/arch/win32/net_serial.cpp"
      "${RPLIDAR_SDK_DIR}/sdk/src/arch/win32/net_socket.cpp"
      "${RPLIDAR_SDK_DIR}/sdk/src/arch/win32/timer.cpp")
  else()
    target_sources(rplidar_sdk PRIVATE
      "${RPLIDAR_SDK_DIR}/sdk/src/arch/linux/net_serial.cpp"
      "${RPLIDAR_SDK_DIR}/sdk/src/arch/linux/net_socket.cpp"
      "${RPLIDAR_SDK_DIR}/sdk/src/arch/linux/timer.cpp")
  endif()
  target_include_directories(rplidar_sdk PUBLIC
    "${RPLIDAR_SDK_DIR}/sdk/include" "${RPLIDAR_SDK_DIR}/sdk/src"
    "${RPLIDAR_SDK_DIR}/sdk/src/dataunpacker")
  target_compile_definitions(rplidar_sdk PUBLIC _CONSOLE RPLIDAR_SDK_ENABLED=1)
  set(HAVE_RPLIDAR ON)
else()
  set(HAVE_RPLIDAR OFF)
  message(STATUS "rplidar_sdk not found under vendor/, LiDAR support disabled")
endif()

find_package(Qt5 REQUIRED COMPONENTS Core Gui Widgets PrintSupport)
find_package(VTK 9.1 REQUIRED COMPONENTS
  CommonCore CommonDataModel
  RenderingCore RenderingOpenGL2
  GUISupportQt InteractionStyle InteractionWidgets
  FiltersCore FiltersSources IOImage)
find_package(PCL 1.12 REQUIRED COMPONENTS common io)

# 注意：PCLConfig 内部会再 find_package(VTK) 并**覆写 VTK_LIBRARIES**，
# 其中不含我们需要的 GUISupportQt。必须用显式 imported target 链接。
set(RGBD_VTK_MODULES
  VTK::CommonCore VTK::CommonDataModel
  VTK::RenderingCore VTK::RenderingOpenGL2
  VTK::GUISupportQt VTK::InteractionStyle VTK::InteractionWidgets
  VTK::FiltersCore VTK::FiltersSources VTK::IOImage)

# OpenNI2 导入目标（orbbec SDK 布局：Include/ + libs/OpenNI2.lib）
add_library(OpenNI2::OpenNI2 UNKNOWN IMPORTED)
set_target_properties(OpenNI2::OpenNI2 PROPERTIES
  IMPORTED_LOCATION "${OPENNI2_HOME}/libs/OpenNI2.lib"
  INTERFACE_INCLUDE_DIRECTORIES "${OPENNI2_HOME}/Include")

# ---------------------------------------------------------------------------
# 目标
# ---------------------------------------------------------------------------
# 不设 WIN32：保留控制台，方便看日志；发布时再切 WIN32 + windeployqt
add_executable(rgbd_lab
  src/app/main.cpp
  src/app/Dump.cpp
  src/core/Log.cpp
  src/camera/OpenNI2Source.cpp
  src/camera/FakeSource.cpp
  src/camera/Discover.cpp
  src/camera/UvcCameraSource.cpp
  src/camera/Recorder.cpp
  src/ai/Segmenter.cpp
  src/proc/PointCloudBuilder.cpp
  src/proc/DepthViz.cpp
  src/proc/MeshBuilder.cpp
  src/ui/Theme.cpp
  src/ui/ViewerWidget.cpp)

target_include_directories(rgbd_lab PRIVATE src)
target_compile_definitions(rgbd_lab PRIVATE
  NOMINMAX _CRT_SECURE_NO_WARNINGS
  _SILENCE_ALL_CXX17_DEPRECATION_WARNINGS
  _DISABLE_CONSTEXPR_MUTEX_CONSTRUCTOR)   # 新 MSVC + 旧 Boost 的已知坑
target_compile_options(rgbd_lab PRIVATE /utf-8 /bigobj /MP)

target_link_directories(rgbd_lab PRIVATE "${PCL_ROOT_DIR}/lib")
target_link_libraries(rgbd_lab PRIVATE
  Qt5::Widgets
  ${RGBD_VTK_MODULES}
  ${PCL_LIBRARIES}
  ${OpenCV_LIBS}
  OpenNI2::OpenNI2)
if (WIN32)  # UVC = Media Foundation（Discover 与 UvcCameraSource 使用）
  target_link_libraries(rgbd_lab PRIVATE mfplat mfuuid mfreadwrite mf ole32 uuid)
endif()
# orbbec SDK 的 Include 必须抢在 ${PCL_INCLUDE_DIRS}（内含 PCL 旧版 OpenNI2 2.2 头）之前
target_include_directories(rgbd_lab BEFORE PRIVATE "${OPENNI2_HOME}/Include")
target_include_directories(rgbd_lab PRIVATE ${PCL_INCLUDE_DIRS})
if(HAVE_RPLIDAR)
  target_compile_definitions(rgbd_lab PRIVATE RPLIDAR_SDK_ENABLED=1)
  target_link_libraries(rgbd_lab PRIVATE rplidar_sdk)
  if(WIN32)
    target_link_libraries(rgbd_lab PRIVATE setupapi)
  else()
    target_link_libraries(rgbd_lab PRIVATE pthread)
  endif()
endif()
if(HAVE_ORT)
  target_compile_definitions(rgbd_lab PRIVATE RGBD_HAVE_ORT=1)
  target_link_libraries(rgbd_lab PRIVATE onnxruntime::onnxruntime)
  add_custom_command(TARGET rgbd_lab POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "${ONNXRUNTIME_ROOT}/lib/onnxruntime.dll" "$<TARGET_FILE_DIR:rgbd_lab>/"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "${ONNXRUNTIME_ROOT}/lib/onnxruntime_providers_shared.dll" "$<TARGET_FILE_DIR:rgbd_lab>/"
    VERBATIM)
endif()

vtk_module_autoinit(TARGETS rgbd_lab MODULES ${RGBD_VTK_MODULES})

# VTK 渲染路径最小复现工具（定位 AV 用，tools/repro_vtk.cpp）
add_executable(repro_vtk tools/repro_vtk.cpp)
target_link_libraries(repro_vtk PRIVATE ${RGBD_VTK_MODULES})
vtk_module_autoinit(TARGETS repro_vtk MODULES ${RGBD_VTK_MODULES})

# 运行期：把 orbbec SDK libs（OpenNI2.dll + OpenNI2/Drivers/orbbec.dll + OpenNI.ini）拷到输出目录
# 带重试的脚本拷贝：链接后杀软瞬时锁文件会让裸 copy_directory 直接 fail 整个构建
add_custom_command(TARGET rgbd_lab POST_BUILD
  COMMAND powershell -NoProfile -ExecutionPolicy Bypass
          -File "${CMAKE_CURRENT_SOURCE_DIR}/scripts/copy_runtime.ps1"
          -Src "${OPENNI2_HOME}/libs"
          -Dst "$<TARGET_FILE_DIR:rgbd_lab>"
  # 只拷用到的两个 opencv dll：不整目录拷贝，避免 vcpkg 的 libpng/zlib 与 PCL 自带同名互踩
  COMMAND ${CMAKE_COMMAND} -E copy_if_different
          "${VCPKG_X64}/bin/opencv_core4.dll" "$<TARGET_FILE_DIR:rgbd_lab>/"
  COMMAND ${CMAKE_COMMAND} -E copy_if_different
          "${VCPKG_X64}/bin/opencv_imgproc4.dll" "$<TARGET_FILE_DIR:rgbd_lab>/"
  VERBATIM)
