# 空工具链：显式覆盖系统环境变量 CMAKE_TOOLCHAIN_FILE（vcpkg 全局集成）。
# 原因：vcpkg 的 toolchain 会设 CMAKE_FIND_PACKAGE_PREFER_CONFIG=ON，
# 使 PCLConfig 找到 vcpkg 的 Boost 1.86（缺 filesystem/iostreams 等组件）而非
# PCL AllInOne 自带的 3rdParty Boost —— 版本必须跟 PCL 走。
# 二期引入 vcpkg 管理的 opencv/onnxruntime 时，改为在此文件内定向查找。
