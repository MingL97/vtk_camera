#pragma once

namespace rgbd {

// GUI 模式初始化：stdout 重定向到 logs/app_时间戳.log（行缓冲，崩溃少丢行），
// 并注册 Windows 未处理异常过滤器（把异常码/地址/模块写进日志）。
void logInit();

// 带时间戳 printf + 立即 flush（printf 在 logInit 后也会进同一文件）
void logf(const char* fmt, ...);

}  // namespace rgbd
