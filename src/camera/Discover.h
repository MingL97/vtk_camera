#pragma once
// F-15 设备检测：聚合各后端（OpenNI2 RGBD / UVC 普通摄像头）的设备清单与能力。
// OpenNI2 段兼作 R-1 标定探针（模式枚举 + FOV 推算内参 + 注册模式可用性）。
#include <QString>
#include <QStringList>
#include <QVector>

namespace rgbd {

struct DeviceEntry {
  QString backend;    // "OpenNI2" | "UVC"
  QString name;       // 显示名
  QString id;         // uri 或 symbolic link
  int nativeIndex = 0;  // 后端内枚举序号（UVC 激活设备用）
  QStringList caps;   // 能力描述行
};

QVector<DeviceEntry> discoverDevices();

}  // namespace rgbd
