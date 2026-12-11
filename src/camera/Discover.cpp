#include "camera/Discover.h"

#include <cmath>
#include <cstring>

// MF 头必须在 OpenNI.h 之前（OpenNI/xn 头会干扰 mfidl 的符号可见性）
#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <mfapi.h>
#include <mfidl.h>
#include <mfreadwrite.h>
#include <mferror.h>
#include <objbase.h>
#endif

#include <OpenNI.h>

namespace rgbd {
namespace {
const char* fmtName(int fmt) {
  switch (fmt) {
    case openni::PIXEL_FORMAT_DEPTH_1_MM: return "深度1mm";
    case openni::PIXEL_FORMAT_DEPTH_100_UM: return "深度1/100mm";
    case openni::PIXEL_FORMAT_SHIFT_9_2: return "深度shift9_2";
    case openni::PIXEL_FORMAT_SHIFT_9_3: return "深度shift9_3";
    case openni::PIXEL_FORMAT_RGB888: return "RGB888";
    case openni::PIXEL_FORMAT_YUV422: return "YUV422";
    case openni::PIXEL_FORMAT_YUYV: return "YUYV";
    case openni::PIXEL_FORMAT_GRAY8: return "灰度8";
    case openni::PIXEL_FORMAT_GRAY16: return "灰度16";
    default: return "其他";
  }
}

void probeStream(const openni::SensorInfo* info, const QString& tag, QStringList* caps) {
  if (!info) { *caps << (tag + "：无此流"); return; }
  const auto& modes = info->getSupportedVideoModes();
  for (int i = 0; i < modes.getSize(); ++i) {
    *caps << QString("%1：%2x%3 @%4fps [%5]")
                 .arg(tag).arg(modes[i].getResolutionX()).arg(modes[i].getResolutionY())
                 .arg(modes[i].getFps()).arg(fmtName(modes[i].getPixelFormat()));
  }
}
}  // namespace

QVector<DeviceEntry> discoverDevices() {
  QVector<DeviceEntry> out;

  // ---------- OpenNI2 (RGBD) ----------
  if (openni::OpenNI::initialize() == openni::STATUS_OK) {
    openni::Array<openni::DeviceInfo> list;
    openni::OpenNI::enumerateDevices(&list);
    for (int i = 0; i < list.getSize(); ++i) {
      DeviceEntry e;
      e.backend = "OpenNI2";
      e.id = QString::fromUtf8(list[i].getUri());
      e.nativeIndex = i;
      e.name = QString::fromUtf8(list[i].getName());
      if (e.name.isEmpty()) e.name = "(未命名设备)";

      openni::Device dev;
      if (dev.open(list[i].getUri()) != openni::STATUS_OK) {
        e.caps << "打不开：可能被占用（先停止采集）或 USB 供电不足";
        out << e;
        continue;
      }
      probeStream(dev.getSensorInfo(openni::SENSOR_DEPTH), "深度", &e.caps);
      probeStream(dev.getSensorInfo(openni::SENSOR_COLOR), "彩色", &e.caps);

      // R-1 探针：FOV → 近似内参；注册模式可用性
      openni::VideoStream st;
      if (st.create(dev, openni::SENSOR_DEPTH) == openni::STATUS_OK) {
        float hfov = 0, vfov = 0;
        if (st.getProperty<float>(openni::STREAM_PROPERTY_HORIZONTAL_FOV, &hfov) == openni::STATUS_OK &&
            st.getProperty<float>(openni::STREAM_PROPERTY_VERTICAL_FOV, &vfov) == openni::STATUS_OK &&
            hfov > 0.01f && vfov > 0.01f) {
          e.caps << QString("深度FOV：%1°x%2° → 640x480 近似 fx=%3 fy=%4")
                        .arg(hfov * 57.2958, 0, 'f', 1)
                        .arg(vfov * 57.2958, 0, 'f', 1)
                        .arg(320.0 / std::tan(hfov * 0.5), 0, 'f', 1)
                        .arg(240.0 / std::tan(vfov * 0.5), 0, 'f', 1);
        } else {
          e.caps << "深度FOV 属性不可用（需手填标定）";
        }
        st.destroy();
      }
      if (dev.isImageRegistrationModeSupported(openni::IMAGE_REGISTRATION_DEPTH_TO_COLOR)) {
        e.caps << QString("硬件注册(2D对位)：支持，当前模式=%1")
                      .arg((int)dev.getImageRegistrationMode());
      } else {
        e.caps << "硬件注册：不支持（彩色点云需手填外参）";
      }
      // orbbec 扩展：出厂标定直接可读（R-1 主路径）
      OBCameraParams cp;
      int ds = sizeof(cp);
      memset(&cp, 0, ds);
      if (dev.getProperty(openni::OBEXTENSION_ID_CAM_PARAMS, (uint8_t*)&cp, &ds) == openni::STATUS_OK &&
          cp.l_intr_p[0] > 1.0f) {
        e.caps << QString("出厂标定可读：深度 fx=%1 fy=%2 cx=%3 cy=%4 / 彩色 fx=%5 fy=%6 / 平移 t=%7,%8,%9")
                      .arg(cp.l_intr_p[0], 0, 'f', 1).arg(cp.l_intr_p[1], 0, 'f', 1)
                      .arg(cp.l_intr_p[2], 0, 'f', 1).arg(cp.l_intr_p[3], 0, 'f', 1)
                      .arg(cp.r_intr_p[0], 0, 'f', 1).arg(cp.r_intr_p[1], 0, 'f', 1)
                      .arg(cp.r2l_t[0], 0, 'f', 3).arg(cp.r2l_t[1], 0, 'f', 3)
                      .arg(cp.r2l_t[2], 0, 'f', 3);
      } else {
        e.caps << "出厂标定属性不可用（走 F-03 手填兜底）";
      }
      dev.close();
      out << e;
    }
  } else {
    DeviceEntry e;
    e.backend = "OpenNI2";
    e.name = "OpenNI2 初始化失败";
    e.id = "-";
    e.caps << QString::fromUtf8(openni::OpenNI::getExtendedError());
    out << e;
  }

  // ---------- UVC (Media Foundation, Windows) ----------
#ifdef _WIN32
  HRESULT hr = CoInitializeEx(nullptr, COINIT_MULTITHREADED);
  const bool comUsable = SUCCEEDED(hr) || hr == RPC_E_CHANGED_MODE || hr == S_FALSE;
  if (comUsable && SUCCEEDED(MFStartup(MF_VERSION))) {
    IMFAttributes* attr = nullptr;
    IMFActivate** acts = nullptr;
    UINT32 count = 0;
    if (SUCCEEDED(MFCreateAttributes(&attr, 1)) && attr) {
      attr->SetGUID(MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE,
                    MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_GUID);
      if (SUCCEEDED(MFEnumDeviceSources(attr, &acts, &count))) {
        for (UINT32 i = 0; i < count; ++i) {
          DeviceEntry e;
          e.backend = "UVC";
          e.nativeIndex = (int)i;
          LPWSTR wname = nullptr, wlink = nullptr;
          UINT32 len = 0;
          if (SUCCEEDED(acts[i]->GetAllocatedString(
                  MF_DEVSOURCE_ATTRIBUTE_FRIENDLY_NAME, &wname, &len))) {
            e.name = QString::fromWCharArray(wname);
            CoTaskMemFree(wname);
          } else {
            e.name = QString("摄像头 %1").arg(i);
          }
          if (SUCCEEDED(acts[i]->GetAllocatedString(
                  MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_SYMBOLIC_LINK, &wlink, &len))) {
            e.id = QString::fromWCharArray(wlink);
            CoTaskMemFree(wlink);
          } else {
            e.id = QString("index:%1").arg(i);
          }
          e.caps << "仅可见光（无深度），默认请求 RGB32 640x480";
          out << e;
          acts[i]->Release();
        }
        CoTaskMemFree(acts);
      }
      attr->Release();
    }
  }
  if (SUCCEEDED(hr) && hr != RPC_E_CHANGED_MODE) { /* 让 COM 保持初始化，进程级 */ }
#endif

  return out;
}

}  // namespace rgbd
