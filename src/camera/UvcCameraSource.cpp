#include "camera/UvcCameraSource.h"

#include <cstring>

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <atomic>
#include <mutex>
#include <thread>
#include <vector>
#include <mfapi.h>
#include <mfidl.h>
#include <mfreadwrite.h>
#include <mferror.h>

namespace rgbd {

struct UvcCameraSource::Impl {
  IMFMediaSource* source = nullptr;
  IMFSourceReader* reader = nullptr;
  std::thread grabber;
  std::atomic<bool> running{false};
  std::mutex mtx;
  std::vector<uint8_t> bgra;  // 含 pitch
  int w = 0, h = 0;
  LONG pitch = 0;
  double ts = 0;
  bool fresh = false;
};

bool UvcCameraSource::open(std::string* err) {
  printf("UVC open: step=com\n");
  impl_ = new Impl;
  HRESULT hr = CoInitializeEx(nullptr, COINIT_MULTITHREADED);
  if (FAILED(hr) && hr != RPC_E_CHANGED_MODE) { *err = "COM 初始化失败"; return false; }
  if (FAILED(MFStartup(MF_VERSION))) { *err = "MFStartup 失败"; return false; }

  IMFAttributes* attr = nullptr;
  if (FAILED(MFCreateAttributes(&attr, 1))) { *err = "MFCreateAttributes 失败"; return false; }
  attr->SetGUID(MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE,
                MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_GUID);
  IMFActivate** acts = nullptr;
  UINT32 count = 0;
  if (FAILED(MFEnumDeviceSources(attr, &acts, &count)) || count == 0) {
    attr->Release();
    *err = "未发现 UVC 设备";
    return false;
  }
  printf("UVC open: step=enum count=%u\n", count);
  attr->Release();
  if (devIndex_ < 0 || devIndex_ >= (int)count) devIndex_ = 0;
  printf("UVC open: step=activate idx=%d\n", devIndex_);
  HRESULT hrA = acts[devIndex_]->ActivateObject(IID_PPV_ARGS(&impl_->source));
  printf("UVC open: activated rc=%08x\n", (unsigned)hrA);
  for (UINT32 i = 0; i < count; ++i) acts[i]->Release();
  CoTaskMemFree(acts);
  if (FAILED(hrA) || !impl_->source) { *err = "设备激活失败（可能被占用）"; return false; }

  IMFAttributes* rattr = nullptr;
  MFCreateAttributes(&rattr, 1);
  if (rattr) { rattr->SetUINT32(MF_SOURCE_READER_ENABLE_ADVANCED_VIDEO_PROCESSING, TRUE); }
  hr = MFCreateSourceReaderFromMediaSource(impl_->source, rattr, &impl_->reader);
  if (rattr) rattr->Release();
  if (FAILED(hr) || !impl_->reader) { *err = "SourceReader 创建失败"; return false; }

  IMFMediaType* mt = nullptr;
  MFCreateMediaType(&mt);
  mt->SetGUID(MF_MT_MAJOR_TYPE, MFMediaType_Video);
  mt->SetGUID(MF_MT_SUBTYPE, MFVideoFormat_RGB32);
  mt->SetUINT64(MF_MT_FRAME_SIZE, (UINT64(uint32_t(640)) << 32) | uint32_t(480));
  printf("UVC open: step=settype RGB32 640x480\n");
  fflush(stdout);
  hr = impl_->reader->SetCurrentMediaType(MF_SOURCE_READER_FIRST_VIDEO_STREAM, nullptr, mt);
  printf("UVC open: settype rc=%08x\n", (unsigned)hr);
  mt->Release();
  if (FAILED(hr)) { *err = "相机不支持 RGB32 640x480（后续回退原生格式）"; return false; }

  IMFMediaType* got = nullptr;
  if (SUCCEEDED(impl_->reader->GetCurrentMediaType(
          MF_SOURCE_READER_FIRST_VIDEO_STREAM, &got))) {
    UINT64 s64 = 0;
    if (SUCCEEDED(got->GetUINT64(MF_MT_FRAME_SIZE, &s64))) {
      impl_->w = (int)(UINT32(s64 >> 32));
      impl_->h = (int)(UINT32(s64 & 0xFFFFFFFFu));
    }
    got->Release();
  }
  if (impl_->w <= 0) impl_->w = 640;
  if (impl_->h <= 0) impl_->h = 480;

  Impl* p = impl_;
  p->running = true;
  p->grabber = std::thread([p] {
    for (;;) {
      if (!p->running) break;
      DWORD idx = 0, flags = 0;
      LONGLONG ts = 0;
      IMFSample* sample = nullptr;
      HRESULT h = p->reader->ReadSample(MF_SOURCE_READER_FIRST_VIDEO_STREAM, 0,
                                        &idx, &flags, &ts, &sample);
      if (FAILED(h)) {
        if (h == MF_E_INVALIDREQUEST) break;  // close() 取消选择的响应
        Sleep(20);
        continue;
      }
      const bool eos = (flags & MF_SOURCE_READERF_ENDOFSTREAM) != 0;
      if (sample && !(flags & MF_SOURCE_READERF_STREAMTICK)) {
        IMFMediaBuffer* buf = nullptr;
        if (SUCCEEDED(sample->ConvertToContiguousBuffer(&buf))) {
          BYTE* data = nullptr;
          DWORD len = 0;
          if (SUCCEEDED(buf->Lock(&data, nullptr, &len)) && data && len) {
            std::lock_guard<std::mutex> lk(p->mtx);
            p->bgra.assign(data, data + len);
            p->ts = ts / 1e7;  // 100ns -> s
            p->fresh = true;
            buf->Unlock();
          }
          buf->Release();
        }
      }
      if (sample) sample->Release();  // 唯一释放点（此前双释放导致 BEX64）
      if (eos) break;
    }
  });
  return true;
}

void UvcCameraSource::close() {
  if (!impl_) return;
  impl_->running = false;
  if (impl_->reader) {
    // 使阻塞中的 ReadSample 立即返回 MF_E_INVALIDREQUEST
    impl_->reader->SetStreamSelection(MF_SOURCE_READER_FIRST_VIDEO_STREAM, FALSE);
  }
  if (impl_->grabber.joinable()) impl_->grabber.join();
  if (impl_->reader) impl_->reader->Release();
  if (impl_->source) { impl_->source->Shutdown(); impl_->source->Release(); }
  delete impl_;
  impl_ = nullptr;
}

UvcCameraSource::~UvcCameraSource() { close(); }

bool UvcCameraSource::next(Frame* out, int /*timeoutMs*/) {
  if (!impl_) return false;
  std::lock_guard<std::mutex> lk(impl_->mtx);
  if (!impl_->fresh) return false;
  impl_->fresh = false;
  const int w = impl_->w, h = impl_->h;
  out->width = w;
  out->height = h;
  out->rgbWidth = w;
  out->rgbHeight = h;
  out->depth_mm.clear();  // UVC 无深度
  out->timestamp_s = impl_->ts;
  out->rgb.resize((size_t)w * h * 3);
  const uint8_t* src = impl_->bgra.data();
  const size_t rowBytes = (size_t)w * 4;
  if (impl_->bgra.size() < rowBytes * h) { out->rgb.clear(); return true; }
  for (int i = 0; i < w * h; ++i) {
    const uint8_t* px = src + (size_t)i * 4;
    uint8_t* dst = out->rgb.data() + (size_t)i * 3;
    dst[0] = px[2];  // BGRA -> RGB
    dst[1] = px[1];
    dst[2] = px[0];
  }
  return true;
}

}  // namespace rgbd

#else  // !_WIN32

namespace rgbd {
struct UvcCameraSource::Impl {};
UvcCameraSource::~UvcCameraSource() {}
bool UvcCameraSource::open(std::string* err) { *err = "UVC 后端当前仅 Windows（Linux=v4l2，二期）"; return false; }
void UvcCameraSource::close() {}
bool UvcCameraSource::next(Frame*, int) { return false; }
}  // namespace rgbd

#endif
