#include "core/Log.h"

#include <cstdarg>
#include <cstdio>
#include <ctime>

#ifdef _WIN32
#include <windows.h>
#include <filesystem>
#include <string>

namespace {
LONG WINAPI crashFilter(PEXCEPTION_POINTERS ep) {
  const DWORD code = ep->ExceptionRecord->ExceptionCode;
  void* addr = ep->ExceptionRecord->ExceptionAddress;
  char mod[MAX_PATH] = "?";
  MEMORY_BASIC_INFORMATION mbi{};
  if (VirtualQuery(addr, &mbi, sizeof(mbi)) && mbi.AllocationBase)
    GetModuleFileNameA((HMODULE)mbi.AllocationBase, mod, sizeof(mod));
  fprintf(stdout, "!!! CRASH code=0x%08lx addr=%p module=%s\n",
          (unsigned long)code, addr, mod);
  fflush(stdout);
  return EXCEPTION_EXECUTE_HANDLER;
}
}  // namespace
#endif

namespace rgbd {

void logInit() {
#ifdef _WIN32
  std::error_code ec;
  auto dir = std::filesystem::current_path() / "logs";
  std::filesystem::create_directories(dir, ec);
  char ts[32] = {0};
  time_t t = time(nullptr);
  std::tm tmv{};
  localtime_s(&tmv, &t);
  strftime(ts, sizeof(ts), "%Y%m%d_%H%M%S", &tmv);
  const std::string path = (dir / ("app_" + std::string(ts) + ".log")).string();
  if (freopen(path.c_str(), "w", stdout)) {
    setvbuf(stdout, nullptr, _IOLBF, 8192);
    fprintf(stdout, "=== RGBD Lab log start: %s ===\n", path.c_str());
    fflush(stdout);
  }
  SetUnhandledExceptionFilter(crashFilter);
  SetErrorMode(SEM_FAILCRITICALERRORS);
#endif
}

void logf(const char* fmt, ...) {
  std::time_t t = std::time(nullptr);
  std::tm tmv{};
#ifdef _WIN32
  localtime_s(&tmv, &t);
#else
  localtime_r(&t, &tmv);
#endif
  char stamp[16];
  std::strftime(stamp, sizeof(stamp), "%H:%M:%S", &tmv);
  std::printf("[%s] ", stamp);
  std::va_list ap;
  va_start(ap, fmt);
  std::vprintf(fmt, ap);
  va_end(ap);
  std::printf("\n");
  std::fflush(stdout);
}

}  // namespace rgbd
