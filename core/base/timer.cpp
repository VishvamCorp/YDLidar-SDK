/**
 * @file timer.cpp
 * @brief Time helpers of the SDK on std::chrono.
 */
#include "timer.h"

namespace impl {

uint32_t getHDTimer(void) {
  const auto now = std::chrono::steady_clock::now().time_since_epoch();

  return static_cast<uint32_t>(std::chrono::duration_cast<std::chrono::milliseconds>(now).count());
}

uint64_t getCurrentTime(void) {
  const auto now = std::chrono::system_clock::now().time_since_epoch();

  return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(now).count());
}

}  // namespace impl
