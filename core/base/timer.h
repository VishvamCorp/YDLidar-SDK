#pragma once
/**
 * @file timer.h
 * @brief Time helpers of the SDK on std::chrono.
 *
 * getms() (monotonic milliseconds, for timeouts), getTime() (wall clock nanoseconds, for time stamps) and delay()
 * keep the names and units the drivers use; inside they are std::chrono::steady_clock, std::chrono::system_clock and
 * std::this_thread::sleep_for.
 */
#include <chrono>
#include <cstdint>
#include <thread>

#include "utils.h"
#include "v8stdint.h"

namespace impl {

/**
 * @brief Monotonic time in milliseconds (std::chrono::steady_clock).
 *
 * 32 bits wrap after 49.7 days; callers only take differences of two readings, which stay right across the wrap.
 */
YDLIDAR_API uint32_t getHDTimer(void);

/**
 * @brief Wall clock time in nanoseconds since the Unix epoch (std::chrono::system_clock).
 */
YDLIDAR_API uint64_t getCurrentTime(void);

}  // namespace impl

/**
 * @brief Monotonic time in milliseconds; see impl::getHDTimer().
 */
inline uint32_t getms(void) {
  return impl::getHDTimer();
}

/**
 * @brief Wall clock time in nanoseconds; see impl::getCurrentTime().
 */
inline uint64_t getTime(void) {
  return impl::getCurrentTime();
}

/**
 * @brief Sleeps the calling thread.
 * @param ms Milliseconds.
 */
inline void delay(uint32_t ms) {
  std::this_thread::sleep_for(std::chrono::milliseconds(ms));
}
