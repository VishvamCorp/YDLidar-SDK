#pragma once
/**
 * @file locker.h
 * @brief Mutex, event and scoped lock of the SDK on the standard library.
 *
 * The API is the one the drivers were written against (Win32-style status codes, timeouts in milliseconds,
 * 0xFFFFFFFF = wait forever); the inside is std::timed_mutex and std::condition_variable instead of the former
 * hand-written pthread / Win32 wrappers. That removes three defects of the old code: an event wait that returned
 * EVENT_OK on a spurious wakeup, a destructor that unlocked a mutex it did not own, and ScopedLocker::forceUnlock
 * followed by a second unlock in the destructor.
 */
#include <chrono>
#include <condition_variable>
#include <mutex>

namespace ydlidar {
namespace core {
namespace base {

/// Timeout value meaning "no timeout" for Locker::lock and Event::wait.
inline constexpr unsigned long WAIT_FOREVER = 0xFFFFFFFF;

/**
 * @brief Non-recursive mutex with an optional timeout.
 */
class Locker {
 public:
  enum LOCK_STATUS {
    LOCK_OK = 0,
    LOCK_TIMEOUT = -1,
    LOCK_FAILED = -2
  };

  Locker() = default;
  Locker(const Locker &) = delete;
  Locker &operator=(const Locker &) = delete;

  /**
   * @brief Locks the mutex.
   * @param timeout Milliseconds to wait; WAIT_FOREVER blocks, 0 only tries.
   * @return LOCK_OK when locked, LOCK_TIMEOUT when the time ran out, LOCK_FAILED when a try (timeout 0) failed.
   */
  LOCK_STATUS lock(unsigned long timeout = WAIT_FOREVER) {
    if (timeout == WAIT_FOREVER) {
      _mutex.lock();
      return LOCK_OK;
    }

    if (timeout == 0) {
      return _mutex.try_lock() ? LOCK_OK : LOCK_FAILED;
    }

    return _mutex.try_lock_for(std::chrono::milliseconds(timeout)) ? LOCK_OK : LOCK_TIMEOUT;
  }

  /// Unlocks the mutex; only the thread that locked it may call this.
  void unlock(void) {
    _mutex.unlock();
  }

 private:
  std::timed_mutex _mutex;
};

/**
 * @brief Event in the Win32 sense: set by one thread, waited for by another.
 *
 * Auto-reset (the default): a successful wait clears the event, so one set() releases one wait().
 * Manual-reset: the event stays set until set(false).
 */
class Event {
 public:
  enum {
    EVENT_OK = 1,
    EVENT_TIMEOUT = 2,
    EVENT_FAILED = 0,
  };

  explicit Event(bool isAutoReset = true, bool isSignal = false)
    : _isSignalled(isSignal)
    , _isAutoReset(isAutoReset) {
  }

  Event(const Event &) = delete;
  Event &operator=(const Event &) = delete;

  /**
   * @brief Sets (isSignal true) or clears (false) the event.
   */
  void set(bool isSignal = true) {
    {
      std::lock_guard<std::mutex> lock(_mutex);
      _isSignalled = isSignal;
    }

    if (!isSignal) {
      return;
    }

    if (_isAutoReset) {
      _cond.notify_one();
    } else {
      _cond.notify_all();
    }
  }

  /**
   * @brief Waits until the event is set.
   * @param timeout Milliseconds to wait (steady clock); WAIT_FOREVER blocks.
   * @return EVENT_OK when the event was set (and, auto-reset, is now cleared), EVENT_TIMEOUT otherwise.
   *         A spurious wakeup of the condition variable never ends the wait.
   */
  unsigned long wait(unsigned long timeout = WAIT_FOREVER) {
    std::unique_lock<std::mutex> lock(_mutex);
    auto isSet = [this] { return _isSignalled; };

    if (timeout == WAIT_FOREVER) {
      _cond.wait(lock, isSet);
    } else if (!_cond.wait_for(lock, std::chrono::milliseconds(timeout), isSet)) {
      return EVENT_TIMEOUT;
    }

    if (_isAutoReset) {
      _isSignalled = false;
    }

    return EVENT_OK;
  }

 private:
  std::mutex _mutex;
  std::condition_variable _cond;
  bool _isSignalled;
  const bool _isAutoReset;
};

/**
 * @brief Locks a Locker for the lifetime of the object.
 */
class ScopedLocker {
 public:
  explicit ScopedLocker(Locker &l)
    : _binded(l)
    , _owned(l.lock() == Locker::LOCK_OK) {
  }

  ScopedLocker(const ScopedLocker &) = delete;
  ScopedLocker &operator=(const ScopedLocker &) = delete;

  /// Unlocks early; the destructor then leaves the mutex alone.
  void forceUnlock(void) {
    if (_owned) {
      _binded.unlock();
      _owned = false;
    }
  }

  ~ScopedLocker() {
    forceUnlock();
  }

 private:
  Locker &_binded;
  bool _owned;
};

}//base
}//core
}//ydlidar
