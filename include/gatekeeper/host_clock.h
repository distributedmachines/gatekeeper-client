/** @file
 * @brief Host-monotonic timestamp domain shared by colocated robot and serving processes.
 */
#pragma once

#include <cstdint>
#include <ctime>
#include <limits>
#include <stdexcept>

/// @brief Robot wire contracts and the supported robot SDK.
namespace gatekeeper {

/// Host-local timestamp domain shared with CPython time.monotonic_ns().
/// Darwin libc++ steady_clock uses CLOCK_MONOTONIC_RAW, which includes sleep;
/// CPython uses Mach absolute time (CLOCK_UPTIME_RAW), which excludes sleep.
/// steady_clock remains suitable for private timeout intervals, not wire/status
/// timestamps whose epoch must agree across the colocated processes.
/// @return Nonnegative host-monotonic nanoseconds, not wall-clock time.
/// @throws std::runtime_error If clock sampling fails or cannot fit signed int64.
inline std::int64_t host_monotonic_ns() {
    timespec time{};
#ifdef __APPLE__
    constexpr auto clock = CLOCK_UPTIME_RAW;
#else
    constexpr auto clock = CLOCK_MONOTONIC;
#endif
    constexpr std::int64_t billion = 1'000'000'000;
    if (clock_gettime(clock, &time) != 0 || time.tv_sec < 0 || time.tv_nsec < 0 ||
        time.tv_sec > (std::numeric_limits<std::int64_t>::max() - time.tv_nsec) / billion)
        throw std::runtime_error("invalid host monotonic clock");
    return static_cast<std::int64_t>(time.tv_sec) * billion + time.tv_nsec;
}

} // namespace gatekeeper
