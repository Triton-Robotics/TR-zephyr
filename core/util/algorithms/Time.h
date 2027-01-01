#pragma once

#include <chrono>
#include <zephyr/kernel.h>

namespace Time {

    namespace Literals = std::chrono_literals; // This adds s, ms, us literal suffixes

    using SecondsF = std::chrono::duration<float>;
    using Milliseconds = std::chrono::milliseconds;
    using Microseconds = std::chrono::microseconds;

    namespace detail {
        struct Clock {
            using duration = Microseconds;
            using rep = duration::rep;
            using period = duration::period;
            using time_point = std::chrono::time_point<Clock>;

            static constexpr bool is_steady = true;

            static time_point now() noexcept {
                const auto uptimeUs = k_ticks_to_us_floor64(k_uptime_ticks());
                return time_point{duration{static_cast<rep>(uptimeUs)}};
            }
        };
    } // namespace detail

    using Point = detail::Clock::time_point;
    using Duration = detail::Clock::duration;

    /// Returns uptime since boot as a time point in microseconds.
    inline Point now() noexcept {
        return detail::Clock::now();
    }
} // namespace Time
