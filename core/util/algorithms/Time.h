#pragma once

#include <chrono>
#include <zephyr/kernel.h>

namespace Time {

    namespace Literals = std::chrono_literals; // This adds s, ms, us literal suffixes

    using Seconds = std::chrono::duration<float>;
    using Milliseconds = std::chrono::milliseconds;
    using Microseconds = std::chrono::microseconds;

    struct Clock { // This is a helper struct for the implementation
        using duration = Microseconds;
        using rep = duration::rep;
        using period = duration::period;
        using time_point = std::chrono::time_point<Clock>;
        
        static constexpr bool is_steady = true;
        
        // Zephyr uptime since boot, expressed in microseconds with kernel tick resolution.
        static time_point now() noexcept {
            const auto uptimeUs = k_ticks_to_us_floor64(k_uptime_ticks());
            return time_point{duration{static_cast<rep>(uptimeUs)}};
        }
    };

    using Point = Clock::time_point;
    using Duration = Clock::duration;

    inline Point now_us() noexcept {
        return Clock::now();
    }
} // namespace Time
