#include <zephyr/ztest.h>

#include "PID.h"

ZTEST_SUITE(pid, nullptr, nullptr, nullptr, nullptr, nullptr);

ZTEST(pid, test_proportional_control)
{
    PID controller(2, 0, 0);

    const float positive = controller.calculate(10, 6, 100);
    zassert_within(positive, 8.0f, 0.001f);
    const float negative = controller.calculate(6, 10, 100);
    zassert_within(negative, -8.0f, 0.001f);
}

ZTEST(pid, test_integral_accumulates_and_resets)
{
    PID controller(0, 2, 0);

    // The first half-second averages errors 0 and 4. The next averages 4 and 4.
    const float first = controller.calculatePeriodic(4, 500);
    zassert_within(first, 2.0f, 0.001f);
    const float second = controller.calculatePeriodic(4, 500);
    zassert_within(second, 6.0f, 0.001f);

    controller.resetErrorIntegral();
    const float afterReset = controller.calculatePeriodic(4, 500);
    zassert_within(afterReset, 2.0f, 0.001f);
}

ZTEST(pid, test_derivative_tracks_error_change_per_second)
{
    PID controller(0, 0, 2);

    const float rising = controller.calculatePeriodic(4, 500);
    zassert_within(rising, 16.0f, 0.001f);
    const float steady = controller.calculatePeriodic(4, 500);
    zassert_within(steady, 0.0f, 0.001f);
    const float falling = controller.calculatePeriodic(3, 250);
    zassert_within(falling, -8.0f, 0.001f);
}

ZTEST(pid, test_output_clamps_in_both_directions)
{
    PID controller(2, 0, 0);
    controller.setOutputCap(5);

    const float positive = controller.calculatePeriodic(4, 100);
    zassert_within(positive, 5.0f, 0.001f);
    const float negative = controller.calculatePeriodic(-4, 100);
    zassert_within(negative, -5.0f, 0.001f);
}

ZTEST(pid, test_integral_saturation_and_recovery)
{
    PID controller(0, 1, 0);
    controller.setIntegralCap(3);

    const float saturated = controller.calculatePeriodic(10, 1000);
    zassert_within(saturated, 3.0f, 0.001f);
    const float sustained = controller.calculatePeriodic(10, 1000);
    zassert_within(sustained, 3.0f, 0.001f);

    // The first reversed interval averages +10 and -10.
    const float reversal = controller.calculatePeriodic(-10, 1000);
    zassert_within(reversal, 3.0f, 0.001f);
    const float negative = controller.calculatePeriodic(-10, 1000);
    zassert_within(negative, -3.0f, 0.001f);
}

ZTEST(pid, test_zero_interval_only_applies_proportional_gain)
{
    PID controller(1, 1, 1);

    const float output = controller.calculatePeriodic(4, 0);
    zassert_within(output, 4.0f, 0.001f);
    zassert_within(controller.iC, 0.0f, 0.001f);
    zassert_within(controller.dC, 0.0f, 0.001f);
}

ZTEST(pid, test_set_pid_preserves_history_and_reset_pid_clears_it)
{
    PID controller(0, 1, 0);

    const float initial = controller.calculatePeriodic(4, 1000);
    zassert_within(initial, 2.0f, 0.001f);

    controller.setPID(2, 1, 0);
    const float afterUpdate = controller.calculatePeriodic(4, 1000);
    zassert_within(afterUpdate, 14.0f, 0.001f);

    controller.resetPID(2, 1, 0);
    const float afterReset = controller.calculatePeriodic(4, 1000);
    zassert_within(afterReset, 10.0f, 0.001f);
}

ZTEST(pid, test_fractional_output_preserves_precision)
{
    PID controller(0.5f, 0, 0);

    const float positive = controller.calculatePeriodic(3, 100);
    zassert_within(positive, 1.5f, 0.001f);
    const float negative = controller.calculatePeriodic(-3, 100);
    zassert_within(negative, -1.5f, 0.001f);
}
