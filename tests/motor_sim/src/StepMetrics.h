#pragma once

#include <algorithm>
#include <cmath>
#include <optional>

namespace sim {
// One nonzero step, measured from the speed immediately before the change.
// Times are relative to the start of the step. Feedback samples end each interval.
class StepMetrics {
public:
    StepMetrics(double initial, double target, double tolerance, int commandLimit)
        : initial(initial), target(target), tolerance(tolerance), commandLimit(commandLimit) {}

    void add(double seconds, double actual, int command)
    {
        elapsed += seconds;
        const double progress = (actual - initial) / (target - initial);
        if (!tenPercent && progress >= 0.1) {
            tenPercent = elapsed;
        }
        if (!riseSeconds && progress >= 0.9) {
            riseSeconds = elapsed - *tenPercent;
        }
        overshootPercent = std::max(overshootPercent, 100 * (progress - 1));

        const double error = target - actual;
        integratedAbsErrorRad += std::abs(error) * seconds;
        if (std::abs(error) > tolerance) {
            settlingSeconds.reset();
            settledDuration = 0;
            settledError = 0;
        } else {
            if (!settlingSeconds) {
                settlingSeconds = elapsed;
            }
            settledDuration += seconds;
            settledError += error * seconds;
        }

        peakCommand = std::max(peakCommand, std::abs(command));
        if (std::abs(command) >= commandLimit) {
            saturatedSeconds += seconds;
        }
    }

    // Time-weighted signed bias over the final uninterrupted in-band samples.
    std::optional<double> steadyErrorRadS() const
    {
        if (!settlingSeconds) {
            return std::nullopt;
        }
        return settledError / settledDuration;
    }

    std::optional<double> riseSeconds;
    std::optional<double> settlingSeconds;
    double overshootPercent = 0;
    double integratedAbsErrorRad = 0;
    int peakCommand = 0;
    double saturatedSeconds = 0;

private:
    double initial;
    double target;
    double tolerance;
    int commandLimit;
    double elapsed = 0;
    std::optional<double> tenPercent;
    double settledDuration = 0;
    double settledError = 0;
};
} // namespace sim
