#pragma once

#include <cassert>
#include <cmath>

namespace sim {
// Rotor speed follows tau * d(rpm)/dt + rpm = gain * command.
// Keep fractional revolutions until the ESC samples the encoder.
class FirstOrderMotor {
public:
    struct Parameters {
        double rpmPerCommand;
        double timeConstantSeconds;
    };

    explicit FirstOrderMotor(Parameters parameters) : params(parameters)
    {
        assert(params.timeConstantSeconds > 0.0);
    }

    void advance(double command, double seconds)
    {
        assert(seconds >= 0.0);
        // Exact speed and its integral for a command held over this interval.
        const double target = params.rpmPerCommand * command;
        const double tau = params.timeConstantSeconds;
        const double delta = (target - rpm_) * -std::expm1(-seconds / tau);
        turns_ += (target * seconds - tau * delta) / 60.0;
        rpm_ += delta;
    }

    double rpm() const { return rpm_; }
    double turns() const { return turns_; }

private:
    Parameters params;
    double rpm_ = 0.0;
    double turns_ = 0.0;
};
} // namespace sim
