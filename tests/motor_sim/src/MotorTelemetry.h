#pragma once

#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <string>

namespace sim {
struct MotorSample {
    double startSeconds;
    double endSeconds;
    bool enabled;
    float targetRadS;
    float actualRadS;
    int rotorRpm;
    int command;
    int encoderTicks;
};

// native_sim uses host libc. Stream one run at a time without retaining history.
class MotorTelemetry {
public:
    explicit MotorTelemetry(const char *filename)
    {
        const char *directory = std::getenv("MOTOR_SIM_CSV_DIR");
        if (directory && *directory) {
            csv.open(std::string(directory) + "/" + filename);
            csv << "start_s,end_s,enabled,target_rad_s,actual_rad_s,rotor_rpm,"
                   "command,encoder_ticks,error_rad_s\n"
                << std::setprecision(12);
        }
    }

    bool recording() const { return csv.is_open(); }

    void record(const MotorSample &sample)
    {
        csv << sample.startSeconds << ',' << sample.endSeconds << ',' << sample.enabled
            << ',' << sample.targetRadS << ',' << sample.actualRadS << ',' << sample.rotorRpm
            << ',' << sample.command << ',' << sample.encoderTicks << ','
            << sample.targetRadS - sample.actualRadS << '\n';
    }

    // Surface open, write and final flush errors to the caller.
    bool finish()
    {
        if (recording()) {
            csv.close();
        }
        return !csv.fail();
    }

private:
    std::ofstream csv;
};
} // namespace sim
