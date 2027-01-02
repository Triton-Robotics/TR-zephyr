#include "DJIMotor.h"
#include <algorithm>

int DJIMotor::motorCount = 0;
bool DJIMotor::initializedWarning = false;

DJIMotor::DJIMotor(bool isErroneousMotor) : mode(isErroneousMotor ? ERR : OFF) {}

DJIMotor::DJIMotor(short motorID, CANHandler::CANBus canBus, motorType type,
                   const std::string &name) {
    this->type = type;
    this->name = name;
    useAbsEncoder = type == GM6020;
    if (!registerMotor(motorID, canBus)) {
        mode = ERR;
    }
}

DJIMotor::DJIMotor(config cfg)
    : DJIMotor(cfg.motorID, cfg.canBus, cfg.type, cfg.name) {
    pidSpeed = PID(cfg.vel_cfg);
    pidPosition = PID(cfg.pos_cfg);
}

DJIMotor::~DJIMotor() {
    unregisterMotor();
}

void DJIMotor::setOutput(Time::Point now) {
    // The PID API still accepts elapsed milliseconds.
    const float dt = std::chrono::duration<float, std::milli>(now - timeOfLastPID).count();

    if (mode == SPD)
        powerOut = (short) calculateSpeedPID(value, getData(VELOCITY), dt);

    else if (mode == POS)
        if (!useAbsEncoder)
            powerOut = (short) calculatePositionPID(value, getData(MULTITURNANGLE), dt);

        else
            powerOut = (short) calculatePeriodicPosition(
                static_cast<float>(calculateDeltaPhase(value, getData(ANGLE))),
                dt);

    else if (mode == POW)
        powerOut = (short) value;

    else if (mode == OFF)
        powerOut = 0;

    else
        printf("[ERROR] THIS IS AN ERRONEOUS MOTOR. ON BUS [%d] MOTOR [%d], "
               "\"%s\". YOU WILL HAVE ERRORS.\n. DO NOT ATTEMPT TO SEND IT "
               "DATA, DO NOT PASS GO, DO NOT COLLECT $200, FIX THIS!\n",
               canBus + 1, motorID_0 + 1, name.c_str());

    if (type == M3508_FLYWHEEL || type == M3508 || type == M2006) {
        if (powerOut > outputCap || powerOut > INT15_T_MAX)
            powerOut = (short) std::min(outputCap, INT15_T_MAX);

        else if (powerOut < -outputCap || powerOut < -INT15_T_MAX)
            powerOut = (short) std::max(-outputCap, -INT15_T_MAX);

    } else {
        if (powerOut > outputCap || powerOut > INT16_T_MAX)
            powerOut = (short) std::min(outputCap, INT16_T_MAX);

        else if (powerOut < -outputCap || powerOut < -INT16_T_MAX)
            powerOut = (short) std::max(-outputCap, -INT16_T_MAX);
    }

    this->powerOut = static_cast<int16_t>(powerOut);
    timeOfLastPID = now;
}

void DJIMotor::updateMultiTurn(int angle, int rpm, Time::SecondsF elapsed) {
    if (!timeOfLastFeedback) {
        return; // The first sample establishes the starting position.
    }

    int delta = calculateDeltaPhase(angle, motorData[ANGLE]);
    const int rpmSum = motorData[VELOCITY] + rpm;
    if (elapsed.count() > 0 && rpmSum != 0) {
        // Select the whole-turn count nearest the trapezoidal velocity estimate.
        // The encoder still supplies every fractional turn, so RPM errors don't accumulate.
        const float predictedTurns = static_cast<float>(rpmSum) * elapsed.count() / 120.0f;
        const float measuredTurns = static_cast<float>(delta) / TICKS_REVOLUTION;
        delta += static_cast<int>(std::round(predictedTurns - measuredTurns)) * TICKS_REVOLUTION;
    } else if (abs(delta) == TICKS_REVOLUTION / 2 && rpmSum != 0) {
        delta = rpmSum < 0 ? -abs(delta) : abs(delta);
    }
    multiTurn += delta;
}

void DJIMotor::zeroTicks() {
    tickOffset = motorData[ANGLE];
    multiTurn = 0;
}

float DJIMotor::getData(motorDataType data) {
    if (data == ANGLE_RAW)
        return motorData[ANGLE];
    if (data == VELOCITY_RAW)
        return motorData[VELOCITY];
    if (data == ANGLE)
        return static_cast<float>((motorData[ANGLE] - tickOffset + TICKS_REVOLUTION) % TICKS_REVOLUTION);
    if (data <= 3) {
        if (data == VELOCITY && type == M3508) {
            return ((float)(motorData[data]) / M3508_GEAR_RATIO) * 2 * PI / 60;
        }
        else if (data == VELOCITY) {
            return (float)(motorData[data]) * 2 * PI / 60;
        }
        return (float)(motorData[data]);
    }

    else if (data == MULTITURNANGLE)
        return (float)multiTurn;

    else if (data == POWEROUT)
        return (float)powerOut;

    else if (data == VALUE)
        return (float)value;

    return 0;
}

int DJIMotor::calculateDeltaPhase(int target, int current, int max) {
    target %= max;

    int deltaPhase = target - current;

    if (abs(deltaPhase) > max / 2) {
        if (deltaPhase > 0)
            deltaPhase -= max;
        else
            deltaPhase += max;
    }
    return deltaPhase;
}

float DJIMotor::calculateDeltaPhase(float target, float current, float max) {
    // target %= max;

    float deltaPhase = target - current;

    if (fabsf(deltaPhase) > max / 2) {
        if (deltaPhase > 0)
            deltaPhase -= max;

        else
            deltaPhase += max;
    }
    return deltaPhase;
}
