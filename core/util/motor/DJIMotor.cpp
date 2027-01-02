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

void DJIMotor::updateMultiTurn() {
    // Preserve the existing low-speed threshold and high-speed direction rules.
    constexpr int threshold = 3000;
    constexpr int lastTick = TICKS_REVOLUTION - 1;
    const int angle = motorData[ANGLE];
    const int delta = angle - lastMotorAngle;
    const int speed = static_cast<int>(getData(VELOCITY));
    if (abs(speed) < 100) {
        if (angle > lastTick - threshold && lastMotorAngle < threshold)
            multiTurn -= delta - lastTick;
        else if (angle < threshold && lastMotorAngle > lastTick - threshold)
            multiTurn += delta + lastTick;
        else
            multiTurn += delta;
    } else if (speed < 0 && delta > 0) {
        multiTurn += delta - lastTick;
    } else if (speed > 0 && delta < 0) {
        multiTurn += delta + lastTick;
    } else {
        multiTurn += delta;
    }
    lastMotorAngle = angle;
}

float DJIMotor::getData(motorDataType data) {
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
