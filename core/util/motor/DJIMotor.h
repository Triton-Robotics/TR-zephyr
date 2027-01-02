#pragma once
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include "util/algorithms/PID.h"
#include "util/algorithms/Time.h"
#include "util/algorithms/general_functions.h"
#include "util/communications/CANHandler.h"
#include <cmath>
#include <string>
#include <optional>

constexpr float M3508_GEAR_RATIO = 3591.0f / 187.0f;
constexpr float M2006_GEAR_RATIO = 36.0f;

constexpr int TICKS_REVOLUTION = 8192;
constexpr Time::Milliseconds MOTOR_FEEDBACK_TIMEOUT{400};
constexpr int CAN_HANDLER_NUMBER = 2;

constexpr int INT16_T_MAX = 32767;
constexpr int INT15_T_MAX = 16383;

enum motorDataType {
    ANGLE,
    VELOCITY,
    TORQUE,
    TEMPERATURE,
    MULTITURNANGLE,
    POWEROUT,
    VALUE,
    ANGLE_RAW,
    VELOCITY_RAW
};


//keep in mind that in the constructor, this is only used to
//set the default pid values and gear ratio. The motorType will
//be changed to STANDARD, because that's what the code uses.

enum motorType {
    NONE = 0,
    STANDARD = 1,       //identifier for all motors that use the standard can protocol, used by the C610 and C620
    GM6020 = 2,
    M3508 = 3,
    M2006 = 4,
    M3508_FLYWHEEL = 5,
};

class DJIMotor {
public:
    enum motorMoveMode{
        OFF,
        POS,
        SPD,
        POW,
        ERR
    };

    struct config
    {
        const struct device *can_dev; 
        short motorID;
        CANHandler::CANBus canBus; 
        motorType type = STANDARD;
        std::string name = "NO_NAME";
        PID::config vel_cfg;
        PID::config pos_cfg = PID::config{0,0,0, 0, 0};
    };


    static int motorCount;
    static bool initializedWarning;
    std::string name = "NO_NAME";
    int16_t powerOut = 0;

    PID pidSpeed;
    PID pidPosition;

    int multiTurn = 0;
    int outputCap = INT16_T_MAX;
    bool useAbsEncoder = false; // false for everything except gm6020s
    bool printAngle = false;

    motorType type = NONE;


    explicit DJIMotor(bool isErroneousMotor = false);
    DJIMotor(short motorID, CANHandler::CANBus canBus, motorType type = STANDARD, const std::string& name = "NO_NAME");
    DJIMotor(config cfg);
    ~DJIMotor();

    static int calculateDeltaPhase(int target, int current, int max = TICKS_REVOLUTION);
    static float calculateDeltaPhase(float target, float current, float max);

    // Initializes the buses and installs feedback callbacks once.
    static void setCanHandlers(const device *first = nullptr, const device *second = nullptr);
    static CANHandler* getCanHandler(CANHandler::CANBus bus);
    static void getCanOneFeedback(const can_frame *frame);
    static void getCanTwoFeedback(const can_frame *frame);

    static void sendValues(bool debug = false);

    float getData(motorDataType data);
    // Rebase ANGLE and MULTITURNANGLE at the latest sample, preserving raw feedback.
    void zeroTicks();

    inline void setMotorOutput(int val, motorMoveMode mod)
    {
        value = val;
        mode = mod;
    }

    inline void setPower(int power)
    {
        value = (float)power;
        mode = POW;
        powerOut = power;
    }

    inline void setSpeed(float speed){
        value = speed;
        mode = SPD;
    }

    inline void setPosition(float position){
        value = position;
        mode = POS;
    }

    inline motorMoveMode getMode(){
        return mode;
    }

    __attribute__((unused)) inline bool isConnected() const {
        return timeOfLastFeedback && Time::now() - *timeOfLastFeedback <= MOTOR_FEEDBACK_TIMEOUT;
    }

    inline int operator>>(motorDataType data)                                                       { return getData(data); }
    DJIMotor(const DJIMotor&) = delete;
    DJIMotor& operator=(const DJIMotor&) = delete;


    inline void setPositionPID(float kP, float kI, float kD)                                        { pidPosition.setPID(kP, kI, kD); }
    inline void setPositionIntegralCap(double cap)                                                  { pidPosition.setIntegralCap((float)cap); }
    inline void setPositionOutputCap(double cap)                                                    { pidPosition.setOutputCap((float)cap); }

    inline void setSpeedPID(float kP, float kI, float kD)                                           { pidSpeed.setPID(kP, kI, kD); }
    inline void setSpeedIntegralCap(float cap)                                                     { pidSpeed.setIntegralCap((float)cap); }
    inline void setSpeedDerivativeCap(double cap)                                                   { pidSpeed.setDerivativeCap((float)cap); }
    inline void setSpeedOutputCap(double cap)                                                       { pidSpeed.setOutputCap((float)cap); }

    inline float calculateSpeedPID(float desired, float current, float dt)                               { return pidSpeed.calculate(desired, current, dt); }
    inline float calculatePositionPID(float desired, float current, float dt)                            { return pidSpeed.calculate(pidPosition.calculate(desired, current, dt), getData(VELOCITY), dt); }
    inline float calculatePeriodicPosition(float dE, float dt)                                       { return pidSpeed.calculate(pidPosition.calculatePeriodic(dE, dt), getData(VELOCITY), dt); }

private:
    bool registerMotor(short id, CANHandler::CANBus bus);
    void unregisterMotor();
    CANHandler::CANBus canBus = CANHandler::NOBUS;

    void static getCanFeedback(CANHandler::CANBus bus, const can_frame& frame);

    short canID_0 = -1;         // Zero-based bus slot, including the GM6020 offset
    short motorID_0 = -1;       // Physical motor ID minus one
    motorMoveMode mode = OFF;   // mode of the motor

    //  angle | velocity | torque | temperature
    int16_t motorData[4] = {};
    float value = 0;

    int tickOffset = 0;
#ifdef CONFIG_CAN_RX_TIMESTAMP
    uint16_t lastRxTimestamp = 0;
#endif
    std::optional<Time::Point> timeOfLastFeedback;
    Time::Point timeOfLastPID{};

    void updateMultiTurn(int angle, int rpm, Time::SecondsF elapsed);
    void setOutput(Time::Point now);
};
