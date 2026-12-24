#pragma once

#include <util/algorithms/PID.h>
#include <util/communications/CANHandler.h>
#include <util/motor/DJIMotor.h>
#include "Subsystem.h"

// Constants
constexpr int NUM_BALLS_SHOT = 3;
constexpr int FLYWHEEL_VELO = 550;
constexpr int HERO_FLYWHEEL_VELO = 450;

// enum for states
enum ShootState {OFF, FLYWHEEL, SHOOT, JAM};

//Todo give the feeder states more meaningful names 
enum FeederState {Feed1, Feed2, Feed3}; // enum for the different possible feeder states

// struct for config
class ShooterSubsystem : public Subsystem
{
public:
    enum ShooterType {BURST, AUTO};

    struct config
    {
        const struct device *can_device;
        CANHandler::CANBus canBus;
        
        ShooterType type;
        int heat_limit;

        short flywheelL_id;
        short flywheelR_id;
        short indexer_id;
        short feeder_id;

        PID::config flywheelL_PID;
        PID::config flywheelR_PID;
        PID::config indexer_PID_vel;
        PID::config indexer_PID_pos;
        PID::config feeder_PID_vel;
        PID::config feeder_PID_pos;
        

        bool invert = false;
    };

    ShooterSubsystem(config configuration);
    
    void setShooterState(ShootState shoot_state);
    
    void setFeederState(FeederState feeder_state);

    void updateFeeder();

    void periodic(int curr_heat, int heat_limit);

    float getIndexerPower();
    float getIndexerVelocity();

private:
    unsigned long shooter_time;
    unsigned long shooter_start_timer;
    bool invert_flywheel;

    DJIMotor flywheelL, flywheelR, indexer, feeder;

    ShootState shoot;
    FeederState feed;
    ShooterType shooter_type;
    
    int barrel_heat;
    int barrel_heat_limit;
    bool shootReady;

    int shootTargetPosition;
    int backfeedPosition;

    int feederHome = 0;
    bool feederHomed = false;
    int feederMovesLeft = 0;

    int jammed;
    int jamCurrTime;

    void setFlywheels();
    void reverseFlywheels();
};
