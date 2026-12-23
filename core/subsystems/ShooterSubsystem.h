#pragma once

#include <util/algorithms/PID.h>
#include <util/communications/CANHandler.h>
#include <util/motor/DJIMotor.h>
#include "Subsystem.h"

// Constants
constexpr int NUM_BALLS_SHOT = 3;
constexpr int FLYWHEEL_VELO = 550;
constexpr int HERO_FLYWHEEL_VELO = 450;

// Based off indexer magic numbers in infantry.cpp
constexpr float FEEDER_TICKS_PER_DEG = 8192 * M2006_GEAR_RATIO / 360;
constexpr int FEEDER_OFFSETS[3] = {0,
                                   static_cast<int>(90 * FEEDER_TICKS_PER_DEG),
                                   static_cast<int>(180 * FEEDER_TICKS_PER_DEG)};
constexpr int FEEDER_MOVES_PER_BURST = 3 * 3; 
constexpr int FEEDER_TOLERANCE = static_cast<int>(FEEDER_TICKS_PER_DEG); 


int feederHome = 0;
int feederHomed = false;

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

    void moveFeederPosition(FeederState feeder_state);

    void singleBurst(FeederState feeder_state);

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

    int feederTargetPosition;
    

    int jammed;
    int jamCurrTime;

    void setFlywheels();
    void reverseFlywheels();
};
