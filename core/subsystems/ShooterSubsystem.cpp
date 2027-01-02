#include "ShooterSubsystem.h"
#include "util/motor/DJIMotor.h"
#include <util/algorithms/general_functions.h>

ShooterSubsystem::ShooterSubsystem(config cfg):
    flywheelL({
        cfg.can_device,
        cfg.flywheelL_id,
        cfg.canBus,
        M3508_FLYWHEEL,
        "Left Flywheel",
        cfg.flywheelL_PID
    }),
    flywheelR({
        cfg.can_device,
        cfg.flywheelR_id,
        cfg.canBus,
        M3508_FLYWHEEL,
        "Right Flywheel",
        cfg.flywheelR_PID
    }),
    indexer({
        cfg.can_device,
        cfg.indexer_id,
        cfg.canBus,
        M2006,
        "Indexer",
        cfg.indexer_PID_vel,
        cfg.indexer_PID_pos
    })
{
    // initialize all other vars
    shoot = OFF;
    shootReady = true;
    
    barrel_heat_limit = cfg.heat_limit;
    
    shooter_type = cfg.type;
    invert_flywheel = cfg.invert;
    shooter_time = Time::now();
    shooter_start_timer = Time::Point{};
}

void ShooterSubsystem::setFlywheels() {
    if (!invert_flywheel) {
            flywheelL.setSpeed(-FLYWHEEL_VELO);
            flywheelR.setSpeed(FLYWHEEL_VELO);
        }
    else {
            flywheelL.setSpeed(FLYWHEEL_VELO);
            flywheelR.setSpeed(-FLYWHEEL_VELO);
        }
}

void ShooterSubsystem::reverseFlywheels() {
    if (!invert_flywheel) {
            flywheelL.setSpeed(FLYWHEEL_VELO);
            flywheelR.setSpeed(-FLYWHEEL_VELO);
        }
    else {
            flywheelL.setSpeed(-FLYWHEEL_VELO);
            flywheelR.setSpeed(FLYWHEEL_VELO);
        }
}


void ShooterSubsystem::setState(ShootState shoot_state)
{
    shoot = shoot_state;
}

void ShooterSubsystem::periodic(int curr_heat, int heat_limit) 
{
    // // These first 3 if statements do dedicated unjamming at start up
    // if (shooter_start_timer == Time::Point{}) {
    //     shooter_start_timer = Time::now();
    // }
    // // My code is a lil funny but this statement runs after the 3rd if, it just "vomits" the ball out if stuck; I thought writing like this would make it slightly more optimized
    // const auto startupElapsed = Time::now() - shooter_start_timer;
    // if (startupElapsed > Time::Milliseconds{4000} && startupElapsed < Time::Milliseconds{5000}) {
    //     setFlywheels();
    //     return;
    // }
    // // For first 4 seconds, the flywheels reverse so that the ball backs up. Be aware that the head should face down.
    // // If the head is facing up the ball isn't vomited out, and could re-jam if you turn the head down w/o shooting first
    // else if (startupElapsed < Time::Milliseconds{4000}) {
    //     reverseFlywheels();
    //     return;
    // }

    barrel_heat = curr_heat;
    barrel_heat_limit = heat_limit;

    if (shoot == OFF) 
    {
        flywheelL.setSpeed(0);
        flywheelR.setSpeed(0);
        // flywheelL.setPower(0);
        // flywheelR.setPower(0);
        
        indexer.setPower(0);
        shootReady = true;
        shooter_time = Time::Point{};
    }
    else if (shoot == FLYWHEEL)
    {
        setFlywheels();

        indexer.pidSpeed.feedForward = 0;
        indexer.setSpeed(0);
        shootReady = true;
    }
    else if (shoot == SHOOT && shooter_type == BURST)
    {
        setFlywheels();
        
        if (!flywheelR.isConnected() || !flywheelL.isConnected() ||
            abs(flywheelR >> VELOCITY) < fabs(FLYWHEEL_VELO * 0.75) ||
            abs(flywheelL >> VELOCITY) < fabs(FLYWHEEL_VELO * 0.75)) {
            indexer.setPower(0);
            return;
        }

        // Set target position
        if (shootReady && (abs(flywheelR>>VELOCITY) > (FLYWHEEL_VELO - 500) && abs(flywheelL>>VELOCITY) > (FLYWHEEL_VELO - 500))) 
        {
            // heat limit
            if(barrel_heat_limit < 10 || barrel_heat < barrel_heat_limit - 40) {
                shootReady = false; // Cant shoot twice immediately

                shootTargetPosition = (8192 * M2006_GEAR_RATIO / 9 * NUM_BALLS_SHOT) + (indexer>>MULTITURNANGLE);
                backfeedPosition = (indexer>>MULTITURNANGLE) - (8192 * M2006_GEAR_RATIO / 9 * NUM_BALLS_SHOT);
            } else {
                // A blocked request must not reuse a previous burst's target.
                indexer.setPower(0);
                return;
            }
        }

        // TODO fix to 1 degree of error allowed (this is more than 1 degree)
        if (abs((indexer >> MULTITURNANGLE) - shootTargetPosition) <= 819)
        {
            shoot = FLYWHEEL; // Move to neutral state after shooting
        }
        else
        {

            // Preventative Backfeeding logic
            
            if ((fabs(float(indexer>>TORQUE) / 5596) > 1.65 && (abs((indexer >> MULTITURNANGLE) - shootTargetPosition) > int(8192/360)))) {
                printf("%.2f, %d BACKFEED TIME\n", fabs(static_cast<double>(indexer>>TORQUE) / 5596), abs((indexer >> MULTITURNANGLE) - shootTargetPosition));
                indexer.pidSpeed.feedForward = (-(indexer>>VELOCITY) / 4788.0) * 630 * 6; // todo what are these magic numbers?
                //indexer.setSpeed(-60 * M2006_GEAR_RATIO);
                indexer.setPosition(backfeedPosition);
                
                // Reversing flywheel direction to unjam 
                reverseFlywheels();

                // if (!jammed) {
                //     // First time entering — record the start time
                //     jamCurrTime = Time::now();
                //     jammed = 1;
                // }

                // // Check if 250ms have elapsed since we entered the jam state
                // if (Time::now() - jamCurrTime > Time::Milliseconds{250}) {
                //     jammed = 0;
                // }


            }

            indexer.pidSpeed.feedForward = (indexer >> VELOCITY) / 4788.0f * 630;
            indexer.setPosition(shootTargetPosition);
        }
    }
    else if (shoot == SHOOT && shooter_type == AUTO) 
    {
        if (!invert_flywheel) {
            flywheelL.setSpeed(-FLYWHEEL_VELO);
            flywheelR.setSpeed(FLYWHEEL_VELO);
        }
        else {
            flywheelL.setSpeed(FLYWHEEL_VELO);
            flywheelR.setSpeed(-FLYWHEEL_VELO);
        }

        if(barrel_heat_limit < 10 || barrel_heat < barrel_heat_limit - 30) {
            indexer.setSpeed(-5 * 16 * M2006_GEAR_RATIO);
        }
        else {
            indexer.setSpeed(0);
        }
    }
    else if (shoot == JAM || jammed) { // Dedicated Unjamming state
        if (!jammed) {
            // First time entering — record the start time
            printf("BACKFEED TIME\n");
            jamCurrTime = Time::now();
            jammed = 1;

            // Immediately reverse flywheels
            reverseFlywheels();
        }
        using namespace Time::Literals;
        const auto elapsed = Time::now() - jamCurrTime;
        if (elapsed < 150ms) {
            indexer.pidSpeed.feedForward = (-(indexer >> VELOCITY) / 4788.0f) * 630 * 6;
            //indexer.setSpeed(-60 * M2006_GEAR_RATIO);
            indexer.setPosition(backfeedPosition);
        } else if (elapsed > 150ms) {
            setFlywheels();
        }
        if (elapsed > 200ms) {
            jammed = 0;
        } 
    }

    shooter_time = Time::now();
}
