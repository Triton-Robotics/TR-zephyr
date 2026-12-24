#include "ShooterSubsystem.h"
#include "util/motor/DJIMotor.h"
#include <util/algorithms/general_functions.h>

// Based off indexer magic numbers
constexpr float FEEDER_TICKS_PER_DEG = 8192 * M2006_GEAR_RATIO / 360;
constexpr int FEEDER_OFFSETS[3] = {0, static_cast<int>(90 * FEEDER_TICKS_PER_DEG), static_cast<int>(180 * FEEDER_TICKS_PER_DEG)};
constexpr int FEEDER_MOVES_PER_BURST = 3*3; 
constexpr int FEEDER_TOLERANCE = static_cast<int>(FEEDER_TICKS_PER_DEG); 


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
    }),
    feeder({
        cfg.can_device,
        cfg.feeder_id,
        cfg.canBus,
        M2006,
        "Feeder",
        cfg.feeder_PID_vel,
        cfg.feeder_PID_pos
    })
{
    // initialize all other vars
    shoot = OFF;
    shootReady = true;
    
    barrel_heat_limit = cfg.heat_limit;
    
    shooter_type = cfg.type;
    invert_flywheel = cfg.invert;
    feed = Feed1;
    shooter_time = now_us();
    shooter_start_timer = 0;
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

float ShooterSubsystem::getIndexerPower() {
    return indexer.getData(POWEROUT);
}

float ShooterSubsystem::getIndexerVelocity() {
    return indexer.getData(VELOCITY);
}


void ShooterSubsystem::setShooterState(ShootState shoot_state)
{
    shoot = shoot_state;
}

void ShooterSubsystem::setFeederState(FeederState feeder_state){
    feed = feeder_state;
}

/**
 * Updates the feeder position based on the current feeder state.
 * Ensures the feeder is homed before attempting to move.
 */
void ShooterSubsystem::updateFeeder(){
    if (!feederHomed) {
        return;
    }

    int target = feederHome + FEEDER_OFFSETS[feed];
    if (feederMovesLeft > 0 && abs((feeder >> MULTITURNANGLE) - target) <= FEEDER_TOLERANCE) {
        if (--feederMovesLeft > 0) {
            feed = static_cast<FeederState>((feed + 1) % 3);
        }
    }
    feeder.setPosition(feederHome + FEEDER_OFFSETS[feed]);
}


void ShooterSubsystem::periodic(int curr_heat, int heat_limit) 
{
    // // These first 3 if statements do dedicated unjamming at start up
    // if (shooter_start_timer == 0) {
    //     shooter_start_timer = now_us();
    // }
    // // My code is a lil funny but this statement runs after the 3rd if, it just "vomits" the ball out if stuck; I thought writing like this would make it slightly more optimized
    // if ((now_us() - shooter_start_timer) > 4000000 && (now_us() - shooter_start_timer) < 5000000) { // For first 4 seconds, reverse flywheels to prevent jamming
    //     setFlywheels();
    //     return;
    // }
    // // For first 4 seconds, the flywheels reverse so that the ball backs up. Be aware that the head should face down.
    // // If the head is facing up the ball isn't vomited out, and could re-jam if you turn the head down w/o shooting first
    // else if ((now_us() - shooter_start_timer) < 4000000) { 
    //     reverseFlywheels();
    //     return;
    // }

    barrel_heat = curr_heat;
    barrel_heat_limit = heat_limit;

    // Runs before the branches below so the early flywheel return can't skip it
    updateFeeder();

    if (shoot == OFF) 
    {
        flywheelL.setSpeed(0);
        flywheelR.setSpeed(0);
        // flywheelL.setPower(0);
        // flywheelR.setPower(0);       
        setFlywheels();
        
        indexer.setPower(500);
        shootReady = true;
        shooter_time = 0;
        setFeederState(Feed1);
        feederMovesLeft = 0;
    }
    else if (shoot == FLYWHEEL)
    {
        setFlywheels();

        indexer.pidSpeed.feedForward = 0;
        indexer.setPower(400);
        shootReady = true;
    }
    else if (shoot == SHOOT && shooter_type == BURST)
    {
        setFlywheels();
        
        if (abs(flywheelR >> VELOCITY) < fabs(FLYWHEEL_VELO * 0.75) || abs(flywheelL >> VELOCITY) < fabs(FLYWHEEL_VELO * 0.75)) {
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

                // Feeder must be resting at position 1 the first time this runs
                if (!feederHomed) {
                    feederHome = feeder >> MULTITURNANGLE;
                    feederHomed = true;
                }
                if (feederMovesLeft == 0) {
                    feed = Feed2;
                    feederMovesLeft = FEEDER_MOVES_PER_BURST;
                }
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
                //     jamCurrTime = now_us();
                //     jammed = 1;
                // }

                // // Check if 250ms have elapsed since we entered the jam state
                // if (now_us() - jamCurrTime > 250000) {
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
            jamCurrTime = now_us();
            jammed = 1;

            // Immediately reverse flywheels
            reverseFlywheels();
        }
        if (now_us() - jamCurrTime < 150000) { //Reverse Indexer for 150ms 
                indexer.pidSpeed.feedForward = (-(indexer>>VELOCITY) / 4788.0f) * 630 * 6; 
                //indexer.setSpeed(-60 * M2006_GEAR_RATIO);
                indexer.setPosition(backfeedPosition);
            }
                
        else if (now_us() - jamCurrTime > 150000) { // After 150ms, reset flywheel
            setFlywheels();
                }
        if (now_us() - jamCurrTime > 200000) { // After 200ms, go back to normal
            jammed = 0;
        } 
    }

    shooter_time = now_us();
}