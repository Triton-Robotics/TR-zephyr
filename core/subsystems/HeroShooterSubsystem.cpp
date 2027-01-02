#include "HeroShooterSubsystem.h"
#include "util/motor/DJIMotor.h"

HeroShooterSubsystem::HeroShooterSubsystem(config cfg):
    flywheelL({
        cfg.top_can_device,
        cfg.flywheelL_id,
        cfg.canBusTopFeed,
        M3508_FLYWHEEL,
        "Left Flywheel",
        cfg.flywheelL_PID
    }),
    flywheelR({
        cfg.top_can_device,
        cfg.flywheelR_id,
        cfg.canBusTopFeed,
        M3508_FLYWHEEL,
        "Right Flywheel",
        cfg.flywheelR_PID
    }),
    indexer({
        cfg.indexer_can_device,
        cfg.indexer_id,
        cfg.canBusIndexer,
        M3508,
        "Indexer",
        cfg.indexer_PID_vel,
        cfg.indexer_PID_pos
    }),
    feeder({
        cfg.top_can_device,
        cfg.feeder_id,
        cfg.canBusTopFeed,
        M2006,
        "Feeder",
        cfg.feeder_PID
    })
{
    // initialize all other vars
    shoot = OFF;
    shootReady = true;

    barrel_heat_limit = cfg.heat_limit;
    invert_flywheel = cfg.invert;

    shooter_time = Time::now();
}


void HeroShooterSubsystem::setState(ShootState shoot_state)
{
    shoot = shoot_state;
}


void HeroShooterSubsystem::periodic(int curr_heat, int heat_limit) 
{
    barrel_heat = curr_heat;
    barrel_heat_limit = heat_limit;

    if (shoot == OFF) 
    {
        flywheelL.setSpeed(0);
        flywheelR.setSpeed(0);
        indexer.setPower(0);
        shootReady = true;
        shooter_time = Time::Point{};
        feeder.setSpeed(0);
    }
    else if (shoot == FLYWHEEL)
    {
        if (!invert_flywheel) {
            flywheelL.setSpeed(-HERO_FLYWHEEL_VELO);
            flywheelR.setSpeed(HERO_FLYWHEEL_VELO);
        }
        else {
            flywheelL.setSpeed(HERO_FLYWHEEL_VELO);
            flywheelR.setSpeed(-HERO_FLYWHEEL_VELO);
        }

        indexer.pidSpeed.feedForward = 0;
        indexer.setSpeed(0);
        shootReady = true;
        if(barrel_heat_limit < 10 || barrel_heat < barrel_heat_limit - 110) {
            shooter_time = Time::now();
        }
        feeder.setSpeed(0);
    }
    else if (shoot == SHOOT)
    {
        
        if (!invert_flywheel) {
            flywheelL.setSpeed(-HERO_FLYWHEEL_VELO);
            flywheelR.setSpeed(HERO_FLYWHEEL_VELO);
        }
        else {
            flywheelL.setSpeed(HERO_FLYWHEEL_VELO);
            flywheelR.setSpeed(-HERO_FLYWHEEL_VELO);
        }

        if (!flywheelR.isConnected() || !flywheelL.isConnected() ||
            abs(flywheelR >> VELOCITY) < fabs(HERO_FLYWHEEL_VELO * 0.75) ||
            abs(flywheelL >> VELOCITY) < fabs(HERO_FLYWHEEL_VELO * 0.75)) {
            feeder.setPower(0);
            indexer.setPower(0);
            return;
        }

        using namespace Time::Literals;
        const auto elapsed = std::chrono::duration_cast<Time::Milliseconds>(Time::now() - shooter_time);
        if (elapsed < 200ms) {
            feeder.setSpeed(7000);
        } else {
            feeder.setSpeed(0);
        }
        if (elapsed < 150ms) {
            indexer.setSpeed(6000);
        } else if (elapsed > 500ms && elapsed < 650ms) {
            indexer.setPower(-8000);
        } else {
            indexer.setPower(0);
        }
    }
}
