<<<<<<< HEAD
// #include "stm32f446xx.h"
=======
#include "subsystems/ChassisSubsystem.h"
>>>>>>> f94d5c0 (read motor data for graphing)
#include "subsystems/ShooterSubsystem.h"
#include <zephyr/drivers/i2c.h>
#include <stdio.h>
#include <util/communications/CANHandler.h>
#include <util/algorithms/PID.h>
#include <base_robot/BaseRobot.h>
#include <zephyr/dt-bindings/pwm/pwm.h>
#include <util/motor/DJIMotor.h>

// Devices from DT
const struct gpio_dt_spec led0_dev = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);
const struct gpio_dt_spec led1_dev = GPIO_DT_SPEC_GET(DT_ALIAS(led1), gpios);
const struct gpio_dt_spec led2_dev = GPIO_DT_SPEC_GET(DT_ALIAS(led2), gpios);
static const struct device *canbus2_dev = DEVICE_DT_GET(DT_NODELABEL(can2));
static const struct device *canbus1_dev = DEVICE_DT_GET(DT_NODELABEL(can1));


static const struct i2c_dt_spec imu_spec = I2C_DT_SPEC_GET(DT_NODELABEL(imu));
short constexpr MOTOR_ID = 7;
int constexpr SWAP_TIME = 1000;
int curr_time = 0;
short current_motor_power = 1000;

// DJIMotor::config motorConfig = {canbus1_dev, MOTOR_ID, CANHandler::CANBUS_2, M2006};
// DJIMotor motor(motorConfig);

DJIMotor::config indexerConfig = {
    canbus1_dev,
    MOTOR_ID,
    CANHandler::CANBUS_1,
    M2006,
    "indexer",
    {3.0, 0.001, 0.0},
    {0.032, 0.001, 0.0015}
};


DJIMotor indexer(indexerConfig);



IMU::EulerAngles imuAngles;

ISM330 imu_(imu_spec);
bool imu_initialized{false};

double AG[6];

void periodic() {
    imu_.mahonyUpdateIMU(200 / 1000.0);
    imuAngles = imu_.getImuAngles();
  
    // auto imuaccel = imu_.readAccel();
    
    // printk("Accel: %.2f, %.2f, %.2f\n", static_cast<double>(imuaccel.x), static_cast<double>(imuaccel.y), static_cast<double>(imuaccel.z));

    printf("%.2f, %.2f, %.2f\n", static_cast<double>(imuAngles.roll), static_cast<double>(imuAngles.pitch), static_cast<double>(imuAngles.yaw));
    DJIMotor::getCanHandler(CANHandler::CANBUS_1)->readAllCan();
    indexer.setPower(1000);

    // if(curr_time > SWAP_TIME) {
    //     motor.setPower(current_motor_power);
    //     current_motor_power *= -1;
    //     DJIMotor::sendValues(true);
    //     curr_time = 0;
    //     printf("current time is : %d, swapping power to %d\n", curr_time, current_motor_power);

    // } else {
    //     curr_time += 200;
    //     // printf("current time is : %d\n", curr_time);
    // }
constexpr double TICKS_PER_SLOT = static_cast<double>(TICKS_PER_ROTATION * (M2006_GEAR_RATIO) / NUM_INDEXER_SLOTS * NUM_BALLS_SHOT);

int target;
float INDEXER_ANGLE = -1.0f;
float INDEXER_SPEED = -1.0f;
float INDEXER_TORQUE = -1.0f;
float INDEXER_POWEROUT = -1.0f;
double start_angle = -1.0;

void updateOzone() {
    double ticks_from_start = static_cast<double>(indexer >> MULTITURNANGLE) - start_angle;
    INDEXER_ANGLE = ticks_from_start / TICKS_PER_OUTPUT_REV * 360.0;  // degrees
    INDEXER_SPEED = indexer.getData(VELOCITY) / M2006_GEAR_RATIO; // rad/s
    INDEXER_TORQUE = indexer.getData(TORQUE);
    INDEXER_POWEROUT = indexer.getData(POWEROUT);
}

void periodic(const uint64_t dt_us) {
    // indexer.setSpeed(200);
    indexer.setPosition(target);
    // indexer.setPower(500);

    updateOzone();
}

int main(void)
{
    printk("HELLO\n");

    uint64_t loop_clock_us = now_us();
    uint64_t prev_loop_time_us = loop_clock_us;

    uint64_t main_loop_dt_ms = 2;

    if (device_is_ready(imu_spec.bus)) {
        printk("IMU device is ready\n");
    } else {
        printk("IMU device is not ready\n");
    }

    i2c_recover_bus(imu_spec.bus);
    imu_.begin(0.9, 0);
    
    DJIMotor::setCanHandlers();
    DJIMotor::getCanHandler(CANHandler::CANBUS_1)->registerCallback(
    0x201, 0x208, DJIMotor::getCanOneFeedback);
    DJIMotor::setCanHandlers();

    CANHandler *can1 = DJIMotor::getCanHandler(CANHandler::CANBUS_1);
    CANHandler *can2 = DJIMotor::getCanHandler(CANHandler::CANBUS_2);
    if (can1) can1->registerCallback(0x201, 0x208, DJIMotor::getCanOneFeedback);
    if (can2) can2->registerCallback(0x201, 0x208, DJIMotor::getCanTwoFeedback);

    // enum can_state st; struct can_bus_err_cnt cnt;
    // can_get_state(canbus1_dev, &st, &cnt);
    // printf("can1 state=%d tx_err=%u rx_err=%u\n", st, cnt.tx_err_cnt, cnt.rx_err_cnt);

    uint64_t wait_start = now_us();
    while (now_us() - wait_start < 500000) { // 500 ms
        if (can1) can1->readAllCan();
        if (can2) can2->readAllCan();
        k_sleep(K_MSEC(5));
    }


    start_angle = indexer >> MULTITURNANGLE;

    INDEXER_ANGLE = 0;
    target = static_cast<int>(start_angle + (TICKS_PER_SLOT * NUM_BALLS_SHOT));

    indexer.setPower(0);
    // indexer.printAngle = true;

    uint64_t startTime = now_us();

    printf("warmup angle=%d\n", (int)(indexer >> MULTITURNANGLE));

    while (true) {
        // printk("CAN RX queue: %d / 128\n", can1->rxQueueDepth());
        loop_clock_us = now_us();

        if (loop_clock_us - startTime > 10e6) {
            indexer.setPower(0.0f);
            DJIMotor::sendValues(false);
            updateOzone();
            // printf("stopped motor\n");
            continue;
        }

        if ((loop_clock_us - prev_loop_time_us) / 1000 >= main_loop_dt_ms) {
            periodic(loop_clock_us - prev_loop_time_us);
            prev_loop_time_us = loop_clock_us;

            // Motor updates
            DJIMotor::sendValues();
        }

        if (can1) can1->readAllCan();
        if (can2) can2->readAllCan();

        k_sleep(K_MSEC(10));
    }
}