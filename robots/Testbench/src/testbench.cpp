// #include "stm32f446xx.h"
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <stdio.h>
#include <util/communications/DJIRemote2.h>
#include <util/communications/CANHandler.h>
#include <util/communications/jetson/Jetson.h>
#include <util/peripherals/imu/ISM330.h>
#include <util/algorithms/PID.h>
#include <base_robot/BaseRobot.h>
#include <zephyr/dt-bindings/pwm/pwm.h>



// Devices from DT
const struct gpio_dt_spec led0_dev = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);
const struct gpio_dt_spec led1_dev = GPIO_DT_SPEC_GET(DT_ALIAS(led1), gpios);
const struct gpio_dt_spec led2_dev = GPIO_DT_SPEC_GET(DT_ALIAS(led2), gpios);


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
    {2.7, 0.001, 0},
    {0.1, 0, 0.001}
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
}

int main(void)
{
    printk("HELLO\n");


    if (device_is_ready(imu_spec.bus)) {
        printk("IMU device is ready\n");
    } else {
        printk("IMU device is not ready\n");
    }
    printk("CANBUS 1 device is ready\n");

    i2c_recover_bus(imu_spec.bus);
    imu_.begin(0.9, 0);
    
    DJIMotor::setCanHandlers();
    DJIMotor::getCanHandler(CANHandler::CANBUS_1)->registerCallback(
    0x201, 0x208, DJIMotor::getCanOneFeedback);


    while (true) {
        periodic();
        k_sleep(K_MSEC(200));
    }
}
