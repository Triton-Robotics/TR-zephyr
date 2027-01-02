cmake_minimum_required(VERSION 3.28.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(dji_motor_tests)

set(core ${CMAKE_CURRENT_SOURCE_DIR}/../../core)
target_include_directories(app PRIVATE ${core})
target_sources(app PRIVATE
    src/motor_test.cpp
    ${core}/util/motor/DJIMotor.cpp
    ${core}/util/motor/DJIMotorCAN.cpp
    ${core}/util/algorithms/PID.cpp
)
