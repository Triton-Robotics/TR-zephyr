cmake_minimum_required(VERSION 3.28.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(m3508_sim)

include(../fakeDrivers/drivers.cmake)
add_fake_motors()
target_sources(app PRIVATE src/motor_sim_test.cpp)
