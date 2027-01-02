cmake_minimum_required(VERSION 3.28.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(can_tests)

include(../fakeDrivers/drivers.cmake)
target_sources(app PRIVATE src/can_test.cpp)
