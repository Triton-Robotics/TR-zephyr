cmake_minimum_required(VERSION 3.28.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(shooter_tests)

include(../fakeDrivers/drivers.cmake)
add_fake_motors()
set(core ${CMAKE_CURRENT_SOURCE_DIR}/../../core)
target_sources(app PRIVATE
    src/shooter_test.cpp
    ${core}/subsystems/ShooterSubsystem.cpp
    ${core}/subsystems/HeroShooterSubsystem.cpp
    ${core}/util/algorithms/general_functions.cpp
)
