cmake_minimum_required(VERSION 3.28.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(turret_tests)

include(../fakeDrivers/drivers.cmake)
add_fake_motors()
set(core ${CMAKE_CURRENT_SOURCE_DIR}/../../core)
# The production pitch loop computes des_pitch_power but never uses it.
set_source_files_properties(${core}/subsystems/TurretSubsystem.cpp
    PROPERTIES COMPILE_OPTIONS -Wno-unused-variable)
target_sources(app PRIVATE
    src/turret_test.cpp
    ${core}/subsystems/TurretSubsystem.cpp
    ${core}/util/algorithms/general_functions.cpp
)
