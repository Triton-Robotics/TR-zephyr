cmake_minimum_required(VERSION 3.28.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(chassis_tests)

include(../fakeDrivers/drivers.cmake)
add_fake_motors()
set(core ${CMAKE_CURRENT_SOURCE_DIR}/../../core)
# MA4::getEncoderYawPosition has an unused duty_raw local. Keep Twister's
# warnings-as-errors enabled for the chassis and all other test sources.
set_source_files_properties(${core}/util/peripherals/encoder/MA4.cpp
    PROPERTIES COMPILE_OPTIONS -Wno-unused-variable)
target_sources(app PRIVATE
    src/chassis_test.cpp
    ${core}/subsystems/ChassisSubsystem.cpp
    ${core}/util/algorithms/general_functions.cpp
    ${core}/util/peripherals/encoder/MA4.cpp
)
