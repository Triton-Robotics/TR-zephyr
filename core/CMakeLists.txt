# Explicitly name it because otherwise Zephyr appends _ to the beginning because we're up a level on the directory
zephyr_library_named(core)
# Keep strict warnings on core while treating Zephyr headers as system headers.
target_include_directories(core SYSTEM PRIVATE
    ${ZEPHYR_BASE}/include
    ${PROJECT_BINARY_DIR}/zephyr/include/generated
)
target_compile_options(core PRIVATE
    -Wall
    -Wextra
    -Wshadow
    -Wconversion
    -Wsign-conversion
    -Wdouble-promotion
    -Wformat=2
    )
target_link_libraries(core PRIVATE kernel)
add_dependencies(core zephyr_generated_headers)
zephyr_library_sources(
    # Algo Section
    util/algorithms/general_functions.cpp
    util/algorithms/PID.cpp
    util/algorithms/mbedMutex.cpp

    # Comms Section
    util/communications/CANHandler.h
    util/communications/DJIRemote2.cpp
    util/communications/ui/ui_g.cpp
    
    util/communications/referee/ref_serial.cpp
    util/communications/referee/crc.cpp
    util/communications/serialBase.cpp
    util/communications/DMAUart.cpp
    
    util/communications/jetson/Jetson.cpp
    
    # Misc Util
    util/motor/DJIMotor.cpp
    util/motor/DJIMotorCAN.cpp
    util/peripherals/imu/ISM330.cpp
    util/peripherals/encoder/MA4.cpp

    # Subsystems
    subsystems/ChassisSubsystem.cpp
    subsystems/TurretSubsystem.cpp
    subsystems/ShooterSubsystem.cpp
    subsystems/HeroShooterSubsystem.cpp

)
zephyr_library_include_directories(
    .
    util/algorithms
    util/communications
    util/motor
    util/peripherals
    subsystems
)
