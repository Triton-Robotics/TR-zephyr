# Include after project() in a native_sim Ztest app.
target_include_directories(app PRIVATE ${CMAKE_CURRENT_LIST_DIR} ${CMAKE_CURRENT_LIST_DIR}/../../core)
target_sources(app PRIVATE ${CMAKE_CURRENT_LIST_DIR}/FakeCAN.cpp)

function(add_fake_motors)
    set(core ${CMAKE_CURRENT_FUNCTION_LIST_DIR}/../../core)
    target_sources(app PRIVATE
        ${CMAKE_CURRENT_FUNCTION_LIST_DIR}/FakeMotor.cpp
        ${core}/util/motor/DJIMotor.cpp
        ${core}/util/motor/DJIMotorCAN.cpp
        ${core}/util/algorithms/PID.cpp
    )
endfunction()
