cmake_minimum_required(VERSION 3.28.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(pid_tests)

set(algorithms_dir ${CMAKE_CURRENT_SOURCE_DIR}/../../core/util/algorithms)
target_include_directories(app PRIVATE ${algorithms_dir})
target_sources(app PRIVATE
    src/pidtest.cpp
    ${algorithms_dir}/PID.cpp
)
