cmake_minimum_required(VERSION 3.16)
project(mti7driver CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_library(mti7driver STATIC
    imu.cpp
    sensorworker.cpp
    udpworker.cpp
)

target_include_directories(mti7driver PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(mti7driver PUBLIC pthread)
