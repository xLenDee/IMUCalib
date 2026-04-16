CMAKE_MINIMUM_REQUIRED(VERSION 3.5)
project(IMUCalib LANGUAGES C CXX)

set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_C_STANDARD 11)

include_directories(
    .
)

set(ALL_SOURCES
    IMUCalibManager.cpp
)

find_package(Threads REQUIRED)

add_definitions(-DRTIMULIB_MINIMAL)
add_library(IMUCalib STATIC ${ALL_SOURCES})

target_link_libraries(IMUCalib PRIVATE Threads::Threads)

message(STATUS "IMU Calibration module configured with Gyro-Stillness Detection.")