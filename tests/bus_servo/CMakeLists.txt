cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(robotcar_bus_servo_test)

target_include_directories(app PRIVATE ../../app/core/include)
target_sources(app PRIVATE ../../app/core/bus_servo.c src/test_bus_servo.c)
