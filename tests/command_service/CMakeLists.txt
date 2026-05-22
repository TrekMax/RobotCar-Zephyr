cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(robotcar_command_service_test)

target_include_directories(app PRIVATE
	../../app/core/include
	../../app/services/include
)
target_sources(app PRIVATE
	../../app/core/bus_servo.c
	../../app/core/settings.c
	../../app/services/command_service.c
	src/test_command_service.c
)
