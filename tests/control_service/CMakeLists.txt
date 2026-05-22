cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(robotcar_control_service_test)

target_include_directories(app PRIVATE
	../../app/core/include
	../../app/services/include
)
target_sources(app PRIVATE
	../../app/core/motion.c
	../../app/core/pid.c
	../../app/core/settings.c
	../../app/services/control_service.c
	src/test_control_service.c
)
