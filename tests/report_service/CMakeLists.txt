cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(robotcar_report_service_test)

target_include_directories(app PRIVATE
	../../app/core/include
	../../app/services/include
)
target_sources(app PRIVATE
	../../app/core/protocol.c
	../../app/core/report_packet.c
	../../app/services/report_service.c
	src/test_report_service.c
)
