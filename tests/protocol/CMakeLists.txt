cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(protocol_tests)

target_include_directories(app PRIVATE ../../app/core/include)
target_sources(app PRIVATE
	src/test_protocol.c
	../../app/core/protocol.c
)
