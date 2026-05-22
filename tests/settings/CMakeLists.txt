cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(robotcar_settings_test)

target_include_directories(app PRIVATE ../../app/core/include)
target_sources(app PRIVATE ../../app/core/settings.c src/test_settings.c)
