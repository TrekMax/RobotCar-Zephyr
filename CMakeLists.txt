cmake_minimum_required(VERSION 3.20.0)

list(APPEND BOARD_ROOT ${CMAKE_CURRENT_SOURCE_DIR})

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(robotcar)

target_include_directories(app PRIVATE
	app/core/include
	app/services/include
)
target_sources(app PRIVATE
	src/main.c
	src/robotcar_zephyr_io.c
	src/robotcar_settings_storage.c
	src/robotcar_motor_pwm.c
	src/robotcar_pwm_servo.c
	src/robotcar_encoder.c
	src/robotcar_battery_adc.c
	src/robotcar_beep.c
	src/robotcar_button.c
	src/robotcar_led.c
	src/robotcar_rgb_strip.c
	src/robotcar_oled.c
	src/robotcar_icm20948.c
	app/core/protocol.c
	app/core/report_packet.c
	app/core/beep.c
	app/core/button.c
	app/core/status_led.c
	app/core/oled.c
	app/core/imu.c
	app/core/motor_pwm.c
	app/core/motion_safety.c
	app/core/pid.c
	app/core/motion.c
	app/core/sbus.c
	app/core/bus_servo.c
	app/core/pwm_servo.c
	app/core/battery.c
	app/core/rgb.c
	app/core/encoder.c
	app/core/settings.c
	app/services/command_service.c
	app/services/control_service.c
	app/services/report_service.c
)
