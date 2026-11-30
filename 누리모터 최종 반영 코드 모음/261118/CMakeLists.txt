cmake_minimum_required(VERSION 3.13)

# 설치된 Pico SDK의 루트 경로를 사용한다.
if(NOT PICO_SDK_PATH)
    set(PICO_SDK_PATH "$ENV{PICO_SDK_PATH}")
endif()
if(NOT EXISTS "${PICO_SDK_PATH}/external/pico_sdk_import.cmake")
    message(FATAL_ERROR "Set PICO_SDK_PATH to the root of your Raspberry Pi Pico SDK checkout.")
endif()
include("${PICO_SDK_PATH}/external/pico_sdk_import.cmake")

project(nuri_pico C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 17)
pico_sdk_init()

add_executable(nuri_pico
    main.c
    mnq_controller.c
    sbc_uart.c
    nuri_uart.c
    motor_control.c
    hit_sensor.c
)
target_include_directories(nuri_pico PRIVATE ${CMAKE_CURRENT_LIST_DIR})
# 미지정 시 nuri_config.h에서 선택한 시제를 사용한다.
if(DEFINED NURI_MODEL)
    target_compile_definitions(nuri_pico PRIVATE NURI_MODEL=${NURI_MODEL})
endif()
target_link_libraries(nuri_pico PRIVATE
    pico_stdlib hardware_clocks hardware_gpio hardware_irq hardware_pwm hardware_sync hardware_uart m
)
# UART0은 모터, UART1은 SBC가 전용으로 사용한다.
pico_enable_stdio_uart(nuri_pico 0)
pico_enable_stdio_usb(nuri_pico 0)
pico_add_extra_outputs(nuri_pico)
