cmake_minimum_required(VERSION 3.22)

if(NOT CMAKE_TOOLCHAIN_FILE)
    set(CMAKE_TOOLCHAIN_FILE "${CMAKE_CURRENT_LIST_DIR}/../arm-none-eabi.cmake")
endif()

project(sipss_speedybee LANGUAGES C ASM)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

get_filename_component(TOOLCHAIN_BIN "${CMAKE_C_COMPILER}" DIRECTORY)
if(NOT CMAKE_OBJCOPY)
    set(CMAKE_OBJCOPY "${TOOLCHAIN_BIN}/arm-none-eabi-objcopy.exe")
endif()
if(NOT EXISTS "${CMAKE_SIZE}")
    set(CMAKE_SIZE "${TOOLCHAIN_BIN}/arm-none-eabi-size.exe")
endif()

set(MCU_FLAGS -mcpu=cortex-m4 -mthumb -mfloat-abi=soft)
include(st_config/usb_sources.cmake)
set(APP_SOURCES
    src/startup_stm32f405xx.S
    src/clock.c
    src/main.c
    src/usb_cdc.c
    src/board.c
    src/sipss_logic.c
    src/flash_prog.c
    src/usb_protocol.c
    src/sipss_fields.c
    src/sensor_bench.c
    src/bench_uart.c
    src/sensor_convert.c
    src/bench_log.c
    src/dyn_state.c
    src/recovery_run.c
    ${HAL_DIR}/Src/stm32f4xx_hal_i2c.c
    ${HAL_DIR}/Src/stm32f4xx_hal_spi.c
)

function(add_sipss_image name linker origin slot opt)
    add_executable(${name}
        ${APP_SOURCES}
        ${ST_SOURCES}
    )
    target_include_directories(${name} PRIVATE include ${ST_INCLUDES})
    target_compile_definitions(${name} PRIVATE USE_HAL_DRIVER STM32F405xx FW_ORIGIN=${origin} FW_SLOT=${slot})
    target_compile_options(${name} PRIVATE
        ${MCU_FLAGS}
        -Wall
        -Wextra
        -ffunction-sections
        -fdata-sections
        -g3
        ${opt}
    )
    set_property(TARGET ${name} APPEND PROPERTY LINK_DEPENDS "${CMAKE_CURRENT_LIST_DIR}/${linker}")
    target_link_options(${name} PRIVATE
        ${MCU_FLAGS}
        -T${CMAKE_CURRENT_LIST_DIR}/${linker}
        -Wl,--gc-sections
        -Wl,-Map=$<TARGET_FILE_DIR:${name}>/${name}.map
        -nostartfiles
        --specs=nosys.specs
        --specs=nano.specs
    )
    target_link_libraries(${name} PRIVATE m)
    add_custom_command(TARGET ${name} POST_BUILD
        COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${name}> $<TARGET_FILE_DIR:${name}>/${name}.hex
        COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${name}> $<TARGET_FILE_DIR:${name}>/${name}.bin
        COMMAND ${CMAKE_SIZE} $<TARGET_FILE:${name}>
    )
endfunction()

add_executable(sipss_boot
    src/startup_stm32f405xx.S
    src/clock.c
    src/boot_main.c
    src/usb_cdc.c
    src/flash_prog.c
    src/usb_protocol.c
    src/sipss_fields.c
    ${ST_SOURCES}
)
target_include_directories(sipss_boot PRIVATE include ${ST_INCLUDES})
target_compile_definitions(sipss_boot PRIVATE USE_HAL_DRIVER STM32F405xx)
target_compile_options(sipss_boot PRIVATE
    ${MCU_FLAGS}
    -Wall
    -Wextra
    -ffunction-sections
    -fdata-sections
    -g3
    -Os
)
set_property(TARGET sipss_boot APPEND PROPERTY LINK_DEPENDS "${CMAKE_CURRENT_LIST_DIR}/STM32F405xx_BOOT.ld")
target_link_options(sipss_boot PRIVATE
    ${MCU_FLAGS}
    -T${CMAKE_CURRENT_LIST_DIR}/STM32F405xx_BOOT.ld
    -Wl,--gc-sections
    -Wl,-Map=$<TARGET_FILE_DIR:sipss_boot>/sipss_boot.map
    -nostartfiles
    --specs=nosys.specs
    --specs=nano.specs
)
add_custom_command(TARGET sipss_boot POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:sipss_boot> $<TARGET_FILE_DIR:sipss_boot>/sipss_boot.hex
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:sipss_boot> $<TARGET_FILE_DIR:sipss_boot>/sipss_boot.bin
    COMMAND ${CMAKE_SIZE} $<TARGET_FILE:sipss_boot>
)

add_sipss_image(sipss_fw1 STM32F405xx_FW1.ld 0x08010000 1 -Os)
add_sipss_image(sipss_fw2 STM32F405xx_FW2.ld 0x08060000 2 -Os)

add_custom_target(sipss_full ALL
    COMMAND ${CMAKE_COMMAND} -E env python
        "${CMAKE_CURRENT_LIST_DIR}/tools/make_full.py"
        "$<TARGET_FILE_DIR:sipss_boot>/sipss_speedybee_full.hex"
        "$<TARGET_FILE_DIR:sipss_boot>/sipss_boot.hex"
        "$<TARGET_FILE_DIR:sipss_fw1>/sipss_fw1.hex"
        "$<TARGET_FILE_DIR:sipss_fw2>/sipss_fw2.hex"
    DEPENDS sipss_boot sipss_fw1 sipss_fw2
)
