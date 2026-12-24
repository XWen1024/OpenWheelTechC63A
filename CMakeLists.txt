cmake_minimum_required(VERSION 3.22)
project(OpenWheelTechC63A VERSION 1.0.0 LANGUAGES C ASM)

option(OWT_BUILD_HOST_TESTS "Build pure C11 core unit tests on host" OFF)
option(OWT_BUILD_FIRMWARE   "Build STM32F407VET6 C63A firmware" ON)

# Capture short git SHA for firmware metadata
execute_process(
    COMMAND git rev-parse --short HEAD
    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    OUTPUT_VARIABLE OWT_GIT_SHA
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET
)
if(NOT OWT_GIT_SHA)
    set(OWT_GIT_SHA "dev")
endif()

# Core pure C11 library (zero HAL/CMSIS dependencies)
set(OWT_CORE_SOURCES
    core/crc.c
    core/param_store.c
    core/kinematics.c
    core/ahrs_mahony.c
    core/battery_soc.c
    core/safety_kernel.c
    core/proto_v1_c63a.c
    core/proto_v2_link.c
    core/zlac_canopen.c
    core/gamepad_parser.c
    core/cli_engine.c
)

add_library(owt_core STATIC ${OWT_CORE_SOURCES})
target_include_directories(owt_core PUBLIC ${CMAKE_SOURCE_DIR}/core)
target_compile_features(owt_core PUBLIC c_std_11)
target_compile_definitions(owt_core PUBLIC
    OWT_FW_VERSION_STR="1.0.0"
    OWT_GIT_SHA_STR="${OWT_GIT_SHA}"
)

if(OWT_BUILD_HOST_TESTS)
    enable_testing()
    target_compile_options(owt_core PRIVATE -Wall -Wextra -Werror -Wshadow -Wconversion -Wno-sign-conversion)
    target_compile_definitions(owt_core PUBLIC OWT_HOST_BUILD=1)

    set(OWT_TEST_TARGETS
        test_proto_v1
        test_proto_v2
        test_kinematics
        test_safety_kernel
        test_zlac_canopen
        test_param_store
        test_ahrs_battery
        test_gamepad_cli
    )
    foreach(t ${OWT_TEST_TARGETS})
        add_executable(${t} tests/${t}.c)
        target_link_libraries(${t} PRIVATE owt_core m)
        target_compile_options(${t} PRIVATE -Wall -Wextra -Werror)
        add_test(NAME ${t} COMMAND ${t})
    endforeach()
endif()

if(OWT_BUILD_FIRMWARE)
    set(MCU_FLAGS
        -mcpu=cortex-m4
        -mthumb
        -mfpu=fpv4-sp-d16
        -mfloat-abi=hard
        -ffunction-sections
        -fdata-sections
        -fno-common
    )

    target_compile_options(owt_core PRIVATE
        ${MCU_FLAGS} -O2 -Wall -Wextra -Wno-unused-parameter
    )

    set(ST_HAL_SOURCES
        third_party/st/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal.c
        third_party/st/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_adc.c
        third_party/st/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_adc_ex.c
        third_party/st/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_can.c
        third_party/st/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_cortex.c
        third_party/st/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_dma.c
        third_party/st/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_dma_ex.c
        third_party/st/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_exti.c
        third_party/st/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash.c
        third_party/st/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash_ex.c
        third_party/st/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_gpio.c
        third_party/st/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_hcd.c
        third_party/st/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pwr.c
        third_party/st/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pwr_ex.c
        third_party/st/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_rcc.c
        third_party/st/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_rcc_ex.c
        third_party/st/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_tim.c
        third_party/st/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_tim_ex.c
        third_party/st/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_uart.c
        third_party/st/STM32F4xx_HAL_Driver/Src/stm32f4xx_ll_usb.c
    )

    set(ST_USBH_SOURCES
        third_party/st/STM32_USB_Host_Library/Core/Src/usbh_core.c
        third_party/st/STM32_USB_Host_Library/Core/Src/usbh_ctlreq.c
        third_party/st/STM32_USB_Host_Library/Core/Src/usbh_ioreq.c
        third_party/st/STM32_USB_Host_Library/Core/Src/usbh_pipes.c
    )

    set(OWT_BSP_SOURCES
        bsp/system_stm32f4xx.c
        bsp/stm32f4xx_it.c
        bsp/bsp_clock_time.c
        bsp/bsp_watchdog_crash.c
        bsp/bsp_gpio_io.c
        bsp/bsp_uart_dma.c
        bsp/bsp_can.c
        bsp/bsp_i2c_imu.c
        bsp/bsp_adc.c
        bsp/bsp_oled_spi.c
        bsp/bsp_flash_ab.c
        bsp/syscalls.c
    )

    set(OWT_DRIVER_SOURCES
        drivers/icm20948_drv.c
        drivers/oled_ssd1306.c
        drivers/oled_fonts.c
        drivers/indicator_drv.c
        drivers/zlac8015d_drv.c
    )

    set(OWT_USB_SOURCES
        usb_host/usbh_conf.c
        usb_host/usbh_xbox_universal.c
        usb_host/usb_gamepad_host.c
    )

    set(OWT_APP_SOURCES
        app/main.c
        app/app_oled_ui.c
        app/app_cli_console.c
    )

    add_executable(openwheeltech_c63a.elf
        startup/startup_stm32f407vetx.s
        ${ST_HAL_SOURCES}
        ${ST_USBH_SOURCES}
        ${OWT_BSP_SOURCES}
        ${OWT_DRIVER_SOURCES}
        ${OWT_USB_SOURCES}
        ${OWT_APP_SOURCES}
    )

    target_include_directories(openwheeltech_c63a.elf PRIVATE
        ${CMAKE_SOURCE_DIR}/core
        ${CMAKE_SOURCE_DIR}/bsp
        ${CMAKE_SOURCE_DIR}/drivers
        ${CMAKE_SOURCE_DIR}/usb_host
        ${CMAKE_SOURCE_DIR}/app
        ${CMAKE_SOURCE_DIR}/third_party/st/CMSIS/Include
        ${CMAKE_SOURCE_DIR}/third_party/st/CMSIS/Device/ST/STM32F4xx/Include
        ${CMAKE_SOURCE_DIR}/third_party/st/STM32F4xx_HAL_Driver/Inc
        ${CMAKE_SOURCE_DIR}/third_party/st/STM32_USB_Host_Library/Core/Inc
    )

    target_compile_definitions(openwheeltech_c63a.elf PRIVATE
        USE_HAL_DRIVER
        STM32F407xx
        HSE_VALUE=8000000U
        OWT_STM32_BUILD=1
    )

    target_compile_options(openwheeltech_c63a.elf PRIVATE
        $<$<COMPILE_LANGUAGE:C>:${MCU_FLAGS} -O2 -Wall -Wextra -Wno-unused-parameter>
        $<$<COMPILE_LANGUAGE:ASM>:${MCU_FLAGS} -x assembler-with-cpp>
    )

    # Silence minor warnings inside vendored ST HAL/USBH files only
    set_source_files_properties(${ST_HAL_SOURCES} ${ST_USBH_SOURCES} bsp/system_stm32f4xx.c
        PROPERTIES COMPILE_OPTIONS "-Wno-unused-parameter;-Wno-sign-compare;-Wno-cast-function-type"
    )

    target_link_libraries(openwheeltech_c63a.elf PRIVATE owt_core m c gcc)
    target_link_options(openwheeltech_c63a.elf PRIVATE
        ${MCU_FLAGS}
        -T${CMAKE_SOURCE_DIR}/linker/STM32F407VETX_FLASH.ld
        -specs=nano.specs
        -u _printf_float
        -Wl,--gc-sections
        -Wl,--no-warn-rwx-segments
        -Wl,-Map=${CMAKE_BINARY_DIR}/openwheeltech_c63a.map,--cref
        -Wl,--print-memory-usage
    )

    add_custom_command(TARGET openwheeltech_c63a.elf POST_BUILD
        COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:openwheeltech_c63a.elf> ${CMAKE_BINARY_DIR}/openwheeltech_c63a.bin
        COMMAND ${CMAKE_OBJCOPY} -O ihex   $<TARGET_FILE:openwheeltech_c63a.elf> ${CMAKE_BINARY_DIR}/openwheeltech_c63a.hex
        COMMAND ${CMAKE_SIZE} --format=berkeley $<TARGET_FILE:openwheeltech_c63a.elf>
        COMMENT "Generating .bin / .hex and printing STM32F407VET6 memory footprint"
    )
endif()
