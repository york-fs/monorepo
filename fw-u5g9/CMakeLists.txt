cmake_minimum_required(VERSION 3.25)
project(yfs-u5g9 LANGUAGES C CXX)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_library(shared OBJECT ../shared/charger-monitor/cm_model.c ../shared/charger-monitor/cm_derived.c ../shared/charger-monitor/cm_wire.c)
target_include_directories(shared PUBLIC ../shared/charger-monitor)
if(BUILD_TARGET STREQUAL "host")
    find_package(GTest REQUIRED)
    include(GoogleTest)
    enable_testing()

    # One executable per test file: each links its own fakes of the board functions.
    function(add_host_test target)
        cmake_parse_arguments(PARSE_ARGV 1 arg "" "" "SOURCES;INCLUDES;LIBS")
        add_executable(${target} ${arg_SOURCES})
        target_include_directories(${target} PRIVATE src ${arg_INCLUDES})
        target_link_libraries(${target} PRIVATE GTest::gtest_main ${arg_LIBS})
    endfunction()

    add_host_test(telemetry-tests SOURCES test/telemetry.cc LIBS shared)
    add_host_test(driver-tests SOURCES test/drivers.cc)
    add_host_test(rtc-tests SOURCES test/rtc_clock.cc src/charger-monitor/rtc_clock.cc INCLUDES src/charger-monitor)
    add_host_test(link-tests SOURCES test/link_uart.cc src/charger-monitor/link_uart.cc INCLUDES src/charger-monitor)
    add_host_test(input-tests SOURCES test/input.cc src/input/input.cc INCLUDES src/input)
    add_host_test(settings-tests SOURCES test/settings.cc src/charger-monitor/settings.cc
        INCLUDES src/charger-monitor LIBS shared)
    add_host_test(watchdog-tests SOURCES test/watchdog.cc src/charger-monitor/watchdog.cc INCLUDES src/charger-monitor)
    add_host_test(panel-tests SOURCES test/panel_wait.cc src/display/panel_wait.cc INCLUDES src/display)
    foreach(target telemetry-tests driver-tests rtc-tests link-tests input-tests settings-tests watchdog-tests
            panel-tests)
        gtest_discover_tests(${target})
    endforeach()

    # Session logging and file transfers on the real FatFs over a RAM disk.
    add_library(fatfs-host STATIC third_party/FatFs/ff.c third_party/FatFs/ffunicode.c)
    target_include_directories(fatfs-host PUBLIC third_party/FatFs src/charger-monitor)
    set_target_properties(fatfs-host PROPERTIES COMPILE_WARNING_AS_ERROR OFF)
    target_compile_options(fatfs-host PRIVATE -w)
    add_host_test(logger-tests SOURCES test/logger.cc src/charger-monitor/logger.cc src/charger-monitor/file_server.cc
        src/charger-monitor/sd_card.cc src/charger-monitor/diskio.cc INCLUDES src/charger-monitor LIBS shared fatfs-host)
    target_include_directories(logger-tests BEFORE PRIVATE test/fakes)
    # Named at configure time, so the reboot test can require the power-loss image.
    gtest_add_tests(TARGET logger-tests)
    set_tests_properties(Logger.PowerLoss PROPERTIES FIXTURES_SETUP powerloss)
    set_tests_properties(Logger.Reboot PROPERTIES FIXTURES_REQUIRED powerloss)
    return()
endif()
if(NOT BUILD_TARGET STREQUAL "stm32")
    message(FATAL_ERROR "Use a debug, release or host preset")
endif()
enable_language(ASM)
set(monitor src/charger-monitor)
set(linker "${CMAKE_CURRENT_SOURCE_DIR}/system/STM32U5G9xx_FLASH.ld")
add_library(stm-base STATIC src/hal.cc src/hal/clock.cc src/hal/gpio.cc
    src/hal/timer.cc src/hal/uart.cc src/hal/ltdc.cc src/hal/fdcan.cc
    src/hal/rtc.cc src/hal/flash.cc src/hal/profile.cc src/hal/iwdg.cc src/hal/dma2d.cc)
target_include_directories(stm-base SYSTEM PUBLIC system)
target_include_directories(stm-base PUBLIC src)
target_compile_definitions(stm-base PUBLIC STM32U5G9xx)
target_link_options(stm-base PUBLIC "-T${linker}")

# flash-<target> programs over SWD with STM32CubeProgrammer, as on the bench.
find_program(STM32_PROGRAMMER NAMES STM32_Programmer_CLI)

function(add_stm_executable target)
    add_executable(${target} system/startup_stm32u5g9xx.s ${ARGN})
    set_target_properties(${target} PROPERTIES SUFFIX .elf LINK_DEPENDS "${linker}")
    target_link_libraries(${target} PRIVATE stm-base)
    target_link_options(${target} PRIVATE "-Wl,-Map=${target}.map")
    if(CMAKE_HOST_WIN32 AND CMAKE_INTERPROCEDURAL_OPTIMIZATION)
        # The CubeCLT parallel LTO makefile mishandles Windows temporary paths.
        target_link_options(${target} PRIVATE -flto=1)
    endif()
    add_custom_command(TARGET ${target} POST_BUILD
        COMMAND arm-none-eabi-objcopy -O binary $<TARGET_FILE:${target}> ${target}.bin
        VERBATIM)
    if(STM32_PROGRAMMER)
        add_custom_target(flash-${target}
            "${STM32_PROGRAMMER}" -c port=SWD mode=UR -d $<TARGET_FILE:${target}> -v -hardRst
            DEPENDS ${target} USES_TERMINAL VERBATIM)
    endif()
endfunction()

file(GLOB_RECURSE lvgl_sources CONFIGURE_DEPENDS third_party/lvgl/src/*.c)
add_library(lvgl STATIC ${lvgl_sources})
target_include_directories(lvgl PUBLIC third_party/lvgl src/display)
target_compile_definitions(lvgl PUBLIC LV_CONF_INCLUDE_SIMPLE)
target_compile_options(lvgl PRIVATE -O2 -w)
add_library(fatfs STATIC third_party/FatFs/ff.c third_party/FatFs/ffunicode.c)
target_include_directories(fatfs PUBLIC third_party/FatFs ${monitor})
target_compile_options(fatfs PRIVATE -w)
add_library(yfs_boot STATIC src/display/boot/yfs_boot.c src/display/boot/yfs_boot_assets.c)
target_include_directories(yfs_boot PUBLIC src/display/boot)
target_link_libraries(yfs_boot PUBLIC lvgl m)
target_compile_options(yfs_boot PRIVATE -O2)
target_compile_definitions(yfs_boot PRIVATE YFS_BOOT_FRAME_MS=15)

set(sources app.cc board.cc can_rx.cc diskio.cc file_server.cc
    link_uart.cc logger.cc rtc_clock.cc sd_card.cc settings.cc ui.cc ui_common.cc ui_diag.cc
    ui_overview.cc ui_pack.cc ui_segment.cc ui_settings.cc watchdog.cc syscalls.c)
list(TRANSFORM sources PREPEND "${monitor}/")
# newlib-nano resolves its stdio hooks after the LTO pass.
set_source_files_properties(${monitor}/syscalls.c ${monitor}/link_uart.cc PROPERTIES COMPILE_OPTIONS -fno-lto)
add_library(display STATIC src/display/lcd.cc src/display/boot_screen.cc src/display/panel_wait.cc)
target_link_libraries(display PUBLIC yfs_boot PRIVATE stm-base)
add_library(input STATIC src/input/input.cc)
target_include_directories(input PUBLIC src/input)
target_link_libraries(input PRIVATE stm-base)
add_stm_executable(charger-monitor ${sources} src/hal/sdmmc.cc)
target_link_libraries(charger-monitor PRIVATE shared display input fatfs stm-base)

# Portability check: every object of the common libraries links against a stub board
# alone, with no charger-monitor code. A hidden dependency fails this build.
# Debug only: LTO and section GC drop unreferenced code before its undefined
# references are reported, so the check would pass vacuously in Release.
if(NOT CMAKE_INTERPROCEDURAL_OPTIMIZATION)
    add_stm_executable(portability-check test/portability.cc)
    target_link_libraries(portability-check PRIVATE shared display input)
    target_link_options(portability-check PRIVATE "LINKER:--no-gc-sections" "LINKER:--whole-archive"
        "$<TARGET_FILE:display>" "$<TARGET_FILE:input>" "$<TARGET_FILE:stm-base>" "LINKER:--no-whole-archive")
endif()
