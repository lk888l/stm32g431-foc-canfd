cmake_minimum_required(VERSION 3.25)
project(canopen_foc VERSION 0.1.0 LANGUAGES C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
include(cmake/application.cmake)
option(ROLLER_HOST_TESTS "Build portable domain/protocol tests without an MCU" OFF)
if(ROLLER_HOST_TESTS)
    option(ROLLER_SANITIZE "Enable address and undefined-behavior sanitizers on Linux" OFF)
    if(ROLLER_SANITIZE)
        if(NOT UNIX)
            message(FATAL_ERROR "ROLLER_SANITIZE requires a Linux host compiler")
        endif()
        foreach(target roller_domain roller_protocol canopen_stack)
            target_compile_options(${target} PUBLIC -fsanitize=address,undefined -fno-omit-frame-pointer)
            target_link_options(${target} PUBLIC -fsanitize=address,undefined)
        endforeach()
    endif()
    enable_testing()
    add_subdirectory(Tests)
    return()
endif()
# These are vendored source files, not submodules or files supplied by an IDE.
# Fail here with an actionable error instead of an opaque target_sources failure.
foreach(driver_file IN ITEMS
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_tim.c
    Drivers/STM32G4xx_HAL_Driver/Inc/stm32g4xx_hal.h
    Drivers/CMSIS/Device/ST/STM32G4xx/Include/stm32g431xx.h
    Drivers/CMSIS/Include/core_cm4.h)
    if(NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/${driver_file}")
        message(FATAL_ERROR
            "Missing vendored STM32CubeG4 V1.6.3 file: ${driver_file}\n"
            "Restore the complete Drivers directory from this repository, then run "
            "python tools/vendor.py --check. See docs/build.md. "
            "A fresh CMake cache cannot repair missing sources.")
    endif()
endforeach()
add_executable(${PROJECT_NAME})
if(CMAKE_EXE_LINKER_FLAGS MATCHES "nano.specs")
    message(FATAL_ERROR "Stale newlib-nano linker flags exceed the ISR budget. Run cmake --fresh --preset <preset>.")
endif()
# The 20 kHz path must meet the same deadline in Debug and Release. Keep
# symbols and IEEE finite checks; optimize only the controller and ISR sources.
target_compile_options(roller_domain PRIVATE -O3 -fno-math-errno -flto -ffat-lto-objects)
set_source_files_properties(Application/src/application.cpp Platform/STM32/board.cpp Platform/STM32/cordic_math.cpp
    Platform/STM32/ssi_dma.cpp Platform/STM32/pwm.cpp Core/Src/stm32g4xx_it.c
    PROPERTIES COMPILE_OPTIONS "-O3;-fno-math-errno;-flto")
target_link_options(${PROJECT_NAME} PRIVATE -O3 -flto)
# The trace buffers and summaries are read through SWD alone. Keep those
# symbols outside of whole-program optimization, even in a Bench build.
set_source_files_properties(Platform/STM32/bench.cpp PROPERTIES COMPILE_OPTIONS "-O3;-fno-math-errno")
# CubeMX owns this entire subdirectory. No generated build file is hand patched.
add_subdirectory(cmake/stm32cubemx)
set(FREERTOS_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/ThirdParty/FreeRTOS-Kernel)
add_library(freertos_kernel STATIC
    ${FREERTOS_ROOT}/tasks.c ${FREERTOS_ROOT}/queue.c ${FREERTOS_ROOT}/list.c
    ${FREERTOS_ROOT}/portable/GCC/ARM_CM4F/port.c)
target_include_directories(freertos_kernel PUBLIC RTOS ${FREERTOS_ROOT}/include ${FREERTOS_ROOT}/portable/GCC/ARM_CM4F)
target_sources(${PROJECT_NAME} PRIVATE Application/src/application.cpp Platform/STM32/board.cpp Platform/STM32/flash_store.cpp Platform/STM32/cordic_math.cpp)
target_sources(${PROJECT_NAME} PRIVATE Platform/STM32/ssi_dma.cpp Platform/STM32/pwm.cpp)
target_include_directories(${PROJECT_NAME} PRIVATE Platform/STM32)
option(ROLLER_NO_MOTION "Diagnostic build: nSLEEP low, PWM pins GPIO-low, no motor actuation" OFF)
if(ROLLER_NO_MOTION)
    target_compile_definitions(stm32cubemx INTERFACE ROLLER_NO_MOTION=1)
    target_compile_definitions(${PROJECT_NAME} PRIVATE ROLLER_NO_MOTION=1)
endif()
option(ROLLER_BENCH "Use SWD CANopen transport and profiling for an attended bench session" OFF)
if(ROLLER_BENCH)
    target_sources(${PROJECT_NAME} PRIVATE Platform/STM32/bench.cpp)
    target_compile_definitions(${PROJECT_NAME} PRIVATE ROLLER_BENCH=1)
endif()
target_link_libraries(${PROJECT_NAME} stm32cubemx roller_protocol freertos_kernel m)
target_compile_options(${PROJECT_NAME} PRIVATE $<$<COMPILE_LANGUAGE:CXX>:-Wall;-Wextra;-Wpedantic;-Wconversion;-Wshadow;-Werror>)
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)
set_target_properties(${PROJECT_NAME} PROPERTIES LINKER_LANGUAGE CXX)
add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${PROJECT_NAME}> $<TARGET_FILE_DIR:${PROJECT_NAME}>/${PROJECT_NAME}.hex
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${PROJECT_NAME}> $<TARGET_FILE_DIR:${PROJECT_NAME}>/${PROJECT_NAME}.bin
    COMMAND ${CMAKE_SIZE} $<TARGET_FILE:${PROJECT_NAME}>)
