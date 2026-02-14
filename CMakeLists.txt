cmake_minimum_required(VERSION 3.16)
project(hardware_test_hello C)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)

option(TARGET_TM4C123 "Build for TM4C123 target" OFF)
set(TIVAWARE_DIR "" CACHE PATH "Path to TivaWare root (contains inc/tm4c123gh6pm.h)")

add_executable(hardware_test_hello
    src/main.c
    src/console.c
)

target_include_directories(hardware_test_hello PRIVATE inc)

if(TARGET_TM4C123)
    target_compile_definitions(hardware_test_hello PRIVATE TARGET_TM4C123=1)
    if(TIVAWARE_DIR STREQUAL "")
        message(FATAL_ERROR "TARGET_TM4C123=ON requires TIVAWARE_DIR (path to TivaWare root).")
    endif()
    target_include_directories(hardware_test_hello PRIVATE "${TIVAWARE_DIR}")
endif()

if(MSVC)
    target_compile_options(hardware_test_hello PRIVATE /W4)
else()
    target_compile_options(hardware_test_hello PRIVATE -Wall -Wextra -Wpedantic)
endif()
