cmake_minimum_required(VERSION 3.16)
project(lumix-s9-hdr VERSION 0.3.0 LANGUAGES C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

add_library(s9hdr_core STATIC
    src/io_stdio.c
    src/rw2_parser.c
    src/rw2_v8.c
    src/align.c
    src/dng_writer.c
    src/hdr_fuse.c
    src/jpeg_hdr.c
    src/s9_lut.c
)

target_include_directories(s9hdr_core
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)

if(MSVC)
    target_compile_options(s9hdr_core PRIVATE /utf-8 /W4 /WX)
else()
    target_compile_options(s9hdr_core PRIVATE -Wall -Wextra -Wpedantic -Werror)
    target_link_libraries(s9hdr_core PUBLIC m)
endif()

add_library(s9hdr_venus STATIC
    platform/venus/s9_venus_io.c
    platform/venus/s9_gyro_reader.c
    platform/venus/s9_hdr_menu.c
    platform/venus/s9_crazy_lut.c
)
target_include_directories(s9hdr_venus
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/platform/venus
)
target_link_libraries(s9hdr_venus PUBLIC s9hdr_core)
if(MSVC)
    target_compile_options(s9hdr_venus PRIVATE /utf-8 /W4 /WX)
else()
    target_compile_options(s9hdr_venus PRIVATE -Wall -Wextra -Wpedantic -Werror)
endif()

add_executable(s9hdr src/main.c)
target_link_libraries(s9hdr PRIVATE s9hdr_core)
if(MSVC)
    target_compile_options(s9hdr PRIVATE /utf-8 /W4 /WX)
else()
    target_compile_options(s9hdr PRIVATE -Wall -Wextra -Wpedantic -Werror)
endif()

include(CTest)
if(BUILD_TESTING)
    add_executable(s9hdr_tests tests/test_s9hdr.c)
    target_link_libraries(s9hdr_tests PRIVATE s9hdr_core s9hdr_venus)
    if(MSVC)
        target_compile_options(s9hdr_tests PRIVATE /utf-8 /W4 /WX)
    else()
        target_compile_options(s9hdr_tests PRIVATE -Wall -Wextra -Wpedantic -Werror)
    endif()
    add_test(NAME s9hdr_unit_and_e2e COMMAND s9hdr_tests)
endif()
