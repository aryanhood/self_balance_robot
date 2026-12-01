cmake_minimum_required(VERSION 3.16)
project(upright_firmware LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(upright_controller INTERFACE)
target_include_directories(upright_controller INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/include)

add_executable(upright_example src/example_loop.cpp)
target_link_libraries(upright_example PRIVATE upright_controller)
if (MSVC)
    target_compile_options(upright_example PRIVATE /W4)
else()
    target_compile_options(upright_example PRIVATE -Wall -Wextra -Wpedantic)
endif()
