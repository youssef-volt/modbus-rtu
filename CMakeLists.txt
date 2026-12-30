cmake_minimum_required(VERSION 3.16)
project(modbus_rtu C CXX)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 17)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

add_compile_options(-Wall -Wextra -Wpedantic -Werror)

add_library(modbus_rtu_core
  src/crc16.c
  src/rtu.c
  src/slave.c
)
target_include_directories(modbus_rtu_core PUBLIC include)

add_executable(modbus-rtu cmd/main.c)
target_link_libraries(modbus-rtu PRIVATE modbus_rtu_core util)

enable_testing()
include(FetchContent)
FetchContent_Declare(
  googletest
  GIT_REPOSITORY https://github.com/google/googletest.git
  GIT_TAG v1.14.0
  GIT_SHALLOW TRUE
)
set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(googletest)

add_executable(test_rtu test/test_rtu.cpp)
target_link_libraries(test_rtu PRIVATE modbus_rtu_core GTest::gtest_main util)

add_test(NAME rtu COMMAND test_rtu)
add_test(NAME cli_simulate COMMAND sh ${CMAKE_CURRENT_SOURCE_DIR}/test/cli_simulate.sh $<TARGET_FILE:modbus-rtu>)
