cmake_minimum_required(VERSION 3.20)
project(px4_sim_ue5 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

option(PX4SIM_WERROR "Treat warnings as errors" ON)
option(PX4SIM_BUILD_TESTS "Build unit tests" ON)
option(PX4SIM_BUILD_PX4LINK "Build the PX4 bridge and the headless host" ON)

# Strict IEEE behaviour: no fused multiply-add contraction, so results do not depend on the
# instruction set chosen by the compiler (see Docs/adr/0006-determinism.md).
add_library(px4sim_options INTERFACE)
if(MSVC)
  target_compile_options(px4sim_options INTERFACE /W4 /fp:precise /permissive- /utf-8)
  if(PX4SIM_WERROR)
    target_compile_options(px4sim_options INTERFACE /WX)
  endif()
else()
  target_compile_options(px4sim_options INTERFACE -Wall -Wextra -Wpedantic -Wshadow -Wconversion -ffp-contract=off)
  if(PX4SIM_WERROR)
    target_compile_options(px4sim_options INTERFACE -Werror)
  endif()
endif()

add_library(thirdparty_headers INTERFACE)
target_include_directories(thirdparty_headers SYSTEM INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/ThirdParty)

if(PX4SIM_BUILD_TESTS)
  enable_testing()
endif()

add_subdirectory(SimCore)
if(PX4SIM_BUILD_PX4LINK)
  add_subdirectory(PX4Link)
endif()
