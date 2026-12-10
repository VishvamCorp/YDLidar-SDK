cmake_minimum_required(VERSION 3.28)
project(ydlidar_sdk C CXX)

#########################################################
# version
set(YDLIDAR_SDK_VERSION_MAJOR 1)
set(YDLIDAR_SDK_VERSION_MINOR 2)
set(YDLIDAR_SDK_VERSION_PATCH 19)
set(YDLIDAR_SDK_VERSION ${YDLIDAR_SDK_VERSION_MAJOR}.${YDLIDAR_SDK_VERSION_MINOR}.${YDLIDAR_SDK_VERSION_PATCH})

# Set C++ standard
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Set C standard
set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)

# The static library ends up in the shared objects of whoever links it (python module, a ROS node built shared).
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")
set(SDK_SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}")

#############################################################################
# Options
#
# One driver per lidar family; only what is switched on is compiled into libydlidar_sdk. CYdLidar answers a lidar
# type whose driver is off with an error at initialize() ("driver ... not built").
option(YDLIDAR_DRIVER_TRIANGLE "Triangle lidars: X2, X4, S2, G4, Tmini, SCL... and the TG/TX serial TOF (YDlidarDriver)" ON)
option(YDLIDAR_DRIVER_GS "GS lidars (GSLidarDriver)" OFF)
option(YDLIDAR_DRIVER_ET "Network TOF lidars, T15 (ETLidarDriver)" OFF)
option(YDLIDAR_DRIVER_SDM "SDM lidars (SDMLidarDriver)" OFF)
option(YDLIDAR_DRIVER_DTS "DTS lidars (DTSLidarDriver)" OFF)
option(YDLIDAR_DRIVER_TIA "TIA lidars (TiaLidarDriver)" OFF)
option(YDLIDAR_TRANSPORT_TCP "TCP transport for the triangle driver (YDLIDAR_TYPE_TCP)" OFF)
option(YDLIDAR_ALL_DRIVERS "Switch every driver and the TCP transport on (checks that all of them still build)" OFF)
option(YDLIDAR_FILTERS "Point filters in src/filters (NoiseFilter, StrongLightFilter); the examples need them" OFF)
option(YDLIDAR_WARNINGS_AS_ERRORS "-Werror on the triangle driver (it always builds with -Wall -Wextra)" ON)
set(YDLIDAR_SANITIZE "" CACHE STRING "Sanitizer for the SDK and its tests: address (with undefined and leak), thread, or empty")
set_property(CACHE YDLIDAR_SANITIZE PROPERTY STRINGS "" address thread)

option(BUILD_SHARED_LIBS "Build shared libraries." OFF)
# Examples, install rules and the uninstall target only when the SDK is built on its own, not as a subproject of the
# ROS package (its install/ would otherwise carry 17 example programs, the SDK headers and the CMake package files).
option(BUILD_EXAMPLES "Build Example." ${PROJECT_IS_TOP_LEVEL})
option(BUILD_TEST "Build Test." OFF)
# The python wrapper is neither built nor tested in this fork (no SWIG in our containers); `pip install .` (setup.py)
# switches it on.
option(BUILD_PYTHON "Build the python wrapper (SWIG)." OFF)
option(BUILD_CSHARP "Build CSharp." OFF)
option(CCACHE "Use ccache if available" ON)

if(YDLIDAR_ALL_DRIVERS)
    foreach(_opt YDLIDAR_DRIVER_TRIANGLE YDLIDAR_DRIVER_GS YDLIDAR_DRIVER_ET YDLIDAR_DRIVER_SDM YDLIDAR_DRIVER_DTS
                 YDLIDAR_DRIVER_TIA YDLIDAR_TRANSPORT_TCP YDLIDAR_FILTERS)
        set(${_opt} ON)
    endforeach()
endif()

# Examples only for the SDK built on its own: a ROS build directory configured before this option defaulted to OFF
# still has BUILD_EXAMPLES=ON in its cache.
if(NOT PROJECT_IS_TOP_LEVEL)
    set(BUILD_EXAMPLES OFF)
endif()

if(BUILD_EXAMPLES)
    set(YDLIDAR_FILTERS ON)
endif()

# Socket code: the TCP transport and the drivers that talk over the network.
if(YDLIDAR_TRANSPORT_TCP OR YDLIDAR_DRIVER_GS OR YDLIDAR_DRIVER_ET OR YDLIDAR_DRIVER_TIA)
    set(YDLIDAR_NETWORK ON)
else()
    set(YDLIDAR_NETWORK OFF)
endif()

# 0/1 for ydlidar_config.h
foreach(_name TRIANGLE GS ET SDM DTS TIA)
    if(YDLIDAR_DRIVER_${_name})
        set(YDLIDAR_HAS_${_name} 1)
    else()
        set(YDLIDAR_HAS_${_name} 0)
    endif()
endforeach()

if(YDLIDAR_TRANSPORT_TCP)
    set(YDLIDAR_HAS_TCP 1)
else()
    set(YDLIDAR_HAS_TCP 0)
endif()

#############################################################################
# Compiler settings
if(MSVC)
    add_compile_options("/utf-8")
    add_compile_definitions(WIN32_LEAN_AND_MEAN NOMINMAX)
endif()

if(YDLIDAR_SANITIZE STREQUAL "address")
    add_compile_options(-fsanitize=address,undefined,leak -fno-omit-frame-pointer)
    add_link_options(-fsanitize=address,undefined,leak)
elseif(YDLIDAR_SANITIZE STREQUAL "thread")
    add_compile_options(-fsanitize=thread -fno-omit-frame-pointer)
    add_link_options(-fsanitize=thread)
elseif(NOT YDLIDAR_SANITIZE STREQUAL "")
    message(FATAL_ERROR "YDLIDAR_SANITIZE=${YDLIDAR_SANITIZE}: expected address, thread or empty")
endif()

find_program(CCACHE_PROGRAM ccache)

if(CCACHE AND CCACHE_PROGRAM AND NOT DEFINED ENV{CCACHE_DISABLE})
    set(CMAKE_C_COMPILER_LAUNCHER "${CCACHE_PROGRAM}")
    set(CMAKE_CXX_COMPILER_LAUNCHER "${CCACHE_PROGRAM}")
endif()

#############################################################################
# Generated header: version and the drivers built
configure_file("${CMAKE_CURRENT_SOURCE_DIR}/ydlidar_config.h.in" "${CMAKE_CURRENT_BINARY_DIR}/ydlidar_config.h")
set(GENERATED_HEADERS ${CMAKE_CURRENT_BINARY_DIR}/ydlidar_config.h)

#############################################################################
# Include directories, as one interface target. The sources include each other by every style the upstream SDK
# used ("core/base/locker.h", <core/...>, "locker.h" from another directory, "filters/...", "src/CYdLidar.h"),
# so all directories the old global include_directories() added stay visible.
set(_sdk_include_dirs
    .
    core
    core/base
    core/common
    core/logger
    core/math
    core/serial
    core/network
    core/json
    src)

if(WIN32)
    list(APPEND _sdk_include_dirs core/serial/impl/windows)
else()
    list(APPEND _sdk_include_dirs core/serial/impl/unix)
endif()

add_library(ydlidar_includes INTERFACE)

foreach(_dir ${_sdk_include_dirs})
    target_include_directories(ydlidar_includes INTERFACE $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/${_dir}>)
endforeach()

target_include_directories(ydlidar_includes INTERFACE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}>
    $<INSTALL_INTERFACE:include>
    $<INSTALL_INTERFACE:include/core>
    $<INSTALL_INTERFACE:include/src>)
target_compile_features(ydlidar_includes INTERFACE cxx_std_20)

find_package(Threads REQUIRED)

#############################################################################
# Components: object libraries, all packed into libydlidar_sdk.a
#
# Core: what every driver and CYdLidar use (time, locks, logger, protocol helpers, serial port).
add_library(ydlidar_core OBJECT
    core/base/timer.cpp
    core/common/ydlidar_def.cpp
    core/logger/logger.cpp
    core/serial/serial.cpp)

if(WIN32)
    target_sources(ydlidar_core PRIVATE
        core/serial/impl/windows/win_serial.cpp
        core/serial/impl/windows/list_ports_win.cpp)
else()
    target_sources(ydlidar_core PRIVATE
        core/serial/impl/unix/unix_serial.cpp
        core/serial/impl/unix/list_ports_linux.cpp
        core/serial/impl/unix/lock.c)
endif()

target_link_libraries(ydlidar_core PUBLIC ydlidar_includes)

set(_sdk_components ydlidar_core)
set(_sdk_system_libs Threads::Threads)

if(WIN32)
    list(APPEND _sdk_system_libs Winmm setupapi)
else()
    list(APPEND _sdk_system_libs rt)
endif()

if(YDLIDAR_NETWORK)
    add_library(ydlidar_network OBJECT
        core/network/ActiveSocket.cpp
        core/network/PassiveSocket.cpp
        core/network/SimpleSocket.cpp)
    target_link_libraries(ydlidar_network PUBLIC ydlidar_includes)
    list(APPEND _sdk_components ydlidar_network)

    if(WIN32)
        list(APPEND _sdk_system_libs ws2_32)
    endif()
endif()

if(YDLIDAR_DRIVER_TIA)
    add_library(ydlidar_json OBJECT core/json/cJSON.c)
    target_link_libraries(ydlidar_json PUBLIC ydlidar_includes)
    list(APPEND _sdk_components ydlidar_json)
endif()

if(YDLIDAR_FILTERS)
    add_library(ydlidar_filters OBJECT
        src/filters/NoiseFilter.cpp
        src/filters/StrongLightFilter.cpp)
    target_link_libraries(ydlidar_filters PUBLIC ydlidar_includes)
    list(APPEND _sdk_components ydlidar_filters)
endif()

# Drivers: ydlidar_add_driver(<name> <sources...>) -> object library ydlidar_driver_<name>
function(ydlidar_add_driver name)
    set(_target ydlidar_driver_${name})
    add_library(${_target} OBJECT ${ARGN})
    target_link_libraries(${_target} PUBLIC ydlidar_includes)
    set(_sdk_components ${_sdk_components} ${_target} PARENT_SCOPE)
endfunction()

if(YDLIDAR_DRIVER_TRIANGLE)
    ydlidar_add_driver(triangle src/YDlidarDriver.cpp src/TriangleFrameParser.cpp)

    if(NOT MSVC)
        target_compile_options(ydlidar_driver_triangle PRIVATE -Wall -Wextra
            $<$<BOOL:${YDLIDAR_WARNINGS_AS_ERRORS}>:-Werror>)
    endif()
endif()

if(YDLIDAR_DRIVER_GS)
    ydlidar_add_driver(gs src/GSLidarDriver.cpp)
endif()

if(YDLIDAR_DRIVER_ET)
    ydlidar_add_driver(et src/ETLidarDriver.cpp)
endif()

if(YDLIDAR_DRIVER_SDM)
    ydlidar_add_driver(sdm src/SDMLidarDriver.cpp)
endif()

if(YDLIDAR_DRIVER_DTS)
    ydlidar_add_driver(dts src/DTSLidarDriver.cpp)
endif()

if(YDLIDAR_DRIVER_TIA)
    ydlidar_add_driver(tia src/TiaLidarDriver.cpp)
endif()

#############################################################################
# The library: CYdLidar (picks the driver by lidar type), the C API and the components switched on.
add_library(${PROJECT_NAME}
    src/CYdLidar.cpp
    src/ydlidar_sdk.cpp
    ${GENERATED_HEADERS})
add_library(ydlidar::sdk ALIAS ${PROJECT_NAME})

target_link_libraries(${PROJECT_NAME}
    PUBLIC
        ydlidar_includes
        ${_sdk_system_libs})

foreach(_component ${_sdk_components})
    target_link_libraries(${PROJECT_NAME} PRIVATE $<BUILD_INTERFACE:${_component}>)
endforeach()

set(_sdk_built)

foreach(_name TRIANGLE GS ET SDM DTS TIA)
    if(YDLIDAR_DRIVER_${_name})
        string(TOLOWER ${_name} _lower)
        list(APPEND _sdk_built ${_lower})
    endif()
endforeach()

list(JOIN _sdk_built ", " _sdk_built)
message(STATUS "YDLidar SDK drivers: ${_sdk_built}; TCP transport ${YDLIDAR_TRANSPORT_TCP}; filters ${YDLIDAR_FILTERS}")

#############################################################################
# Examples, tests, wrappers
if(BUILD_EXAMPLES)
    add_subdirectory(examples)
endif()

enable_testing()

if(BUILD_TEST)
    find_package(GTest)

    if(GTEST_FOUND)
        message(STATUS "build test is ON.....")
        add_subdirectory(test)
    endif()
endif()

if(BUILD_PYTHON)
    find_package(SWIG REQUIRED)
    find_package(Python3 REQUIRED COMPONENTS Interpreter Development)
    # The python/ subproject still reads the legacy FindPythonLibs names.
    set(PYTHON_INCLUDE_PATH ${Python3_INCLUDE_DIRS})
    set(PYTHON_LIBRARIES ${Python3_LIBRARIES})
    set(PYTHON_EXECUTABLE ${Python3_EXECUTABLE})
    message(STATUS "build python API....")
    add_subdirectory(python)
endif()

if(WIN32 AND BUILD_CSHARP)
    message(STATUS "build csharp API....")
    add_subdirectory(csharp)
endif()

#############################################################################
# Install: only for the SDK built on its own
if(NOT PROJECT_IS_TOP_LEVEL)
    return()
endif()

include(install_package)

install(TARGETS ${PROJECT_NAME} ydlidar_includes
    EXPORT ${PROJECT_NAME}Targets
    LIBRARY DESTINATION lib
    ARCHIVE DESTINATION lib
    RUNTIME DESTINATION bin
    INCLUDES DESTINATION include)

# Headers of the library, in their source layout under include/.
file(GLOB_RECURSE SDK_HEADERS RELATIVE ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/core/*.h
    ${CMAKE_CURRENT_SOURCE_DIR}/core/*.hpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/*.h)

string(TOUPPER ${PROJECT_NAME} PROJECT_PKG_NAME)
install_package(
    PKG_NAME ${PROJECT_PKG_NAME}
    LIB_NAME ${PROJECT_NAME}
    VERSION ${YDLIDAR_SDK_VERSION}
    INSTALL_HEADERS ${SDK_HEADERS}
    INSTALL_GENERATED_HEADERS ${GENERATED_HEADERS}
    DESTINATION ${CMAKE_INSTALL_PREFIX}/include
    INCLUDE_DIRS ${CMAKE_INSTALL_PREFIX}/include ${CMAKE_INSTALL_PREFIX}/include/core ${CMAKE_INSTALL_PREFIX}/include/src
    LINK_LIBS pthread rt)

install(DIRECTORY cmake/ DESTINATION ${CMAKE_INSTALL_PREFIX}/share/${PROJECT_PKG_NAME})
install(FILES LICENSE.txt README.md DESTINATION ${CMAKE_INSTALL_PREFIX}/share/${PROJECT_PKG_NAME}/)
install(DIRECTORY doc DESTINATION ${CMAKE_INSTALL_PREFIX}/share/${PROJECT_PKG_NAME})

if(NOT WIN32)
    install(PROGRAMS startup/initenv.sh DESTINATION startup)
endif()

# Uninstall target
include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/cmake_uninstall.cmake.in)

if(NOT TARGET uninstall)
    add_custom_target(uninstall
        COMMAND "${CMAKE_COMMAND}" -P "${CMAKE_CURRENT_BINARY_DIR}/cmake_uninstall.cmake"
        COMMENT "Running YDLIDAR SDK uninstall script")
else()
    add_custom_target(uninstall_ydlidar_sdk
        COMMAND "${CMAKE_COMMAND}" -P "${CMAKE_CURRENT_BINARY_DIR}/cmake_uninstall.cmake"
        COMMENT "Running YDLIDAR SDK uninstall script")
    add_dependencies(uninstall uninstall_ydlidar_sdk)
endif()
