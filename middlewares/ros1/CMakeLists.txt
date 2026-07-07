# =============================================================================
# Axon ROS1 Plugin
# =============================================================================
# The plugin is built as a shared library that can be dynamically loaded
# by the main axon_recorder application.
# =============================================================================

cmake_minimum_required(VERSION 3.14)
project(axon_ros1_plugin VERSION 0.3.0 LANGUAGES CXX)

# =============================================================================
# C++ Standard
# =============================================================================
# Explicitly require C++17 in both standalone and parent-project builds.
# Unlike ROS2's ament targets which propagate C++17 via compile features,
# ROS1 roscpp does not set this, so a bare `cmake ..` here defaults to the
# compiler's default (C++14 on noetic/gcc-9). Keep this in sync with the
# top-level AxonStdLib.cmake to avoid header incompatibilities (e.g.
# std::optional, structured bindings) when this CMakeLists is consumed as
# a subdirectory or standalone.
if(NOT DEFINED CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# =============================================================================
# Installation Configuration
# =============================================================================
# Set install prefix for packaging (defaults to /opt/axon)
if(CMAKE_INSTALL_PREFIX_INITIALIZED_TO_DEFAULT)
    set(CMAKE_INSTALL_PREFIX "/opt/axon" CACHE PATH "Installation prefix" FORCE)
endif()

# Compiler warnings
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# =============================================================================
# Options
# =============================================================================
option(
    AXON_ENABLE_DEPTH_COMPRESSION
    "Enable depth image compression (requires private DepthLiteZ)"
    OFF
)

if(AXON_ENABLE_DEPTH_COMPRESSION)
    message(STATUS "ROS1 Plugin: Depth compression ENABLED")
else()
    message(STATUS "ROS1 Plugin: Depth compression DISABLED")
endif()

# =============================================================================
# Find ROS1
# =============================================================================

# Auto-detect ROS1 installation from environment
# Priority: CMake variable > Environment variable > Default
if(NOT DEFINED ROS1_DIR OR ROS1_DIR STREQUAL "")
    if(DEFINED ENV{ROS_DISTRO} AND NOT "$ENV{ROS_DISTRO}" STREQUAL "")
        set(ROS1_DIR
            "/opt/ros/$ENV{ROS_DISTRO}"
            CACHE PATH
            "ROS1 installation directory (auto-detected from ROS_DISTRO)"
        )
        message(STATUS "ROS1: Auto-detected from ROS_DISTRO=$ENV{ROS_DISTRO}")
    else()
        set(ROS1_DIR "/opt/ros/noetic" CACHE PATH "ROS1 installation directory")
        message(STATUS "ROS1: Using default path (ROS_DISTRO not set)")
    endif()
endif()

if(NOT EXISTS "${ROS1_DIR}")
    message(
        FATAL_ERROR
        "ROS1 not found at ${ROS1_DIR}. "
        "Set ROS_DISTRO environment variable or pass -DROS1_DIR=/path/to/ros."
    )
endif()

# Find ROS1 CMake libraries
find_package(Boost REQUIRED COMPONENTS system)

# Find nlohmann/json
# Try modern CMake config first (Ubuntu 22.04+), fallback to header-only
find_package(nlohmann_json 3.10.0 QUIET)
if(NOT nlohmann_json_FOUND)
    # Fallback for older systems (Ubuntu 20.04): create interface target manually
    message(
        STATUS
        "nlohmann_json CMake config not found, using header-only fallback"
    )
    # Check if FetchContent already created the target
    if(NOT TARGET nlohmann_json::nlohmann_json)
        # Check FetchContent source directory first (when built from parent project)
        if(DEFINED nlohmann_json_SOURCE_DIR)
            set(NLOHMANN_JSON_INCLUDE_DIR
                "${nlohmann_json_SOURCE_DIR}/single_include"
            )
        else()
            find_path(
                NLOHMANN_JSON_INCLUDE_DIR
                nlohmann/json.hpp
                PATHS /usr/include /usr/local/include
                NO_DEFAULT_PATH
            )
        endif()
        if(NOT NLOHMANN_JSON_INCLUDE_DIR)
            message(
                FATAL_ERROR
                "nlohmann/json headers not found. Install nlohmann-json3-dev"
            )
        endif()
        # Create interface target for compatibility
        add_library(nlohmann_json::nlohmann_json INTERFACE IMPORTED)
        set_target_properties(
            nlohmann_json::nlohmann_json
            PROPERTIES
                INTERFACE_INCLUDE_DIRECTORIES "${NLOHMANN_JSON_INCLUDE_DIR}"
        )
    endif()
endif()

# =============================================================================
# Find axon_logging (for standalone packaging)
# =============================================================================
if(NOT TARGET axon_logging)
    if(DEFINED AXON_REPO_ROOT AND EXISTS "${AXON_REPO_ROOT}/core/axon_logging")
        # Build axon_logging from source when AXON_REPO_ROOT is set (packaging use case)
        message(
            STATUS
            "Building axon_logging from source at ${AXON_REPO_ROOT}/core/axon_logging"
        )
        add_subdirectory(
            "${AXON_REPO_ROOT}/core/axon_logging"
            "${CMAKE_CURRENT_BINARY_DIR}/axon_logging"
        )
    elseif(
        DEFINED CMAKE_SOURCE_DIR
        AND EXISTS "${CMAKE_SOURCE_DIR}/../../core/axon_logging"
    )
        # Try relative path if built from middlewares directory
        set(_LOGGING_DIR "${CMAKE_SOURCE_DIR}/../../core/axon_logging")
        if(EXISTS "${_LOGGING_DIR}/CMakeLists.txt")
            message(
                STATUS
                "Building axon_logging from source at ${_LOGGING_DIR}"
            )
            add_subdirectory(
                "${_LOGGING_DIR}"
                "${CMAKE_CURRENT_BINARY_DIR}/axon_logging"
            )
        endif()
    else()
        message(
            FATAL_ERROR
            "axon_logging not found. Set AXON_LOGGING_DIR or AXON_REPO_ROOT, or build from parent project."
        )
    endif()
endif()

# =============================================================================
# Find axon_filters (for depth compression)
# =============================================================================
if(AXON_ENABLE_DEPTH_COMPRESSION AND NOT TARGET axon_filters)
    if(DEFINED AXON_MIDDLEWARES_DIR AND EXISTS "${AXON_MIDDLEWARES_DIR}/filters/CMakeLists.txt")
        add_subdirectory(
            "${AXON_MIDDLEWARES_DIR}/filters"
            "${CMAKE_CURRENT_BINARY_DIR}/axon_filters"
        )
    else()
        message(
            FATAL_ERROR
            "axon_filters not found. Set AXON_MIDDLEWARES_DIR or disable AXON_ENABLE_DEPTH_COMPRESSION."
        )
    endif()
endif()

# ROS1 include directory
set(ROS1_INCLUDE_DIR "${ROS1_DIR}/include")

# Find ROS1 libraries dynamically
find_library(ROSCPP_LIB roscpp PATHS "${ROS1_DIR}/lib" NO_DEFAULT_PATH)
find_library(ROSLIB_LIB roslib PATHS "${ROS1_DIR}/lib" NO_DEFAULT_PATH)
find_library(
    TOPIC_TOOLS_LIB
    topic_tools
    PATHS "${ROS1_DIR}/lib"
    NO_DEFAULT_PATH
)

# Check that all libraries were found
if(NOT ROSCPP_LIB OR NOT ROSLIB_LIB OR NOT TOPIC_TOOLS_LIB)
    message(FATAL_ERROR "Required ROS1 libraries not found in ${ROS1_DIR}/lib")
endif()

# =============================================================================
# Build Plugin Library
# =============================================================================

# Core sources (always built)
set(CORE_SOURCES
    src/ros1_plugin.cpp
    src/ros1_subscription_wrapper.cpp
    src/ros1_plugin_export.cpp
)

# Depth compression sources (conditional)
set(DEPTH_SOURCES "")
if(AXON_ENABLE_DEPTH_COMPRESSION)
    list(APPEND DEPTH_SOURCES src/depth_compression_filter.cpp)
endif()

add_library(axon_ros1_plugin SHARED ${CORE_SOURCES} ${DEPTH_SOURCES})

target_include_directories(
    axon_ros1_plugin
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
        ${ROS1_INCLUDE_DIR}
        ${AXON_LOGGING_DIR}/include
)

# Add filters include directory for depth compression (conditional)
if(AXON_ENABLE_DEPTH_COMPRESSION)
    target_include_directories(
        axon_ros1_plugin
        PRIVATE
            ${AXON_MIDDLEWARES_DIR}/filters/include
            ${AXON_MIDDLEWARES_DIR}/filters/depthlitez/include
    )
    target_compile_definitions(
        axon_ros1_plugin
        PRIVATE AXON_ENABLE_DEPTH_COMPRESSION
    )
endif()

# Find and link LZ4 and ZSTD for depth compression (conditional)
if(AXON_ENABLE_DEPTH_COMPRESSION)
    find_package(PkgConfig REQUIRED)
    pkg_check_modules(LZ4 REQUIRED liblz4)
    pkg_check_modules(ZSTD REQUIRED libzstd)
endif()

# Link ROS1 libraries
target_link_libraries(
    axon_ros1_plugin
    PUBLIC
        ${ROSCPP_LIB}
        ${ROSLIB_LIB}
        ${TOPIC_TOOLS_LIB}
        Boost::system
        nlohmann_json::nlohmann_json
        axon_logging
)

# Link filters library for depth compression (conditional)
if(AXON_ENABLE_DEPTH_COMPRESSION)
    target_link_libraries(axon_ros1_plugin PRIVATE axon_filters)
    target_link_libraries(axon_ros1_plugin PRIVATE ${LZ4_LIBRARIES})
    target_link_libraries(axon_ros1_plugin PRIVATE ${ZSTD_LIBRARIES})
endif()

# Export all symbols for dynamic loading
target_compile_options(axon_ros1_plugin PRIVATE -fvisibility=default)

# Define AXON_ROS1 for conditional compilation
target_compile_definitions(axon_ros1_plugin PRIVATE AXON_ROS1)

# =============================================================================
# Coverage Support
# =============================================================================
if(COMMAND axon_add_coverage)
    axon_add_coverage(axon_ros1_plugin)
endif()

# =============================================================================
# Tests
# =============================================================================
option(AXON_BUILD_TESTS "Build tests" OFF)

if(AXON_BUILD_TESTS)
    enable_testing()
    find_package(GTest REQUIRED)

    # Discover test files automatically
    file(
        GLOB TEST_SOURCES
        CONFIGURE_DEPENDS
        "${CMAKE_CURRENT_SOURCE_DIR}/test/test_*.cpp"
    )

    foreach(test_source ${TEST_SOURCES})
        get_filename_component(test_name ${test_source} NAME_WE)

        add_executable(${test_name} ${test_source})

        target_include_directories(
            ${test_name}
            PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include ${ROS1_INCLUDE_DIR}
        )

        target_link_libraries(
            ${test_name}
            axon_ros1_plugin
            ${ROSCPP_LIB}
            ${ROSLIB_LIB}
            ${TOPIC_TOOLS_LIB}
            GTest::gtest
            GTest::gtest_main
            pthread
        )

        # Apply coverage flags
        if(COMMAND axon_add_coverage)
            axon_add_coverage(${test_name})
        endif()

        # Register with CTest first, then set properties
        add_test(NAME ${test_name} COMMAND ${test_name})
        set_tests_properties(${test_name} PROPERTIES LABELS "unit;ros1_plugin")
    endforeach()
endif()

# =============================================================================
# Install
# =============================================================================
install(
    TARGETS axon_ros1_plugin
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION plugins
    RUNTIME DESTINATION plugins
)

install(DIRECTORY include/ DESTINATION include FILES_MATCHING PATTERN "*.hpp")

# =============================================================================
# Summary
# =============================================================================
message(STATUS "")
message(STATUS "Axon ROS1 Plugin Configuration:")
message(STATUS "  C++ Standard: ${CMAKE_CXX_STANDARD}")
message(STATUS "  Build Type: ${CMAKE_BUILD_TYPE}")
message(STATUS "  ROS1 Root: ${ROS1_DIR}")
message(STATUS "  Depth Compression: ${AXON_ENABLE_DEPTH_COMPRESSION}")
message(STATUS "  Tests Enabled: ${AXON_BUILD_TESTS}")
message(STATUS "")
