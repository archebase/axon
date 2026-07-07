# =============================================================================
# Axon ROS2 Plugin
# =============================================================================
# The plugin is built as a shared library that can be dynamically loaded
# by the main axon_recorder application.
# =============================================================================

cmake_minimum_required(VERSION 3.14)
project(axon_ros2_plugin VERSION 0.3.0 LANGUAGES CXX)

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
    message(STATUS "ROS2 Plugin: Depth compression ENABLED")
else()
    message(STATUS "ROS2 Plugin: Depth compression DISABLED")
endif()

# =============================================================================
# Find ROS2
# =============================================================================

# Auto-detect ROS2 installation from environment
# Priority: CMake variable > Environment variable > Default
if(NOT DEFINED ROS2_DIR OR ROS2_DIR STREQUAL "")
    if(DEFINED ENV{ROS_DISTRO} AND NOT "$ENV{ROS_DISTRO}" STREQUAL "")
        set(ROS2_DIR
            "/opt/ros/$ENV{ROS_DISTRO}"
            CACHE PATH
            "ROS2 installation directory (auto-detected from ROS_DISTRO)"
        )
        message(STATUS "ROS2: Auto-detected from ROS_DISTRO=$ENV{ROS_DISTRO}")
    else()
        set(ROS2_DIR "/opt/ros/humble" CACHE PATH "ROS2 installation directory")
        message(STATUS "ROS2: Using default path (ROS_DISTRO not set)")
    endif()
endif()

if(NOT EXISTS "${ROS2_DIR}")
    message(
        FATAL_ERROR
        "ROS2 not found at ${ROS2_DIR}. "
        "Set ROS_DISTRO environment variable or pass -DROS2_DIR=/path/to/ros."
    )
endif()

# Find ROS2 libraries
#
# ROS 2 Rolling (and, once backports land, kilted/jazzy/humble) exports
# link-interface references to aggregate rosidl targets introduced by
# ros2/rosidl#947, e.g.:
#   rclcpp   -> rcl_interfaces::rcl_interfaces,
#               builtin_interfaces::builtin_interfaces,
#               rosgraph_msgs::rosgraph_msgs,
#               statistics_msgs::statistics_msgs
#   rcl::rcl -> type_description_interfaces::type_description_interfaces
#
# Three failure modes are possible depending on the distro:
#   (a) Package is installed but its Config.cmake was built against an old
#       rosidl that only emits per-language targets (e.g.
#       `<pkg>::<pkg>__rosidl_typesupport_cpp`) - the aggregate
#       `<pkg>::<pkg>` is missing and CMake's Generate step fails with
#       "The link interface of target <consumer> contains: <pkg>::<pkg>
#        but the target was not found."
#   (b) Package does not exist on this distro at all (e.g.
#       type_description_interfaces was introduced in Iron, so Humble
#       lacks it entirely) - a REQUIRED find_package would abort Configure.
#   (c) An empty INTERFACE IMPORTED stub satisfies Generate but lacks the
#       per-package include directory, so downstream compilation fails
#       with e.g.
#       "fatal error: type_description_interfaces/srv/get_type_description.h:
#        No such file or directory"
#       when rcl/rclcpp headers transitively include them.
#
# Use a QUIET find_package (handles (b) without aborting Configure), then
# define a no-op INTERFACE IMPORTED stub for the aggregate target when it
# isn't already present (handles (a)). When find_package did succeed,
# populate the stub's INTERFACE_LINK_LIBRARIES with the package's
# per-language targets (`${<pkg>_TARGETS}` set by ament_cmake) so their
# INTERFACE_INCLUDE_DIRECTORIES propagate through the stub - this mirrors
# what the upstream ros2/rosidl#947 aggregate target does, and fixes (c).
# The `NOT TARGET` guard makes the stubs silent no-ops once a distro has
# synced to the new rosidl. `find_package(rclcpp REQUIRED)` below still
# fails loudly if the core ROS 2 install is actually broken.
set(_axon_ros2_rosidl_packages
    rcl_interfaces
    builtin_interfaces
    rosgraph_msgs
    statistics_msgs
    type_description_interfaces
    sensor_msgs
)
foreach(_axon_ros2_pkg ${_axon_ros2_rosidl_packages})
    find_package(${_axon_ros2_pkg} QUIET)
    if(NOT TARGET ${_axon_ros2_pkg}::${_axon_ros2_pkg})
        add_library(
            ${_axon_ros2_pkg}::${_axon_ros2_pkg}
            INTERFACE
            IMPORTED GLOBAL
        )
        # Mirror rosidl#947's aggregate target: bundle the per-language
        # generated targets so their INTERFACE_INCLUDE_DIRECTORIES /
        # INTERFACE_LINK_LIBRARIES propagate through this stub.
        if(DEFINED ${_axon_ros2_pkg}_TARGETS)
            set_target_properties(
                ${_axon_ros2_pkg}::${_axon_ros2_pkg}
                PROPERTIES
                    INTERFACE_LINK_LIBRARIES "${${_axon_ros2_pkg}_TARGETS}"
            )
        endif()
    endif()
endforeach()
unset(_axon_ros2_pkg)
unset(_axon_ros2_rosidl_packages)

find_package(rclcpp REQUIRED)
if(AXON_ENABLE_DEPTH_COMPRESSION)
    find_package(sensor_msgs REQUIRED)
endif()
find_package(Boost REQUIRED COMPONENTS system)

# Find nlohmann/json
# Try modern CMake config first (Ubuntu 22.04+), fallback to header-only
find_package(nlohmann_json 3.10.0 QUIET)
if(NOT nlohmann_json_FOUND)
    # Fallback for older systems: create interface target manually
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

# ROS2 include directory
set(ROS2_INCLUDE_DIR "${ROS2_DIR}/include")

# =============================================================================
# Build Plugin Library
# =============================================================================

# Core sources (always built)
set(CORE_SOURCES
    src/ros2_plugin.cpp
    src/ros2_subscription_wrapper.cpp
    src/ros2_plugin_export.cpp
)

# Depth compression sources (conditional)
set(DEPTH_SOURCES "")
if(AXON_ENABLE_DEPTH_COMPRESSION)
    list(APPEND DEPTH_SOURCES src/depth_compression_filter.cpp)
endif()

add_library(axon_ros2_plugin SHARED ${CORE_SOURCES} ${DEPTH_SOURCES})

target_include_directories(
    axon_ros2_plugin
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
        ${ROS2_INCLUDE_DIR}
        ${AXON_LOGGING_DIR}/include
)

# Add filters include directory for depth compression (conditional)
if(AXON_ENABLE_DEPTH_COMPRESSION)
    target_include_directories(
        axon_ros2_plugin
        PRIVATE
            ${AXON_MIDDLEWARES_DIR}/filters/include
            ${AXON_MIDDLEWARES_DIR}/filters/depthlitez/include
    )
    target_compile_definitions(
        axon_ros2_plugin
        PRIVATE AXON_ENABLE_DEPTH_COMPRESSION
    )
endif()

# Set library properties
set_target_properties(
    axon_ros2_plugin
    PROPERTIES VERSION 1.0.0 SOVERSION 1 VISIBILITY_INLINES_HIDDEN ON
)

# Link ROS2 libraries
target_link_libraries(
    axon_ros2_plugin
    PUBLIC
        rclcpp::rclcpp
        Boost::system
        nlohmann_json::nlohmann_json
        axon_logging
)

# Link filters library for depth compression (conditional)
if(AXON_ENABLE_DEPTH_COMPRESSION)
    target_link_libraries(axon_ros2_plugin PRIVATE axon_filters sensor_msgs::sensor_msgs)
endif()

# Export all symbols for dynamic loading
target_compile_options(axon_ros2_plugin PRIVATE -fvisibility=default)

# Define AXON_ROS2 for conditional compilation
target_compile_definitions(axon_ros2_plugin PRIVATE AXON_ROS2)

# =============================================================================
# Coverage Support
# =============================================================================
if(COMMAND axon_add_coverage)
    axon_add_coverage(axon_ros2_plugin)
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
            PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include ${ROS2_INCLUDE_DIR}
        )

        target_link_libraries(
            ${test_name}
            axon_ros2_plugin
            rclcpp::rclcpp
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
        set_tests_properties(${test_name} PROPERTIES LABELS "unit;ros2_plugin")
    endforeach()
endif()

# =============================================================================
# Install
# =============================================================================
# Install plugin library to /opt/axon/plugins/
install(
    TARGETS axon_ros2_plugin
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION plugins
    RUNTIME DESTINATION plugins
)

install(DIRECTORY include/ DESTINATION include FILES_MATCHING PATTERN "*.hpp")

# =============================================================================
# Summary
# =============================================================================
message(STATUS "")
message(STATUS "Axon ROS2 Plugin Configuration:")
message(STATUS "  C++ Standard: ${CMAKE_CXX_STANDARD}")
message(STATUS "  Build Type: ${CMAKE_BUILD_TYPE}")
message(STATUS "  Install Prefix: ${CMAKE_INSTALL_PREFIX}")
message(STATUS "  ROS2 Root: ${ROS2_DIR}")
message(STATUS "  Depth Compression: ${AXON_ENABLE_DEPTH_COMPRESSION}")
message(STATUS "  Tests Enabled: ${AXON_BUILD_TESTS}")
message(STATUS "")
