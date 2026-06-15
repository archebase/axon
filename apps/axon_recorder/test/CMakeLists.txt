# =============================================================================
# Axon Recorder Tests
# =============================================================================

cmake_minimum_required(VERSION 3.12)

# =============================================================================
# Testing Options
# =============================================================================
# Note: These options can be set from parent CMake, but defining them here
# allows standalone test builds
if(NOT DEFINED AXON_BUILD_TESTS)
    option(AXON_BUILD_TESTS "Build unit tests" ON)
endif()
if(NOT DEFINED AXON_BUILD_INTEGRATION_TESTS)
    option(AXON_BUILD_INTEGRATION_TESTS "Build integration tests" ON)
endif()
if(NOT DEFINED AXON_ENABLE_COVERAGE)
    option(AXON_ENABLE_COVERAGE "Enable code coverage reporting" OFF)
endif()

if(NOT AXON_BUILD_TESTS)
    return()
endif()

message(STATUS "Axon Recorder Tests Configuration:")
message(STATUS "  Unit Tests:          ${AXON_BUILD_TESTS}")
message(STATUS "  Integration Tests:  ${AXON_BUILD_INTEGRATION_TESTS}")
message(STATUS "  Coverage:           ${AXON_ENABLE_COVERAGE}")
message(STATUS "")

# =============================================================================
# Dependencies
# =============================================================================
# Try to find system GTest first, fallback to FetchContent
find_package(GTest QUIET)

# Include GoogleTest
include(FetchContent)

if(NOT GTest_FOUND)
    message(STATUS "GTest not found, downloading via FetchContent...")
    if(CMAKE_VERSION VERSION_GREATER_EQUAL "3.24")
        FetchContent_Declare(
            googletest
            GIT_REPOSITORY https://github.com/google/googletest.git
            GIT_TAG v1.14.0
            GIT_SHALLOW TRUE
            GIT_PROGRESS TRUE
        )
    else()
        FetchContent_Declare(
            googletest
            GIT_REPOSITORY https://github.com/google/googletest.git
            GIT_TAG v1.14.0
        )
    endif()
endif()

# =============================================================================
# Core Libraries (Required for tests)
# =============================================================================

# Use centralized path variables from parent (AXON_* prefix) if available
# Note: These targets are created by root CMakeLists.txt, so we just link to them
if(NOT DEFINED AXON_MCAP_DIR)
    set(AXON_MCAP_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../../core/axon_mcap")
endif()
if(NOT DEFINED AXON_LOGGING_DIR)
    set(AXON_LOGGING_DIR
        "${CMAKE_CURRENT_SOURCE_DIR}/../../../core/axon_logging"
    )
endif()

# Check that core libraries exist (targets created by parent)
if(TARGET axon_mcap)
    message(STATUS "Using axon_mcap target from parent")
elseif(EXISTS "${AXON_MCAP_DIR}/CMakeLists.txt")
    message(STATUS "Using axon_mcap at: ${AXON_MCAP_DIR}")
else()
    message(WARNING "axon_mcap not found - tests may fail to build")
endif()

if(TARGET axon_logging)
    message(STATUS "Using axon_logging target from parent")
elseif(EXISTS "${AXON_LOGGING_DIR}/CMakeLists.txt")
    message(STATUS "Using axon_logging at: ${AXON_LOGGING_DIR}")
else()
    message(WARNING "axon_logging not found - tests may fail to build")
endif()

# =============================================================================
# Common Test Configuration
# =============================================================================
set(TEST_SOURCE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/unit)
set(TEST_INCLUDE_DIRS
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
    ${CMAKE_CURRENT_BINARY_DIR}/..
    ${nlohmann_json_SOURCE_DIR}/single_include
)

function(add_axon_test test_name)
    cmake_parse_arguments(ARG "" "" "SOURCES" ${ARGN})

    add_executable(${test_name} ${ARG_SOURCES})

    target_include_directories(${test_name} PRIVATE ${TEST_INCLUDE_DIRS})

    target_link_libraries(
        ${test_name}
        GTest::gtest
        GTest::gtest_main
        axon_mcap
        axon_logging
        axon_memory
        pthread
    )

    target_compile_features(${test_name} PRIVATE cxx_std_17)

    # Coverage flags
    if(AXON_ENABLE_COVERAGE)
        target_compile_options(
            ${test_name}
            PRIVATE --coverage -fprofile-arcs -ftest-coverage
        )
        target_link_options(${test_name} PRIVATE --coverage)
    endif()

    add_test(NAME ${test_name} COMMAND ${test_name})
endfunction()

function(add_axon_benchmark bench_name)
    cmake_parse_arguments(ARG "" "" "SOURCES" ${ARGN})

    add_executable(${bench_name} ${ARG_SOURCES})
    target_include_directories(${bench_name} PRIVATE ${TEST_INCLUDE_DIRS})
    target_link_libraries(
        ${bench_name}
        axon_mcap
        axon_logging
        axon_memory
        pthread
    )
    target_compile_features(${bench_name} PRIVATE cxx_std_17)
endfunction()

# Manual benchmark targets. These are intentionally build-only and not added to
# CTest because local throughput numbers are host and storage dependent.
add_axon_benchmark(bench_recorder_writer_throughput
    SOURCES bench/bench_writer_throughput.cpp
            ../src/core/worker_thread_pool.cpp
)

# =============================================================================
# Unit Tests
# =============================================================================

message(STATUS "Configuring unit tests...")

# test_helper - Header-only library for test utilities
add_library(test_helper INTERFACE)
target_include_directories(
    test_helper
    INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/unit
)

# test_state_machine.cpp
add_axon_test(test_state_machine
    SOURCES unit/test_state_machine.cpp
            ../src/state/state_machine.cpp
)

# test_task_config.cpp
add_axon_test(test_task_config
    SOURCES unit/test_task_config.cpp
            ../src/config/config_parser.cpp
)
target_link_libraries(test_task_config yaml-cpp)

# test_config_parser.cpp
add_axon_test(test_config_parser
    SOURCES unit/test_config_parser.cpp
            ../src/config/config_parser.cpp
)
target_link_libraries(test_config_parser yaml-cpp)
set_tests_properties(test_config_parser PROPERTIES LABELS "unit;recorder;config")

# test_config_injector.cpp
add_axon_test(test_config_injector
    SOURCES unit/test_config_injector.cpp
            ../src/config/config_injector.cpp
)
target_link_libraries(test_config_injector axon_mcap)

# test_metadata_injector.cpp
add_axon_test(test_metadata_injector
    SOURCES unit/test_metadata_injector.cpp
            ../src/metadata/metadata_injector.cpp
)
target_link_libraries(test_metadata_injector OpenSSL::Crypto)

# test_worker_thread_pool.cpp
add_axon_test(test_worker_thread_pool
    SOURCES unit/test_worker_thread_pool.cpp
            ../src/core/worker_thread_pool.cpp
)
target_link_libraries(test_worker_thread_pool axon_mcap pthread)

# test_writer_observability.cpp - Writer stall and queue pressure status helpers
add_axon_test(test_writer_observability
    SOURCES unit/test_writer_observability.cpp
)

# test_plugin_loader.cpp - Test the plugin loader ABI
add_axon_test(test_plugin_loader
    SOURCES unit/test_plugin_loader_thread_safety.cpp
            ../src/plugin/plugin_loader.cpp
)
target_link_libraries(test_plugin_loader ${CMAKE_DL_LIBS})

# test_spsc_queue.cpp - Uses mock plugin
add_axon_test(test_spsc_queue
    SOURCES unit/test_spsc_queue.cpp
            ../src/core/spsc_queue.hpp
)
target_link_libraries(test_spsc_queue axon_mcap)

# test_websocket_server.cpp - WebSocket server and session tests
add_axon_test(test_websocket_server
    SOURCES unit/test_websocket_server.cpp
            ../src/http/websocket_server.cpp
            ../src/http/websocket_session.cpp
)
target_link_libraries(
    test_websocket_server
    OpenSSL::Crypto
    OpenSSL::SSL
    pthread
)

# test_rpc_handlers.cpp - Shared RPC handler tests
add_axon_test(test_rpc_handlers
    SOURCES unit/test_rpc_handlers.cpp
            ../src/http/rpc_handlers.cpp
)
target_link_libraries(test_rpc_handlers yaml-cpp)

# test_rpc_auth.cpp - Shared local RPC auth helpers
add_axon_test(test_rpc_auth
    SOURCES unit/test_rpc_auth.cpp
)

# test_callback_allowlist.cpp - Callback URL allowlist policy
add_axon_test(test_callback_allowlist
    SOURCES unit/test_callback_allowlist.cpp
)

# test_http_server_auth.cpp - Local HTTP RPC auth checks
add_axon_test(test_http_server_auth
    SOURCES unit/test_http_server_auth.cpp
            ../src/http/http_server.cpp
            ../src/http/websocket_server.cpp
            ../src/http/websocket_session.cpp
            ../src/http/event_broadcaster.cpp
            ../src/http/websocket_rpc_handler.cpp
            ../src/http/rpc_handlers.cpp
)
target_link_libraries(
    test_http_server_auth
    OpenSSL::Crypto
    OpenSSL::SSL
    pthread
)

# test_schema_resolver.cpp - Schema definition resolver tests
add_axon_test(test_schema_resolver
    SOURCES unit/test_schema_resolver.cpp
            ../src/core/schema_resolver.cpp
)

# test_disk_usage_monitor.cpp - Disk usage thresholds and cleanup tests
add_axon_test(test_disk_usage_monitor
    SOURCES unit/test_disk_usage_monitor.cpp
            ../src/core/disk_usage_monitor.cpp
)

# test_incident_debug_bundle.cpp - Incident bundle manifest and redaction tests
add_axon_test(test_incident_debug_bundle
    SOURCES unit/test_incident_debug_bundle.cpp
            ../src/core/incident_debug_bundle.cpp
)

# test_websocket_rpc_handler.cpp - WebSocket RPC handler tests
add_axon_test(test_websocket_rpc_handler
    SOURCES unit/test_websocket_rpc_handler.cpp
            ../src/http/websocket_rpc_handler.cpp
            ../src/http/rpc_handlers.cpp
)
target_link_libraries(test_websocket_rpc_handler yaml-cpp)

# test_ws_rpc_client.cpp - WebSocket RPC client mode tests
add_axon_test(test_ws_rpc_client
    SOURCES unit/test_ws_rpc_client.cpp
            ../src/http/ws_rpc_client.cpp
            ../src/http/rpc_handlers.cpp
            ../src/state/state_machine.cpp
)
target_link_libraries(
    test_ws_rpc_client
    OpenSSL::Crypto
    OpenSSL::SSL
    pthread
)

# =============================================================================
# Integration Tests
# =============================================================================

if(AXON_BUILD_INTEGRATION_TESTS)
    message(STATUS "Configuring integration tests...")

    add_library(
        axon_recorder_test_mock_middleware SHARED
        e2e/mock_middleware.cpp
    )
    target_compile_features(axon_recorder_test_mock_middleware PRIVATE cxx_std_17)

    # test_http_callback_client.cpp
    add_axon_test(test_http_callback_client
        SOURCES unit/test_http_callback_client.cpp
                ../src/http/http_callback_client.cpp
    )
    target_link_libraries(
        test_http_callback_client
        ${CMAKE_DL_LIBS}
        OpenSSL::Crypto
        OpenSSL::SSL
        pthread
    )

    # test_psc_queue.cpp - Integration tests for S3 uploader
    add_axon_test(test_psc_queue
        SOURCES unit/test_spsc_queue.cpp
                ../src/core/spsc_queue.hpp
    )
    target_link_libraries(test_psc_queue axon_mcap pthread)

    # test_recording_session.cpp
    add_axon_test(test_recording_session
        SOURCES unit/test_recording_session.cpp
                ../src/core/recording_session.cpp
                ../src/metadata/metadata_injector.cpp
                ../src/config/config_injector.cpp
                ../src/plugin/plugin_loader.cpp
    )
    target_link_libraries(
        test_recording_session
        axon_mcap
        axon_logging
        yaml-cpp
        OpenSSL::Crypto
        pthread
        ${CMAKE_DL_LIBS}
    )

    # test_worker_thread_pool_integration.cpp - With full recorder context
    add_axon_test(test_worker_thread_pool_integration
        SOURCES unit/test_worker_thread_pool.cpp
                ../src/core/worker_thread_pool.cpp
                ../src/core/recording_session.cpp
                ../src/metadata/metadata_injector.cpp
                ../src/config/config_injector.cpp
                ../src/plugin/plugin_loader.cpp
    )
    target_link_libraries(
        test_worker_thread_pool_integration
        axon_mcap
        axon_logging
        yaml-cpp
        OpenSSL::Crypto
        pthread
        ${CMAKE_DL_LIBS}
    )

    # test_recorder_integration.cpp - Full workflow with mock plugin
    add_axon_test(test_recorder_integration
        SOURCES integration/test_recorder_integration.cpp
                ../src/core/recorder.cpp
                ../src/core/incident_debug_bundle.cpp
                ../src/core/disk_usage_monitor.cpp
                ../src/state/state_machine.cpp
                ../src/core/recording_session.cpp
                ../src/core/schema_resolver.cpp
                ../src/core/latency_tracker.cpp
                ../src/core/percentile_calculator.cpp
                ../src/core/latency_anomaly_detector.cpp
                ../src/core/latency_hotspot_analyzer.cpp
                ../src/core/latency_monitor.cpp
                ../src/metadata/metadata_injector.cpp
                ../src/config/config_parser.cpp
                ../src/config/config_injector.cpp
                ../src/plugin/plugin_loader.cpp
                ../src/http/http_server.cpp
                ../src/http/http_callback_client.cpp
                ../src/core/worker_thread_pool.cpp
                ../src/http/websocket_server.cpp
                ../src/http/websocket_session.cpp
                ../src/http/event_broadcaster.cpp
                ../src/http/rpc_handlers.cpp
                ../src/http/websocket_rpc_handler.cpp
                ../src/http/ws_rpc_client.cpp
    )
    target_link_libraries(
        test_recorder_integration
        axon_mcap
        axon_logging
        yaml-cpp
        OpenSSL::Crypto
        OpenSSL::SSL
        pthread
        ${CMAKE_DL_LIBS}
    )
    add_dependencies(
        test_recorder_integration
        axon_recorder_test_mock_middleware
    )
    target_compile_definitions(
        test_recorder_integration
        PRIVATE
            "AXON_RECORDER_MOCK_MIDDLEWARE_PATH=\"$<TARGET_FILE:axon_recorder_test_mock_middleware>\""
    )

    # Add integration test label
    set_property(
        TEST test_recorder_integration
        PROPERTY LABELS "integration;recorder"
    )
endif()

# =============================================================================
# E2E Tests (using mock plugin)
# =============================================================================
if(NOT DEFINED AXON_BUILD_E2E_TESTS)
    option(AXON_BUILD_E2E_TESTS "Build E2E tests" ON)
endif()

if(
    AXON_BUILD_E2E_TESTS
    AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/e2e/test_e2e_full_workflow.cpp"
)
    message(STATUS "Configuring E2E tests...")

    # test_e2e_full_workflow.cpp
    add_axon_test(test_e2e_full_workflow
        SOURCES e2e/test_e2e_full_workflow.cpp
                ../src/core/recorder.cpp
                ../src/core/incident_debug_bundle.cpp
                ../src/core/disk_usage_monitor.cpp
                ../src/state/state_machine.cpp
                ../src/core/recording_session.cpp
                ../src/core/schema_resolver.cpp
                ../src/core/latency_tracker.cpp
                ../src/core/percentile_calculator.cpp
                ../src/core/latency_anomaly_detector.cpp
                ../src/core/latency_hotspot_analyzer.cpp
                ../src/core/latency_monitor.cpp
                ../src/metadata/metadata_injector.cpp
                ../src/config/config_parser.cpp
                ../src/config/config_injector.cpp
                ../src/plugin/plugin_loader.cpp
    )
    target_link_libraries(
        test_e2e_full_workflow
        axon_mcap
        axon_logging
        yaml-cpp
        pthread
        ${CMAKE_DL_LIBS}
    )

    # Add E2E test label
    set_property(TEST test_e2e_full_workflow PROPERTY LABELS "e2e;recorder")
endif()

# =============================================================================
# Coverage Reporting
# =============================================================================
if(AXON_ENABLE_COVERAGE)
    find_program(LCOV lcov)
    find_program(GENHTML genhtml)

    if(LCOV AND GENHTML)
        message(STATUS "Coverage reporting enabled")

        # Create coverage target
        add_custom_target(
            coverage
            COMMAND ${LCOV} --capture --directory . --output-file coverage.info
            COMMAND
                ${CMAKE_COMMAND} -E echo
                "Coverage report generated in coverage_html/index.html"
            WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}
            COMMENT "Generating code coverage report"
        )

        add_custom_target(
            coverage-clean
            COMMAND ${CMAKE_COMMAND} -E rm -f coverage.info coverage.info.base
            COMMAND ${CMAKE_COMMAND} -E remove_directory coverage_html
            WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}
            COMMENT "Cleaning coverage files"
        )
    else()
        message(
            WARNING
            "lcov and genhtml not found - coverage reporting disabled"
        )
    endif()
endif()

# =============================================================================
# Summary
# =============================================================================
message(STATUS "")
message(STATUS "=== Axon Recorder Test Configuration Summary ===")
message(STATUS "  Unit Tests:          ${AXON_BUILD_TESTS}")
message(STATUS "  Integration Tests:  ${AXON_BUILD_INTEGRATION_TESTS}")
message(STATUS "  E2E Tests:          ${AXON_BUILD_E2E_TESTS}")
message(STATUS "  Coverage:           ${AXON_ENABLE_COVERAGE}")
message(STATUS "===================================================")
message(STATUS "")
