# Find Eigen for matrix operations (required by sensor correlation framework)
find_package(Eigen3 REQUIRED NO_MODULE)

# Create the Flight Control Computer (FCC) library
add_library(fcc STATIC
    flight_control_computer.cpp
    fcc_certification_manager.cpp
    fcc_tracking_accuracy_validator.cpp
    fcc_loop_delay_validator.cpp
    fcc_cpu_utilization_monitor.cpp
    fcc_fault_detection_timing_tracker.cpp
    fcc_mcdc_coverage_reporter.cpp
    fcc_performance_requirements_monitor.cpp
    protection_command_arbiter.cpp
    ../fep_stall_protection_coordinator.cpp
    processor_utilization_meter.cpp
    mode_specific_control_laws.cpp
    control_surface_mixer.cpp
    control_surface_actuator_manager.cpp
    fcc_hil_test_framework_integration.cpp
    fcc_hil_hardware_device.cpp
    fcc_hil_interface_tests.cpp
    fcc_worst_case_load_tester.cpp
    fcc_structural_coverage_tools_integration.cpp
    fcc_channel_failover_test_scenarios.cpp
    fcc_safe_state.cpp
    fcc_control_law_bit.cpp
    actuator_deep_bit.cpp
    multi_fcc_hardware_architecture.cpp
    fcc_hardware_configuration_provider.cpp
    production_hardware_providers.cpp
    production_fcc_board_package.cpp
    fcc_board_actuators.cpp
    fcc_board_control.cpp
    fcc_board_health.cpp
    fcc_board_links.cpp
    fcc_board_memory.cpp
    fcc_board_processor.cpp
    fcc_board_startup.cpp
    cross_channel_data_link.cpp
    physical_channel_separation.cpp
    fcc_fms_navigation_interface.cpp
    fcc_fms_arinc429_protocol.cpp
    fcc_memory_protection_controller.cpp
)

set(AP_FCC_BOARD_PACKAGE_SOURCE "" CACHE FILEPATH
    "Build time source defining ap::createLinkedProductionFCCBoardPackage")
if(AP_FCC_BOARD_PACKAGE_SOURCE)
    if(NOT EXISTS "${AP_FCC_BOARD_PACKAGE_SOURCE}")
        message(FATAL_ERROR "AP_FCC_BOARD_PACKAGE_SOURCE does not exist")
    endif()
    target_sources(fcc PRIVATE "${AP_FCC_BOARD_PACKAGE_SOURCE}")
else()
    target_sources(fcc PRIVATE linked_fcc_board_package.cpp)
    if(CMAKE_DL_LIBS)
        target_link_libraries(fcc PRIVATE ${CMAKE_DL_LIBS})
    endif()
endif()

# Add include path for this component
target_include_directories(fcc
    PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${PROJECT_SOURCE_DIR}/include
    PRIVATE
    ${PROJECT_SOURCE_DIR}/src/advanced_fault_handling
)

# Find jsoncpp for requirements traceability matrix
find_package(PkgConfig REQUIRED)
pkg_check_modules(JSONCPP jsoncpp)
if(NOT JSONCPP_FOUND)
    find_package(jsoncpp REQUIRED)
endif()

# Link Eigen for multi_sensor_correlation_framework.h
target_link_directories(fcc PUBLIC ${JSONCPP_LIBRARY_DIRS})
target_link_libraries(fcc PUBLIC
    afdm_fcc_command_interface
    Eigen3::Eigen
    ${JSONCPP_LIBRARIES}
)

# Add jsoncpp include directories
target_include_directories(fcc PUBLIC ${JSONCPP_INCLUDE_DIRS})

# Add ALIAS target for backward compatibility with test files
add_library(flight_control_computer ALIAS fcc)

# Add subdirectories for subcomponents
add_subdirectory(pitch_roll_yaw_control_laws)
add_subdirectory(redundancy_management)
add_subdirectory(fault_detection_and_isolation)
