# Advanced Fault Handling Module
set(ADVANCED_FAULT_HANDLING_SOURCES
    byzantine_fault_tolerant_voter.cpp
    adaptive_reconfiguration_manager.cpp
    degraded_mode_operation.cpp
    arinc653_partition_manager.cpp
    arinc653_health_monitor.cpp
    mpu_configuration.cpp
    time_partition_scheduler.cpp
    partition_integration_manager.cpp
    partition_isolation_runtime_enforcer.cpp
    fep_arinc653_partition_adapter.cpp
)

set(ADVANCED_FAULT_HANDLING_HEADERS
    byzantine_fault_tolerant_voter.h
    adaptive_reconfiguration_manager.h
    degraded_mode_operation.h
    arinc653_partition_manager.h
    arinc653_health_monitor.h
    mpu_configuration.h
    time_partition_scheduler.h
    partition_integration_manager.h
    partition_isolation_runtime_enforcer.h
)

# Create the advanced fault handling library
add_library(advanced_fault_handling STATIC
    ${ADVANCED_FAULT_HANDLING_SOURCES}
)

# Include directories
target_include_directories(advanced_fault_handling PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/include
)

# Link dependencies
target_link_libraries(advanced_fault_handling
    PUBLIC
        flight_control_computers
        sensor_interfaces_data_fusion
        safety_monitors
        afdm
    PRIVATE
        ${CMAKE_THREAD_LIBS_INIT}
)

# Set compile features
target_compile_features(advanced_fault_handling PUBLIC cxx_std_17)

# Install headers
install(FILES ${ADVANCED_FAULT_HANDLING_HEADERS}
    DESTINATION include/ap/advanced_fault_handling
)