# Find Eigen for matrix operations (required by sensor correlation framework)
find_package(Eigen3 REQUIRED NO_MODULE)

# Hardware Abstraction Layer (HAL) library
add_library(hal STATIC
    hal_base.cpp
    ../hardware_provider_registry_state.cpp
    board_support_package.cpp
    sensor_hal_interface.cpp
    arinc_hal_interface.cpp
    arinc429_hardware_drivers.cpp
    arinc629_hardware_drivers.cpp
    afdx_hal_interface.cpp
    afdx_hardware_drivers.cpp
    # Temporarily excluded for build testing (need HALStatusCode fixes):
    # milstd1553_hal_interface.cpp
    # can_hal_interface.cpp
    canfd_hal_interface.cpp
    adc_driver.cpp
    pressure_sensor_adc_interface.cpp
    gpio_controller.cpp
    sensor_hal_hardware_compliance.cpp
    avionics_target_bsp.cpp
    hardware_board_compliance_verification.cpp
    weather_radar_hal_driver.cpp
    stick_shaker_motor_hal.cpp
    stick_pusher_motor_hal.cpp
    # Platform implementations
    platform/platform_hal_registry.cpp
    platform/simulation_hal.cpp
    platform/cortex_m7_arinc429.cpp
    platform/powerpc_arinc429.cpp
)

# Add include path for HAL
target_include_directories(hal
    PUBLIC
    ${PROJECT_SOURCE_DIR}/include
    ${PROJECT_SOURCE_DIR}/include/hal
)

# Link required libraries
target_link_libraries(hal
    PUBLIC
    Eigen3::Eigen
    PRIVATE
    pthread  # For threading support in simulation
)

# Host builds need consistent type information across HAL and its callers.
# Embedded builds still need it for checked casts and derived motor drivers.
if(CMAKE_CROSSCOMPILING AND CMAKE_CXX_COMPILER_ID MATCHES "^(GNU|Clang)$")
    target_compile_options(hal PRIVATE -fno-rtti)
    set_property(SOURCE
        sensor_hal_interface.cpp
        platform/simulation_hal.cpp
        stick_pusher_motor_hal.cpp
        APPEND PROPERTY COMPILE_OPTIONS -frtti)
endif()

# Add subdirectories for platform-specific implementations
# add_subdirectory(platform)
