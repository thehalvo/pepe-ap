# Hardware Abstraction Layer (HAL) Unit Tests
# Tests IR-SIF-03 analog sensor interface driver requirements
# Tests IR-FCC-01, IR-SIF-01, IR-SIF-02, IR-AFDM-04 ARINC 429 driver requirements

# ADC Driver Tests
add_executable(adc_driver_test
    adc_driver_test.cpp
)

target_include_directories(adc_driver_test
    PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/include/hal
    ${CMAKE_SOURCE_DIR}/test
)

target_link_libraries(adc_driver_test
    gtest
    gtest_main
    gmock
    pthread
    hal
)

# Add test to ctest
add_test(NAME ADCDriverTest COMMAND adc_driver_test)

# Set test properties for ADC driver tests
set_tests_properties(ADCDriverTest PROPERTIES
    TIMEOUT 60
    LABELS "hal;adc;ir-sif-03;sr-sif-04;sr-sif-05;do178c;do254"
)

# ARINC 429 Hardware Drivers Tests
# Tests production hardware drivers for HOLT HI-3593, HOLT HI-3598, DDC BU-65170
add_executable(arinc429_hardware_drivers_test
    arinc429_hardware_drivers_test.cpp
)

target_include_directories(arinc429_hardware_drivers_test
    PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/include/hal
    ${CMAKE_SOURCE_DIR}/test
)

target_link_libraries(arinc429_hardware_drivers_test
    gtest
    gtest_main
    gmock
    pthread
    hal
)

# Add test to ctest
add_test(NAME ARINC429HardwareDriversTest COMMAND arinc429_hardware_drivers_test)

# Set test properties for ARINC 429 hardware driver tests
set_tests_properties(ARINC429HardwareDriversTest PROPERTIES
    TIMEOUT 120
    LABELS "hal;arinc429;ir-fcc-01;ir-sif-01;ir-sif-02;ir-afdm-04;pr-sif-01;sr-fcc-03;do178c"
)
