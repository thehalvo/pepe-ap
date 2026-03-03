# Hardware Abstraction Layer (HAL) Unit Tests
# Tests IR-SIF-03 analog sensor interface driver requirements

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
