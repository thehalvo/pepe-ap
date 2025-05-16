#include "sensor_interface.h"
#include "data_fusion.h"
#include <iostream>

namespace ap {

// This file would contain more comprehensive built-in tests for sensors and data fusion.
// For now, this is a placeholder with a simple test function.

/**
 * @brief Run built-in tests on sensors and data fusion
 * @param sensor_interface Reference to the sensor interface
 * @param data_fusion Reference to the data fusion manager
 * @return true if all tests pass, false otherwise
 */
bool runSensorAndDataFusionTests(const SensorInterface& sensor_interface, const DataFusionManager& data_fusion) {
    bool all_tests_passed = true;
    
    // Check if we have at least one valid sensor of each type
    int valid_air_data_count = sensor_interface.getValidAirDataSensorCount();
    int valid_inertial_count = sensor_interface.getValidInertialSensorCount();
    
    std::cout << "Valid air data sensors: " << valid_air_data_count << std::endl;
    std::cout << "Valid inertial sensors: " << valid_inertial_count << std::endl;
    
    if (valid_air_data_count == 0) {
        std::cerr << "ERROR: No valid air data sensors" << std::endl;
        all_tests_passed = false;
    }
    
    if (valid_inertial_count == 0) {
        std::cerr << "ERROR: No valid inertial sensors" << std::endl;
        all_tests_passed = false;
    }
    
    // Check if data fusion is valid
    bool data_fusion_valid = data_fusion.isValid();
    std::cout << "Data fusion valid: " << (data_fusion_valid ? "YES" : "NO") << std::endl;
    
    if (!data_fusion_valid) {
        std::cerr << "ERROR: Data fusion not valid" << std::endl;
        all_tests_passed = false;
    }
    
    // Check filter counts
    int valid_filter_count = data_fusion.getValidFilterCount();
    std::cout << "Valid filters: " << valid_filter_count << std::endl;
    
    if (valid_filter_count == 0) {
        std::cerr << "ERROR: No valid data fusion filters" << std::endl;
        all_tests_passed = false;
    }
    
    // In a real implementation, we would run more comprehensive tests:
    // - Sensor accuracy checks
    // - Sensor noise checks
    // - Sensor response time checks
    // - Data fusion accuracy checks
    // - Failover tests
    // - Performance checks
    
    return all_tests_passed;
}

} // namespace ap