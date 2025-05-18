#ifndef MOCK_SENSORS_FACTORY_H
#define MOCK_SENSORS_FACTORY_H

#include <memory>
#include <vector>
#include "mock_hardware_interfaces.h"

namespace ap {
namespace test {

/**
 * @brief Factory to create configured sensors and mock hardware for testing
 * 
 * This class provides a centralized way to create test hardware configurations
 * for various test scenarios including normal operation, fault conditions,
 * timing violations, and performance edge cases.
 */
class MockSensorsFactory {
public:
    /**
     * @brief Creates a set of sensors for normal operation testing
     * 
     * @return std::vector of configured sensors for normal operation
     */
    static std::vector<std::shared_ptr<AirDataSensor>> createNormalAirDataSensors(int count = 2) {
        std::vector<std::shared_ptr<AirDataSensor>> sensors;
        
        for (int i = 0; i < count; i++) {
            auto sensor = MockHardwareFactory::createMockAirDataSensor("normal");
            sensors.push_back(sensor);
        }
        
        return sensors;
    }
    
    /**
     * @brief Creates a set of inertial sensors for normal operation testing
     * 
     * @return std::vector of configured inertial sensors for normal operation
     */
    static std::vector<std::shared_ptr<InertialSensor>> createNormalInertialSensors(int count = 2) {
        std::vector<std::shared_ptr<InertialSensor>> sensors;
        
        for (int i = 0; i < count; i++) {
            auto sensor = MockHardwareFactory::createMockInertialSensor("normal");
            sensors.push_back(sensor);
        }
        
        return sensors;
    }
    
    /**
     * @brief Creates a scenario with partial sensor failures
     * 
     * Returns a mix of valid and invalid air data sensors to test redundancy logic
     * 
     * @param valid_count Number of valid sensors to create
     * @param invalid_count Number of invalid sensors to create
     * @return std::vector of mixed validity air data sensors
     */
    static std::vector<std::shared_ptr<AirDataSensor>> createPartialFailureAirDataSensors(
            int valid_count = 1, int invalid_count = 1) {
        std::vector<std::shared_ptr<AirDataSensor>> sensors;
        
        for (int i = 0; i < valid_count; i++) {
            auto sensor = MockHardwareFactory::createMockAirDataSensor("normal");
            sensors.push_back(sensor);
        }
        
        for (int i = 0; i < invalid_count; i++) {
            auto sensor = MockHardwareFactory::createMockAirDataSensor("invalid");
            sensors.push_back(sensor);
        }
        
        return sensors;
    }
    
    /**
     * @brief Creates a scenario with partial inertial sensor failures
     * 
     * Returns a mix of valid and invalid inertial sensors to test redundancy logic
     * 
     * @param valid_count Number of valid sensors to create
     * @param invalid_count Number of invalid sensors to create
     * @return std::vector of mixed validity inertial sensors
     */
    static std::vector<std::shared_ptr<InertialSensor>> createPartialFailureInertialSensors(
            int valid_count = 1, int invalid_count = 1) {
        std::vector<std::shared_ptr<InertialSensor>> sensors;
        
        for (int i = 0; i < valid_count; i++) {
            auto sensor = MockHardwareFactory::createMockInertialSensor("normal");
            sensors.push_back(sensor);
        }
        
        for (int i = 0; i < invalid_count; i++) {
            auto sensor = MockHardwareFactory::createMockInertialSensor("invalid");
            sensors.push_back(sensor);
        }
        
        return sensors;
    }
    
    /**
     * @brief Creates sensors for timing and performance testing
     * 
     * @param delay_ms Processing delay to inject for timing tests
     * @return std::vector of air data sensors with timing characteristics
     */
    static std::vector<std::shared_ptr<AirDataSensor>> createTimingTestAirDataSensors(int delay_ms = 30) {
        std::vector<std::shared_ptr<AirDataSensor>> sensors;
        
        // Create sensors with various timing behaviors
        auto fast_sensor = MockHardwareFactory::createMockAirDataSensor("normal");
        
        auto slow_sensor = MockHardwareFactory::createMockAirDataSensor("normal");
        std::shared_ptr<MockAirDataSensor> mock_slow = std::dynamic_pointer_cast<MockAirDataSensor>(slow_sensor);
        if (mock_slow) {
            mock_slow->setReadDelay(delay_ms);
        }
        
        sensors.push_back(fast_sensor);
        sensors.push_back(slow_sensor);
        
        return sensors;
    }
    
    /**
     * @brief Creates noisy sensors for testing data fusion algorithms
     * 
     * @param noise_level Magnitude of noise to apply (0.0-1.0)
     * @return std::vector of noisy air data sensors
     */
    static std::vector<std::shared_ptr<AirDataSensor>> createNoisyAirDataSensors(double noise_level = 0.05) {
        std::vector<std::shared_ptr<AirDataSensor>> sensors;
        
        for (int i = 0; i < 2; i++) {
            auto sensor = MockHardwareFactory::createMockAirDataSensor("normal");
            std::shared_ptr<MockAirDataSensor> mock_sensor = std::dynamic_pointer_cast<MockAirDataSensor>(sensor);
            if (mock_sensor) {
                mock_sensor->enableNoise(true, noise_level);
            }
            sensors.push_back(sensor);
        }
        
        return sensors;
    }
    
    /**
     * @brief Creates inconsistent sensors for testing fault detection
     * 
     * Creates multiple sensors with different readings to test data validation
     * 
     * @return std::vector of air data sensors with inconsistent readings
     */
    static std::vector<std::shared_ptr<AirDataSensor>> createInconsistentAirDataSensors() {
        std::vector<std::shared_ptr<AirDataSensor>> sensors;
        
        // First sensor - normal readings
        auto sensor1 = MockHardwareFactory::createMockAirDataSensor("normal");
        
        // Second sensor - 5% higher airspeed
        auto sensor2 = MockHardwareFactory::createMockAirDataSensor("normal");
        std::shared_ptr<MockAirDataSensor> mock_sensor2 = std::dynamic_pointer_cast<MockAirDataSensor>(sensor2);
        if (mock_sensor2) {
            AirData data;
            data.indicated_airspeed = 250.0 * 1.05;
            data.calibrated_airspeed = 250.0 * 1.05;
            data.true_airspeed = 250.0 * 1.05;
            mock_sensor2->setAirData(data);
        }
        
        // Third sensor - significantly different altitude
        auto sensor3 = MockHardwareFactory::createMockAirDataSensor("normal");
        std::shared_ptr<MockAirDataSensor> mock_sensor3 = std::dynamic_pointer_cast<MockAirDataSensor>(sensor3);
        if (mock_sensor3) {
            mock_sensor3->setIndividualValue("pressure_altitude", 22000.0);  // 2000ft error
            mock_sensor3->setIndividualValue("barometric_altitude", 22000.0);
        }
        
        sensors.push_back(sensor1);
        sensors.push_back(sensor2);
        sensors.push_back(sensor3);
        
        return sensors;
    }
    
    /**
     * @brief Creates sensors for stall protection system testing
     * 
     * @param aoa Angle of attack to simulate
     * @return std::vector of air data sensors configured for stall testing
     */
    static std::vector<std::shared_ptr<AirDataSensor>> createStallTestAirDataSensors(double aoa = 14.0) {
        std::vector<std::shared_ptr<AirDataSensor>> sensors;
        
        for (int i = 0; i < 2; i++) {
            auto sensor = MockHardwareFactory::createMockAirDataSensor("normal");
            std::shared_ptr<MockAirDataSensor> mock_sensor = std::dynamic_pointer_cast<MockAirDataSensor>(sensor);
            if (mock_sensor) {
                mock_sensor->setIndividualValue("angle_of_attack", aoa);
                mock_sensor->setIndividualValue("indicated_airspeed", 120.0); // Low airspeed
            }
            sensors.push_back(sensor);
        }
        
        return sensors;
    }
    
    /**
     * @brief Creates sensors for overspeed protection testing
     * 
     * @param airspeed The indicated airspeed to simulate
     * @return std::vector of air data sensors configured for overspeed testing
     */
    static std::vector<std::shared_ptr<AirDataSensor>> createOverspeedTestAirDataSensors(double airspeed = 350.0) {
        std::vector<std::shared_ptr<AirDataSensor>> sensors;
        
        for (int i = 0; i < 2; i++) {
            auto sensor = MockHardwareFactory::createMockAirDataSensor("normal");
            std::shared_ptr<MockAirDataSensor> mock_sensor = std::dynamic_pointer_cast<MockAirDataSensor>(sensor);
            if (mock_sensor) {
                mock_sensor->setIndividualValue("indicated_airspeed", airspeed);
                mock_sensor->setIndividualValue("calibrated_airspeed", airspeed);
                mock_sensor->setIndividualValue("true_airspeed", airspeed);
                mock_sensor->setIndividualValue("mach", 0.85);
            }
            sensors.push_back(sensor);
        }
        
        return sensors;
    }
    
    /**
     * @brief Creates sensors with dynamic parameter changes
     * 
     * Allows testing of system responses to changing flight conditions
     * 
     * @return std::vector of dynamically changing air data sensors
     */
    static std::vector<std::shared_ptr<AirDataSensor>> createDynamicAirDataSensors() {
        std::vector<std::shared_ptr<AirDataSensor>> sensors;
        
        for (int i = 0; i < 2; i++) {
            auto sensor = MockHardwareFactory::createMockAirDataSensor("normal");
            std::shared_ptr<MockAirDataSensor> mock_sensor = std::dynamic_pointer_cast<MockAirDataSensor>(sensor);
            if (mock_sensor) {
                // Function to gradually increase angle of attack
                mock_sensor->setDynamicParameter("angle_of_attack", 
                    [](double current, double elapsed_sec) {
                        return current + (elapsed_sec * 0.5);  // Increase by 0.5 degrees per second
                    });
                
                // Function to gradually decrease airspeed
                mock_sensor->setDynamicParameter("indicated_airspeed", 
                    [](double current, double elapsed_sec) {
                        return current - (elapsed_sec * 2.0);  // Decrease by 2 knots per second
                    });
            }
            sensors.push_back(sensor);
        }
        
        return sensors;
    }
    
    /**
     * @brief Creates sensors with intermittent failures
     * 
     * Simulates sensors that occasionally provide invalid data
     * 
     * @param failure_rate Probability of failure per read (0.0-1.0)
     * @return std::vector of unreliable air data sensors
     */
    static std::vector<std::shared_ptr<AirDataSensor>> createIntermittentFailureAirDataSensors(double failure_rate = 0.1) {
        std::vector<std::shared_ptr<AirDataSensor>> sensors;
        
        for (int i = 0; i < 2; i++) {
            auto sensor = std::make_shared<IntermittentFailureAirDataSensor>(failure_rate);
            sensors.push_back(sensor);
        }
        
        return sensors;
    }
    
private:
    /**
     * @brief Private helper class for intermittent sensor failures
     */
    class IntermittentFailureAirDataSensor : public MockAirDataSensor {
    public:
        IntermittentFailureAirDataSensor(double failure_rate) 
            : failure_rate_(failure_rate), dist_(0.0, 1.0) {}
        
        AirData read() override {
            // Randomly fail based on failure rate
            if (dist_(gen_) < failure_rate_) {
                simulateFailure();
            }
            
            return MockAirDataSensor::read();
        }
        
    private:
        double failure_rate_;
        std::mt19937 gen_{std::random_device{}()};
        std::uniform_real_distribution<> dist_;
    };
};

} // namespace test
} // namespace ap

#endif // MOCK_SENSORS_FACTORY_H