#ifndef MOCK_HARDWARE_INTERFACES_H
#define MOCK_HARDWARE_INTERFACES_H

#include "sensor_interface.h"
#include "flight_control_computer.h"
#include <memory>
#include <map>
#include <chrono>

namespace ap {
namespace test {

class MockAirDataSensor : public AirDataSensor {
public:
    MockAirDataSensor() : valid_(true), noise_enabled_(false), noise_level_(0.0) {
        last_update_time_ = std::chrono::steady_clock::now();
    }

    void simulateFailure() { valid_ = false; }
    void setValid(bool valid) { valid_ = valid; }
    void enableNoise(bool enable, double level = 0.1) {
        noise_enabled_ = enable;
        noise_level_ = level;
    }
    void enableNoise(bool enable) { noise_enabled_ = enable; }

    void setAirspeed(double airspeed) { airspeed_ = airspeed; }
    void setAltitude(double altitude) { altitude_ = altitude; }
    void setAoA(double aoa) { aoa_ = aoa; }
    void setSideslip(double sideslip) { sideslip_ = sideslip; }

    void setDynamicParameter(const std::string& param, double rate, double target) {
        dynamic_params_[param] = {rate, target};
    }

    template<typename Func>
    void setDynamicParameter(const std::string& param, Func callback) {
        (void)param;
        (void)callback;
    }

    void setIndividualValue(const std::string& param, double value) {
        individual_values_[param] = value;
        if (param == "airspeed") airspeed_ = value;
        else if (param == "altitude") altitude_ = value;
        else if (param == "aoa") aoa_ = value;
    }

    StatusCode initialize() override { return StatusCode::SUCCESS; }
    StatusCode read() override {
        last_update_time_ = std::chrono::steady_clock::now();
        return StatusCode::SUCCESS;
    }
    bool isValid() const override { return valid_; }
    std::chrono::steady_clock::time_point getLastUpdateTime() const override { return last_update_time_; }

    Knots getAirspeed() const override { return airspeed_; }
    Feet getAltitude() const override { return altitude_; }
    Degrees getAngleOfAttack() const override { return aoa_; }
    Degrees getSideslipAngle() const override { return sideslip_; }

private:
    bool valid_;
    bool noise_enabled_;
    double noise_level_;
    Knots airspeed_ = 250.0;
    Feet altitude_ = 10000.0;
    Degrees aoa_ = 3.0;
    Degrees sideslip_ = 0.0;
    std::chrono::steady_clock::time_point last_update_time_;
    std::map<std::string, std::pair<double, double>> dynamic_params_;
    std::map<std::string, double> individual_values_;
};

class MockInertialSensor : public InertialSensor {
public:
    MockInertialSensor() : valid_(true), noise_enabled_(false), noise_level_(0.0) {
        last_update_time_ = std::chrono::steady_clock::now();
    }

    void setValid(bool valid) { valid_ = valid; }
    void enableNoise(bool enable, double level = 0.1) {
        noise_enabled_ = enable;
        noise_level_ = level;
    }
    void enableNoise(bool enable) { noise_enabled_ = enable; }

    void setPitch(double pitch) { attitude_.pitch = pitch; }
    void setRoll(double roll) { attitude_.roll = roll; }
    void setHeading(double heading) { attitude_.yaw = heading; }
    void setAttitude(const Attitude& attitude) { attitude_ = attitude; }

    StatusCode initialize() override { return StatusCode::SUCCESS; }
    StatusCode read() override {
        last_update_time_ = std::chrono::steady_clock::now();
        return StatusCode::SUCCESS;
    }
    bool isValid() const override { return valid_; }
    std::chrono::steady_clock::time_point getLastUpdateTime() const override { return last_update_time_; }

    Attitude getAttitude() const override { return attitude_; }

    void getAngularRates(DegreesPerSecond& pitch_rate, DegreesPerSecond& roll_rate, DegreesPerSecond& yaw_rate) const override {
        pitch_rate = pitch_rate_;
        roll_rate = roll_rate_;
        yaw_rate = yaw_rate_;
    }

    void getAccelerations(double& nx, double& ny, double& nz) const override {
        nx = nx_;
        ny = ny_;
        nz = nz_;
    }

private:
    bool valid_;
    bool noise_enabled_;
    double noise_level_;
    Attitude attitude_{0.0, 0.0, 90.0};
    DegreesPerSecond pitch_rate_ = 0.0;
    DegreesPerSecond roll_rate_ = 0.0;
    DegreesPerSecond yaw_rate_ = 0.0;
    double nx_ = 0.0;
    double ny_ = 0.0;
    double nz_ = 1.0;
    std::chrono::steady_clock::time_point last_update_time_;
};

class MockFlightControlComputer {
public:
    MockFlightControlComputer() = default;

    void injectFault(const std::string& component, const std::string& fault_type) {
        active_faults_[component] = fault_type;
    }

    void clearFaults() {
        active_faults_.clear();
    }

    bool hasFault(const std::string& component) const {
        return active_faults_.find(component) != active_faults_.end();
    }

private:
    std::map<std::string, std::string> active_faults_;
};

} // namespace test
} // namespace ap

#endif // MOCK_HARDWARE_INTERFACES_H
