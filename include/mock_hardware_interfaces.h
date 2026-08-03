#ifndef MOCK_HARDWARE_INTERFACES_H
#define MOCK_HARDWARE_INTERFACES_H

#include "sensor_interface.h"
#include "flight_control_computer.h"
#include <memory>
#include <map>
#include <chrono>
#include <functional>
#include <mutex>

namespace ap {
namespace test {

class MockAirDataSensor : public AirDataSensor {
public:
    MockAirDataSensor() : valid_(true), noise_enabled_(false), noise_level_(0.0) {
        last_update_time_ = std::chrono::steady_clock::now();
    }

    void simulateFailure() {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        valid_ = false;
    }
    void setValid(bool valid) {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        valid_ = valid;
    }
    void enableNoise(bool enable, double level = 0.1) {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        noise_enabled_ = enable;
        noise_level_ = level;
    }
    void enableNoise(bool enable) {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        noise_enabled_ = enable;
    }

    void setAirspeed(double airspeed) {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        airspeed_ = airspeed;
    }
    void setAltitude(double altitude) {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        altitude_ = altitude;
    }
    void setAoA(double aoa) {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        aoa_ = aoa;
    }
    void setSideslip(double sideslip) {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        sideslip_ = sideslip;
    }

    void setDynamicParameter(const std::string& param, double rate, double target) {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        dynamic_params_[param] = {rate, target};
    }

    template<typename Func>
    void setDynamicParameter(const std::string& param, Func callback) {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        const std::string normalized = normalizeParameterName(param);
        dynamic_callbacks_[normalized] = {
            std::function<double(double, double)>(callback),
            getCurrentValue(normalized),
            std::chrono::steady_clock::now()
        };
    }

    void setIndividualValue(const std::string& param, double value) {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        const std::string normalized = normalizeParameterName(param);
        individual_values_[normalized] = value;
        if (normalized == "airspeed") airspeed_ = value;
        else if (normalized == "altitude") altitude_ = value;
        else if (normalized == "aoa") aoa_ = value;
        else if (normalized == "mach") mach_ = value;
    }

    StatusCode initialize() override { return StatusCode::SUCCESS; }
    StatusCode read() override {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        const auto now = std::chrono::steady_clock::now();
        for (const auto& [parameter, dynamic] : dynamic_callbacks_) {
            const double elapsed = std::chrono::duration<double>(now - dynamic.start_time).count();
            setIndividualValue(parameter, dynamic.callback(dynamic.initial_value, elapsed));
        }
        last_update_time_ = std::chrono::steady_clock::now();
        return StatusCode::SUCCESS;
    }
    bool isValid() const override {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        return valid_;
    }
    std::chrono::steady_clock::time_point getLastUpdateTime() const override {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        return last_update_time_;
    }

    Knots getAirspeed() const override {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        return airspeed_;
    }
    Feet getAltitude() const override {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        return altitude_;
    }
    Degrees getAngleOfAttack() const override {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        return aoa_;
    }
    Degrees getSideslipAngle() const override {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        return sideslip_;
    }

    double getMach() const override {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        return mach_;
    }

private:
    bool valid_;
    bool noise_enabled_;
    double noise_level_;
    Knots airspeed_ = 250.0;
    Feet altitude_ = 10000.0;
    Degrees aoa_ = 3.0;
    Degrees sideslip_ = 0.0;
    double mach_ = 0.0;
    std::chrono::steady_clock::time_point last_update_time_;
    mutable std::recursive_mutex mutex_;
    std::map<std::string, std::pair<double, double>> dynamic_params_;
    std::map<std::string, double> individual_values_;

    struct DynamicCallback {
        std::function<double(double, double)> callback;
        double initial_value;
        std::chrono::steady_clock::time_point start_time;
    };
    std::map<std::string, DynamicCallback> dynamic_callbacks_;

    static std::string normalizeParameterName(const std::string& parameter) {
        if (parameter == "indicated_airspeed") return "airspeed";
        if (parameter == "pressure_altitude") return "altitude";
        if (parameter == "angle_of_attack") return "aoa";
        return parameter;
    }

    double getCurrentValue(const std::string& parameter) const {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        if (parameter == "airspeed") return airspeed_;
        if (parameter == "altitude") return altitude_;
        if (parameter == "aoa") return aoa_;
        if (parameter == "sideslip") return sideslip_;
        if (parameter == "mach") return mach_;
        return 0.0;
    }
};

class MockInertialSensor : public InertialSensor {
public:
    MockInertialSensor() : valid_(true), noise_enabled_(false), noise_level_(0.0) {
        last_update_time_ = std::chrono::steady_clock::now();
    }

    void setValid(bool valid) {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        valid_ = valid;
    }
    void enableNoise(bool enable, double level = 0.1) {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        noise_enabled_ = enable;
        noise_level_ = level;
    }
    void enableNoise(bool enable) {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        noise_enabled_ = enable;
    }

    void setPitch(double pitch) {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        attitude_.pitch = pitch;
    }
    void setRoll(double roll) {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        attitude_.roll = roll;
    }
    void setHeading(double heading) {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        attitude_.yaw = heading;
    }
    void setAttitude(const Attitude& attitude) {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        attitude_ = attitude;
    }

    void setIndividualValue(const std::string& parameter, double value) {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        if (parameter == "pitch") attitude_.pitch = value;
        else if (parameter == "roll") attitude_.roll = value;
        else if (parameter == "heading" || parameter == "yaw") attitude_.yaw = value;
        else if (parameter == "load_factor_z") nz_ = value;
    }

    template<typename Func>
    void setDynamicParameter(const std::string& parameter, Func callback) {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        dynamic_callbacks_[parameter] = {
            std::function<double(double, double)>(callback),
            getCurrentValue(parameter),
            std::chrono::steady_clock::now()
        };
    }

    StatusCode initialize() override { return StatusCode::SUCCESS; }
    StatusCode read() override {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        const auto now = std::chrono::steady_clock::now();
        for (const auto& [parameter, dynamic] : dynamic_callbacks_) {
            const double elapsed = std::chrono::duration<double>(now - dynamic.start_time).count();
            setIndividualValue(parameter, dynamic.callback(dynamic.initial_value, elapsed));
        }
        last_update_time_ = std::chrono::steady_clock::now();
        return StatusCode::SUCCESS;
    }
    bool isValid() const override {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        return valid_;
    }
    std::chrono::steady_clock::time_point getLastUpdateTime() const override {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        return last_update_time_;
    }

    Attitude getAttitude() const override {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        return attitude_;
    }

    void getAngularRates(DegreesPerSecond& pitch_rate, DegreesPerSecond& roll_rate, DegreesPerSecond& yaw_rate) const override {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        pitch_rate = pitch_rate_;
        roll_rate = roll_rate_;
        yaw_rate = yaw_rate_;
    }

    void getAccelerations(double& nx, double& ny, double& nz) const override {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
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
    mutable std::recursive_mutex mutex_;

    struct DynamicCallback {
        std::function<double(double, double)> callback;
        double initial_value;
        std::chrono::steady_clock::time_point start_time;
    };
    std::map<std::string, DynamicCallback> dynamic_callbacks_;

    double getCurrentValue(const std::string& parameter) const {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        if (parameter == "pitch") return attitude_.pitch;
        if (parameter == "roll") return attitude_.roll;
        if (parameter == "heading" || parameter == "yaw") return attitude_.yaw;
        if (parameter == "load_factor_z") return nz_;
        return 0.0;
    }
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
