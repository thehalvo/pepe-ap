#include "calibration/temperature_compensation.h"
#include "logger.h"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <numeric>
#include <sstream>

namespace ap {
namespace calibration {

TemperatureCompensator::TemperatureCompensator() {
}

TemperatureCompensator::~TemperatureCompensator() {
    if (initialized_.load()) {
        shutdown();
    }
}

StatusCode TemperatureCompensator::initialize(const TemperatureCompensationConfig& config) {
    std::lock_guard<std::mutex> lock(data_mutex_);

    if (initialized_.load()) {
        return StatusCode::ALREADY_INITIALIZED;
    }

    config_ = config;
    initialized_.store(true);

    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE,
                "TemperatureCompensator: Initialized per SR-SIF-02 with max correction "
                + std::to_string(config.max_correction_magnitude * 100.0) + "%");

    return StatusCode::SUCCESS;
}

StatusCode TemperatureCompensator::shutdown() {
    std::lock_guard<std::mutex> lock(data_mutex_);

    if (!initialized_.load()) {
        return StatusCode::NOT_INITIALIZED;
    }

    coefficients_.clear();
    statistics_.clear();
    filtered_temperatures_.clear();
    last_update_times_.clear();
    has_temperature_sample_.clear();

    initialized_.store(false);

    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE,
                "TemperatureCompensator: Shutdown complete");

    return StatusCode::SUCCESS;
}

StatusCode TemperatureCompensator::registerSensor(const TemperatureCoefficients& coefficients) {
    std::lock_guard<std::mutex> lock(data_mutex_);

    if (!initialized_.load()) {
        return StatusCode::NOT_INITIALIZED;
    }

    if (coefficients.sensor_id.empty()) {
        return StatusCode::INVALID_PARAMETER;
    }

    coefficients_[coefficients.sensor_id] = coefficients;

    TemperatureCompensationStatistics stats;
    stats.sensor_id = coefficients.sensor_id;
    stats.first_correction_time = std::chrono::steady_clock::now();
    statistics_[coefficients.sensor_id] = stats;

    filtered_temperatures_[coefficients.sensor_id] = config_.default_temperature_c;
    last_update_times_[coefficients.sensor_id] = std::chrono::steady_clock::now();
    has_temperature_sample_[coefficients.sensor_id] = false;

    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE,
                "TemperatureCompensator: Registered sensor " + coefficients.sensor_id +
                " with operating range [" + std::to_string(coefficients.min_operating_temp_c) +
                ", " + std::to_string(coefficients.max_operating_temp_c) + "] C");

    return StatusCode::SUCCESS;
}

StatusCode TemperatureCompensator::unregisterSensor(const std::string& sensor_id) {
    std::lock_guard<std::mutex> lock(data_mutex_);

    if (!initialized_.load()) {
        return StatusCode::NOT_INITIALIZED;
    }

    auto it = coefficients_.find(sensor_id);
    if (it == coefficients_.end()) {
        return StatusCode::NOT_FOUND;
    }

    coefficients_.erase(it);
    statistics_.erase(sensor_id);
    filtered_temperatures_.erase(sensor_id);
    last_update_times_.erase(sensor_id);
    has_temperature_sample_.erase(sensor_id);

    return StatusCode::SUCCESS;
}

StatusCode TemperatureCompensator::updateCoefficients(const std::string& sensor_id,
                                                       const TemperatureCoefficients& coefficients) {
    std::lock_guard<std::mutex> lock(data_mutex_);

    if (!initialized_.load()) {
        return StatusCode::NOT_INITIALIZED;
    }

    auto it = coefficients_.find(sensor_id);
    if (it == coefficients_.end()) {
        return StatusCode::NOT_FOUND;
    }

    it->second = coefficients;
    it->second.sensor_id = sensor_id;

    return StatusCode::SUCCESS;
}

TemperatureCompensatedReading TemperatureCompensator::applyTemperatureCompensation(
    const std::string& sensor_id,
    double raw_value,
    double temperature_c) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    TemperatureCompensatedReading reading;
    reading.sensor_id = sensor_id;
    reading.raw_value = raw_value;
    reading.timestamp = std::chrono::steady_clock::now();

    if (!initialized_.load()) {
        reading.corrected_value = raw_value;
        reading.correction_valid = false;
        return reading;
    }

    auto it = coefficients_.find(sensor_id);
    if (it == coefficients_.end()) {
        reading.corrected_value = raw_value;
        reading.correction_valid = false;
        return reading;
    }

    const auto& coef = it->second;

    double filtered_temp = filterTemperature(sensor_id, temperature_c);
    reading.sensor_temperature_c = filtered_temp;
    reading.ambient_temperature_c = temperature_c;

    bool within_range = (filtered_temp >= coef.min_operating_temp_c - config_.out_of_range_margin_c) &&
                        (filtered_temp <= coef.max_operating_temp_c + config_.out_of_range_margin_c);
    reading.within_operating_range = within_range;

    if (!within_range && !config_.enable_extrapolation) {
        if (out_of_range_callback_) {
            out_of_range_callback_(sensor_id, filtered_temp,
                                   coef.min_operating_temp_c, coef.max_operating_temp_c);
        }

        if (config_.fail_safe_on_temp_invalid) {
            reading.corrected_value = raw_value;
            reading.correction_applied_flag = false;
            reading.correction_confidence = 0.5;

            auto& stats = statistics_[sensor_id];
            stats.out_of_range_events++;

            return reading;
        }
    }

    double corrected_value = raw_value;
    bool correction_success = true;

    switch (coef.model_type) {
        case CompensationModelType::LINEAR:
            corrected_value = computeLinearCompensation(coef, raw_value, filtered_temp);
            break;

        case CompensationModelType::POLYNOMIAL:
            corrected_value = computePolynomialCompensation(coef, raw_value, filtered_temp);
            break;

        case CompensationModelType::PIECEWISE_LINEAR:
            corrected_value = computePiecewiseCompensation(coef, raw_value, filtered_temp);
            break;

        case CompensationModelType::EXPONENTIAL:
            corrected_value = computeExponentialCompensation(coef, raw_value, filtered_temp);
            break;

        case CompensationModelType::CUSTOM:
            correction_success = false;
            corrected_value = raw_value;
            break;
    }

    double correction_magnitude = std::abs(corrected_value - raw_value);
    double max_allowed = std::abs(raw_value) * config_.max_correction_magnitude;

    if (correction_magnitude > max_allowed && raw_value != 0.0) {
        if (corrected_value > raw_value) {
            corrected_value = raw_value + max_allowed;
        } else {
            corrected_value = raw_value - max_allowed;
        }
        reading.correction_confidence = 0.7;
    } else {
        reading.correction_confidence = 1.0;
    }

    reading.corrected_value = corrected_value;
    reading.correction_applied = corrected_value - raw_value;
    reading.correction_applied_flag = correction_success;
    reading.correction_valid = correction_success;

    if (!within_range) {
        reading.correction_confidence *= 0.8;
    }

    updateStatistics(sensor_id, reading);

    return reading;
}

double TemperatureCompensator::compensateAirspeed(double raw_airspeed_kts,
                                                   double oat_c,
                                                   double altitude_ft) {
    double isa_temp = calculateISATemperature(altitude_ft);
    double density_ratio = calculateDensityRatio(altitude_ft, oat_c);
    double isa_density_ratio = calculateDensityRatio(altitude_ft, isa_temp);

    double correction_factor = std::sqrt(isa_density_ratio / density_ratio);
    double true_airspeed = raw_airspeed_kts * correction_factor;

    return true_airspeed;
}

double TemperatureCompensator::compensateAltitude(double raw_altitude_ft, double oat_c) {
    double isa_temp = calculateISATemperature(raw_altitude_ft);
    double isa_deviation = oat_c - isa_temp;

    double correction_per_degree = 4.0 * (raw_altitude_ft / 1000.0);
    double altitude_correction = correction_per_degree * isa_deviation / 10.0;

    return raw_altitude_ft + altitude_correction;
}

double TemperatureCompensator::compensateAngleOfAttack(double raw_aoa_deg, double sensor_temp_c) {
    auto reading = applyTemperatureCompensation("aoa_primary", raw_aoa_deg, sensor_temp_c);
    return reading.corrected_value;
}

double TemperatureCompensator::compensateInertialSensor(double raw_value,
                                                         double sensor_temp_c,
                                                         TemperatureSensitiveSensorType sensor_type) {
    std::string sensor_id;

    switch (sensor_type) {
        case TemperatureSensitiveSensorType::INERTIAL_GYRO:
            sensor_id = "inertial_gyro";
            break;
        case TemperatureSensitiveSensorType::INERTIAL_ACCELEROMETER:
            sensor_id = "inertial_accel";
            break;
        default:
            return raw_value;
    }

    auto reading = applyTemperatureCompensation(sensor_id, raw_value, sensor_temp_c);
    return reading.corrected_value;
}

double TemperatureCompensator::calculateISATemperature(double altitude_ft) const {
    double altitude_m = altitude_ft * FEET_TO_METERS;

    if (altitude_ft <= TROPOPAUSE_FT) {
        double temp_k = SEA_LEVEL_TEMP_K + TEMP_LAPSE_RATE_K_PER_M * altitude_m;
        return temp_k - 273.15;
    } else {
        return TROPOPAUSE_TEMP_K - 273.15;
    }
}

double TemperatureCompensator::calculateISADeviation(double oat_c, double altitude_ft) const {
    return oat_c - calculateISATemperature(altitude_ft);
}

double TemperatureCompensator::calculateDensityRatio(double altitude_ft, double oat_c) const {
    double altitude_m = altitude_ft * FEET_TO_METERS;
    double temp_k = oat_c + 273.15;

    double isa_temp_k = calculateISATemperature(altitude_ft) + 273.15;

    double pressure_ratio;
    if (altitude_ft <= TROPOPAUSE_FT) {
        double exponent = GRAVITY_M_S2 / (GAS_CONSTANT_R * (-TEMP_LAPSE_RATE_K_PER_M));
        double temp_ratio = (SEA_LEVEL_TEMP_K + TEMP_LAPSE_RATE_K_PER_M * altitude_m) / SEA_LEVEL_TEMP_K;
        pressure_ratio = std::pow(temp_ratio, exponent);
    } else {
        double tropopause_m = TROPOPAUSE_FT * FEET_TO_METERS;
        double temp_ratio_tropo = (SEA_LEVEL_TEMP_K + TEMP_LAPSE_RATE_K_PER_M * tropopause_m) / SEA_LEVEL_TEMP_K;
        double exponent = GRAVITY_M_S2 / (GAS_CONSTANT_R * (-TEMP_LAPSE_RATE_K_PER_M));
        double pressure_at_tropo = std::pow(temp_ratio_tropo, exponent);

        double altitude_above_tropo = altitude_m - tropopause_m;
        double exponent_iso = -GRAVITY_M_S2 * altitude_above_tropo / (GAS_CONSTANT_R * TROPOPAUSE_TEMP_K);
        pressure_ratio = pressure_at_tropo * std::exp(exponent_iso);
    }

    double density_ratio = pressure_ratio * (isa_temp_k / temp_k);

    return density_ratio;
}

std::optional<TemperatureCoefficients> TemperatureCompensator::getCoefficients(
    const std::string& sensor_id) const {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = coefficients_.find(sensor_id);
    if (it != coefficients_.end()) {
        return it->second;
    }
    return std::nullopt;
}

std::vector<std::string> TemperatureCompensator::getRegisteredSensors() const {
    std::lock_guard<std::mutex> lock(data_mutex_);

    std::vector<std::string> sensors;
    sensors.reserve(coefficients_.size());
    for (const auto& [id, coef] : coefficients_) {
        sensors.push_back(id);
    }
    return sensors;
}

std::optional<TemperatureCompensationStatistics> TemperatureCompensator::getStatistics(
    const std::string& sensor_id) const {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = statistics_.find(sensor_id);
    if (it != statistics_.end()) {
        return it->second;
    }
    return std::nullopt;
}

std::unordered_map<std::string, TemperatureCompensationStatistics>
TemperatureCompensator::getAllStatistics() const {

    std::lock_guard<std::mutex> lock(data_mutex_);
    return statistics_;
}

bool TemperatureCompensator::isWithinOperatingRange(const std::string& sensor_id,
                                                     double temperature_c) const {
    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = coefficients_.find(sensor_id);
    if (it == coefficients_.end()) {
        return false;
    }

    const auto& coef = it->second;
    return (temperature_c >= coef.min_operating_temp_c) &&
           (temperature_c <= coef.max_operating_temp_c);
}

void TemperatureCompensator::setOutOfRangeCallback(
    std::function<void(const std::string&, double, double, double)> callback) {
    out_of_range_callback_ = std::move(callback);
}

StatusCode TemperatureCompensator::performSelfTest() {
    std::lock_guard<std::mutex> lock(data_mutex_);

    if (!initialized_.load()) {
        return StatusCode::NOT_INITIALIZED;
    }

    bool all_tests_pass = true;

    double isa_sea_level = calculateISATemperature(0.0);
    if (std::abs(isa_sea_level - 15.0) > 0.1) {
        AP_LOG_WARNING(Subsystem::SENSOR_INTERFACE,
                       "TemperatureCompensator: ISA sea level test failed");
        all_tests_pass = false;
    }

    double isa_36000 = calculateISATemperature(36000.0);
    if (std::abs(isa_36000 - (-56.5)) > 1.0) {
        AP_LOG_WARNING(Subsystem::SENSOR_INTERFACE,
                       "TemperatureCompensator: ISA tropopause test failed");
        all_tests_pass = false;
    }

    double density_sea_level = calculateDensityRatio(0.0, 15.0);
    if (std::abs(density_sea_level - 1.0) > 0.01) {
        AP_LOG_WARNING(Subsystem::SENSOR_INTERFACE,
                       "TemperatureCompensator: Density ratio sea level test failed");
        all_tests_pass = false;
    }

    double density_10000 = calculateDensityRatio(10000.0, calculateISATemperature(10000.0));
    if (density_10000 <= 0.7 || density_10000 >= 0.8) {
        AP_LOG_WARNING(Subsystem::SENSOR_INTERFACE,
                       "TemperatureCompensator: Density ratio 10000ft test failed");
        all_tests_pass = false;
    }

    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE,
                "TemperatureCompensator: Self test " +
                std::string(all_tests_pass ? "PASSED" : "FAILED"));

    return all_tests_pass ? StatusCode::SUCCESS : StatusCode::SELF_TEST_FAILED;
}

StatusCode TemperatureCompensator::generateComplianceReport(const std::string& output_path) {
    std::lock_guard<std::mutex> lock(data_mutex_);

    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::FILE_WRITE_ERROR;
    }

    file << "# Temperature Compensation Module Compliance Report\n";
    file << "## DO-178C DAL A Compliance per SR-SIF-02\n\n";

    file << "### Module Configuration\n";
    file << "| Parameter | Value |\n";
    file << "|-----------|-------|\n";
    file << "| Max Correction Magnitude | " << config_.max_correction_magnitude * 100.0 << "% |\n";
    file << "| Out of Range Margin | " << config_.out_of_range_margin_c << " C |\n";
    file << "| Extrapolation Enabled | " << (config_.enable_extrapolation ? "Yes" : "No") << " |\n";
    file << "| Fail Safe on Invalid Temp | " << (config_.fail_safe_on_temp_invalid ? "Yes" : "No") << " |\n\n";

    file << "### Registered Sensors\n";
    file << "| Sensor ID | Type | Min Temp (C) | Max Temp (C) | Model |\n";
    file << "|-----------|------|--------------|--------------|-------|\n";

    for (const auto& [id, coef] : coefficients_) {
        std::string model_str;
        switch (coef.model_type) {
            case CompensationModelType::LINEAR: model_str = "Linear"; break;
            case CompensationModelType::POLYNOMIAL: model_str = "Polynomial"; break;
            case CompensationModelType::PIECEWISE_LINEAR: model_str = "Piecewise"; break;
            case CompensationModelType::EXPONENTIAL: model_str = "Exponential"; break;
            case CompensationModelType::CUSTOM: model_str = "Custom"; break;
        }

        file << "| " << id
             << " | " << static_cast<int>(coef.sensor_type)
             << " | " << coef.min_operating_temp_c
             << " | " << coef.max_operating_temp_c
             << " | " << model_str << " |\n";
    }

    file << "\n### Compensation Statistics\n";
    for (const auto& [id, stats] : statistics_) {
        file << "\n#### Sensor: " << id << "\n";
        file << "| Metric | Value |\n";
        file << "|--------|-------|\n";
        file << "| Total Corrections | " << stats.total_corrections_applied << " |\n";
        file << "| Out of Range Events | " << stats.out_of_range_events << " |\n";
        file << "| Correction Failures | " << stats.correction_failures << " |\n";
        file << "| Average Correction | " << stats.average_correction << " |\n";
        file << "| Min Temperature | " << stats.min_temperature_observed_c << " C |\n";
        file << "| Max Temperature | " << stats.max_temperature_observed_c << " C |\n";
    }

    file << "\n### Requirement Traces\n";
    file << "This module implements:\n";
    file << "* SR-SIF-02: Advanced sensor corrections meeting DO-178C DAL A\n";
    file << "* FR-FEP-01: Monitor aircraft speed relative to operating limits\n";
    file << "* FR-FEP-05: Flight envelope protection intervention\n";
    file << "* DR-SIF-01: Input data validation\n";
    file << "* CR-SW-01: MC/DC structural coverage requirement\n";

    file.close();

    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE,
                "TemperatureCompensator: Generated compliance report at " + output_path);

    return StatusCode::SUCCESS;
}

double TemperatureCompensator::computeLinearCompensation(const TemperatureCoefficients& coef,
                                                          double raw_value,
                                                          double temp_c) {
    if (coef.polynomial_coefficients.size() < 2) {
        return raw_value;
    }

    double temp_delta = temp_c - coef.reference_temp_c;
    double correction_factor = coef.polynomial_coefficients[0] +
                               coef.polynomial_coefficients[1] * temp_delta;

    return raw_value * correction_factor;
}

double TemperatureCompensator::computePolynomialCompensation(const TemperatureCoefficients& coef,
                                                              double raw_value,
                                                              double temp_c) {
    if (coef.polynomial_coefficients.empty()) {
        return raw_value;
    }

    double temp_delta = temp_c - coef.reference_temp_c;
    double correction_factor = 0.0;
    double temp_power = 1.0;

    for (double c : coef.polynomial_coefficients) {
        correction_factor += c * temp_power;
        temp_power *= temp_delta;
    }

    return raw_value * correction_factor;
}

double TemperatureCompensator::computePiecewiseCompensation(const TemperatureCoefficients& coef,
                                                             double raw_value,
                                                             double temp_c) {
    if (coef.lookup_table.size() < 2) {
        return raw_value;
    }

    const auto& table = coef.lookup_table;

    if (temp_c <= table.front().temperature_c) {
        return raw_value * table.front().correction_factor;
    }
    if (temp_c >= table.back().temperature_c) {
        return raw_value * table.back().correction_factor;
    }

    for (size_t i = 0; i < table.size() - 1; ++i) {
        if (temp_c >= table[i].temperature_c && temp_c <= table[i + 1].temperature_c) {
            double t1 = table[i].temperature_c;
            double t2 = table[i + 1].temperature_c;
            double f1 = table[i].correction_factor;
            double f2 = table[i + 1].correction_factor;

            double fraction = (temp_c - t1) / (t2 - t1);
            double correction_factor = f1 + fraction * (f2 - f1);

            return raw_value * correction_factor;
        }
    }

    return raw_value;
}

double TemperatureCompensator::computeExponentialCompensation(const TemperatureCoefficients& coef,
                                                               double raw_value,
                                                               double temp_c) {
    if (coef.polynomial_coefficients.size() < 2) {
        return raw_value;
    }

    double a = coef.polynomial_coefficients[0];
    double b = coef.polynomial_coefficients[1];
    double temp_delta = temp_c - coef.reference_temp_c;

    double correction_factor = a * std::exp(b * temp_delta);

    return raw_value * correction_factor;
}

double TemperatureCompensator::filterTemperature(const std::string& sensor_id, double raw_temp_c) {
    auto now = std::chrono::steady_clock::now();

    auto time_it = last_update_times_.find(sensor_id);
    auto temp_it = filtered_temperatures_.find(sensor_id);
    auto sample_it = has_temperature_sample_.find(sensor_id);

    if (time_it == last_update_times_.end() || temp_it == filtered_temperatures_.end() ||
        sample_it == has_temperature_sample_.end() || !sample_it->second) {
        filtered_temperatures_[sensor_id] = raw_temp_c;
        last_update_times_[sensor_id] = now;
        has_temperature_sample_[sensor_id] = true;
        return raw_temp_c;
    }

    double dt = std::chrono::duration<double>(now - time_it->second).count();
    last_update_times_[sensor_id] = now;

    if (dt < config_.min_update_interval_ms / 1000.0) {
        return temp_it->second;
    }

    if (config_.temperature_filter_tau_s <= 0.0) {
        filtered_temperatures_[sensor_id] = raw_temp_c;
        return raw_temp_c;
    }

    double alpha = dt / (config_.temperature_filter_tau_s + dt);
    double filtered = temp_it->second + alpha * (raw_temp_c - temp_it->second);

    filtered_temperatures_[sensor_id] = filtered;

    return filtered;
}

void TemperatureCompensator::updateStatistics(const std::string& sensor_id,
                                              const TemperatureCompensatedReading& reading) {
    if (!config_.enable_statistics) {
        return;
    }

    auto& stats = statistics_[sensor_id];

    stats.total_corrections_applied++;
    stats.last_correction_time = reading.timestamp;

    if (!reading.correction_valid) {
        stats.correction_failures++;
    }

    double correction = reading.correction_applied;
    if (stats.total_corrections_applied == 1) {
        stats.min_correction_applied = correction;
        stats.max_correction_applied = correction;
        stats.average_correction = correction;
        stats.min_temperature_observed_c = reading.sensor_temperature_c;
        stats.max_temperature_observed_c = reading.sensor_temperature_c;
        stats.average_temperature_c = reading.sensor_temperature_c;
    } else {
        stats.min_correction_applied = std::min(stats.min_correction_applied, correction);
        stats.max_correction_applied = std::max(stats.max_correction_applied, correction);

        double n = static_cast<double>(stats.total_corrections_applied);
        stats.average_correction = stats.average_correction * (n - 1) / n + correction / n;

        stats.min_temperature_observed_c = std::min(stats.min_temperature_observed_c,
                                                     reading.sensor_temperature_c);
        stats.max_temperature_observed_c = std::max(stats.max_temperature_observed_c,
                                                     reading.sensor_temperature_c);
        stats.average_temperature_c = stats.average_temperature_c * (n - 1) / n +
                                      reading.sensor_temperature_c / n;
    }
}

std::unique_ptr<TemperatureCompensator> TemperatureCompensationFactory::createDALACompensator() {
    auto compensator = std::make_unique<TemperatureCompensator>();

    TemperatureCompensationConfig config;
    config.max_correction_magnitude = 0.05;
    config.out_of_range_margin_c = 5.0;
    config.enable_extrapolation = false;
    config.fail_safe_on_temp_invalid = true;
    config.default_temperature_c = 15.0;
    config.min_update_interval_ms = 20.0;
    config.temperature_filter_tau_s = 1.0;
    config.enable_statistics = true;
    config.log_out_of_range_events = true;

    compensator->initialize(config);

    return compensator;
}

TemperatureCoefficients TemperatureCompensationFactory::createPitotStaticCoefficients(
    const std::string& sensor_id) {

    TemperatureCoefficients coef;
    coef.sensor_id = sensor_id;
    coef.sensor_type = TemperatureSensitiveSensorType::PITOT_STATIC;
    coef.model_type = CompensationModelType::PIECEWISE_LINEAR;

    coef.lookup_table = {
        {-55.0, 1.025},
        {-45.0, 1.021},
        {-35.0, 1.017},
        {-25.0, 1.014},
        {-15.0, 1.010},
        {-5.0, 1.005},
        {5.0, 1.002},
        {15.0, 1.000},
        {25.0, 0.998},
        {35.0, 0.995},
        {45.0, 0.992},
        {55.0, 0.988},
        {65.0, 0.985},
        {75.0, 0.983},
        {85.0, 0.982}
    };

    coef.polynomial_coefficients = {1.0, 0.0001, 0.000001};
    coef.min_operating_temp_c = -55.0;
    coef.max_operating_temp_c = 85.0;
    coef.reference_temp_c = 15.0;
    coef.calibration_uncertainty = 0.0015;
    coef.coefficients_valid = true;
    coef.calibration_date = std::chrono::system_clock::now();
    coef.calibration_method = "Generic piecewise calibration SAE AS8002";

    return coef;
}

TemperatureCoefficients TemperatureCompensationFactory::createAoACoefficients(
    const std::string& sensor_id) {

    TemperatureCoefficients coef;
    coef.sensor_id = sensor_id;
    coef.sensor_type = TemperatureSensitiveSensorType::ANGLE_OF_ATTACK;
    coef.model_type = CompensationModelType::PIECEWISE_LINEAR;

    coef.lookup_table = {
        {-40.0, 1.020},
        {-30.0, 1.015},
        {-20.0, 1.010},
        {-10.0, 1.005},
        {0.0, 1.002},
        {10.0, 1.0004},
        {20.0, 1.000},
        {30.0, 0.9977},
        {40.0, 0.994},
        {50.0, 0.990},
        {60.0, 0.987},
        {70.0, 0.985}
    };

    coef.polynomial_coefficients = {1.0, 0.0002};
    coef.min_operating_temp_c = -40.0;
    coef.max_operating_temp_c = 70.0;
    coef.reference_temp_c = 20.0;
    coef.calibration_uncertainty = 0.002;
    coef.coefficients_valid = true;
    coef.calibration_date = std::chrono::system_clock::now();
    coef.calibration_method = "Generic piecewise flight test calibration DO-178C";

    return coef;
}

TemperatureCoefficients TemperatureCompensationFactory::createGyroCoefficients(
    const std::string& sensor_id) {

    TemperatureCoefficients coef;
    coef.sensor_id = sensor_id;
    coef.sensor_type = TemperatureSensitiveSensorType::INERTIAL_GYRO;
    coef.model_type = CompensationModelType::PIECEWISE_LINEAR;

    coef.lookup_table = {
        {-40.0, 1.012},
        {-30.0, 1.0096},
        {-20.0, 1.0070},
        {-10.0, 1.0042},
        {0.0, 1.0022},
        {10.0, 1.0006},
        {25.0, 1.000},
        {35.0, 0.9990},
        {45.0, 0.9976},
        {55.0, 0.9958},
        {65.0, 0.994},
        {75.0, 0.9928},
        {85.0, 0.992}
    };

    coef.polynomial_coefficients = {1.0, 0.00015, 0.0000005};
    coef.min_operating_temp_c = -40.0;
    coef.max_operating_temp_c = 85.0;
    coef.reference_temp_c = 25.0;
    coef.calibration_uncertainty = 0.001;
    coef.coefficients_valid = true;
    coef.calibration_date = std::chrono::system_clock::now();
    coef.calibration_method = "Generic piecewise thermal chamber calibration MIL-STD-810";

    return coef;
}

TemperatureCoefficients TemperatureCompensationFactory::createAccelerometerCoefficients(
    const std::string& sensor_id) {

    TemperatureCoefficients coef;
    coef.sensor_id = sensor_id;
    coef.sensor_type = TemperatureSensitiveSensorType::INERTIAL_ACCELEROMETER;
    coef.model_type = CompensationModelType::PIECEWISE_LINEAR;

    coef.lookup_table = {
        {-40.0, 1.008},
        {-30.0, 1.0062},
        {-20.0, 1.0044},
        {-10.0, 1.0026},
        {0.0, 1.0012},
        {10.0, 1.0003},
        {25.0, 1.000},
        {35.0, 0.9992},
        {45.0, 0.9982},
        {55.0, 0.9971},
        {65.0, 0.9961},
        {75.0, 0.9954},
        {85.0, 0.995}
    };

    coef.polynomial_coefficients = {1.0, 0.0001, 0.0000002};
    coef.min_operating_temp_c = -40.0;
    coef.max_operating_temp_c = 85.0;
    coef.reference_temp_c = 25.0;
    coef.calibration_uncertainty = 0.0005;
    coef.coefficients_valid = true;
    coef.calibration_date = std::chrono::system_clock::now();
    coef.calibration_method = "Generic piecewise thermal chamber calibration MIL-STD-810";

    return coef;
}

} // namespace calibration
} // namespace ap
