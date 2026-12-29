#include "sensor_fault_injection_framework.h"
#include "sensor_data_coordinator.h"
#include "sensor_validation_manager.h"
#include "data_fusion.h"
#include "certification_test_utilities.h"
#include <fstream>
#include <iomanip>
#include <cmath>
#include <json/json.h>

namespace ap {
namespace sensors {
namespace fault_injection {

//=============================================================================
// Implementation class for SensorFaultInjectionEngine
//=============================================================================
class SensorFaultInjectionEngine::Impl {
public:
    // Registered sensors
    std::map<std::string, SensorInjectionPoint> sensors_;

    // Active faults
    std::map<std::string, std::shared_ptr<SensorFaultConfig>> active_faults_;

    // Progressive fault injections
    std::vector<std::shared_ptr<ProgressiveFaultInjection>> progressive_faults_;

    // Random number generators for different noise patterns
    std::mt19937 rng_{std::random_device{}()};
    std::normal_distribution<double> normal_dist_{0.0, 1.0};
    std::uniform_real_distribution<double> uniform_dist_{0.0, 1.0};

    // Statistics tracking
    std::vector<SensorFaultResult> all_results_;

    // Base fault injection engine
    std::shared_ptr<FaultInjectionEngine> base_engine_;

    // Mutex for thread safety
    mutable std::mutex mutex_;

    // Timing tracking
    std::chrono::steady_clock::time_point init_time_;
};

//=============================================================================
// SensorFaultInjectionEngine Implementation
//=============================================================================

SensorFaultInjectionEngine::SensorFaultInjectionEngine()
    : pImpl(std::make_unique<Impl>()) {
    pImpl->base_engine_ = std::make_shared<FaultInjectionEngine>();
}

SensorFaultInjectionEngine::~SensorFaultInjectionEngine() {
    shutdown();
}

StatusCode SensorFaultInjectionEngine::initialize() {
    std::lock_guard<std::mutex> lock(pImpl->mutex_);

    // Initialize base engine
    StatusCode status = pImpl->base_engine_->initialize();
    if (status != StatusCode::OK) {
        return status;
    }

    pImpl->init_time_ = std::chrono::steady_clock::now();

    return StatusCode::OK;
}

void SensorFaultInjectionEngine::shutdown() {
    std::lock_guard<std::mutex> lock(pImpl->mutex_);

    // Stop all progressive faults
    for (auto& prog_fault : pImpl->progressive_faults_) {
        if (prog_fault->isActive()) {
            prog_fault->stop();
        }
    }
    pImpl->progressive_faults_.clear();

    // Clear all active faults
    for (const auto& [sensor_id, injection_point] : pImpl->sensors_) {
        if (injection_point.restore_normal) {
            injection_point.restore_normal();
        }
    }
    pImpl->active_faults_.clear();

    // Shutdown base engine
    if (pImpl->base_engine_) {
        pImpl->base_engine_->shutdown();
    }
}

void SensorFaultInjectionEngine::registerSensor(const SensorInjectionPoint& sensor) {
    std::lock_guard<std::mutex> lock(pImpl->mutex_);

    pImpl->sensors_[sensor.sensor_id] = sensor;

    // Register with base engine
    FaultInjectionPoint base_point;
    base_point.component_id = "sensor";
    base_point.interface_id = sensor.sensor_id;
    base_point.category = FaultCategory::SENSOR;

    // Map sensor fault patterns to base fault types
    for (const auto& pattern : sensor.applicable_patterns) {
        switch (pattern) {
            case SensorFaultPattern::PITOT_ICING:
            case SensorFaultPattern::PITOT_BLOCKAGE:
                base_point.supported_faults.push_back(FaultType::SENSOR_FREEZE);
                break;
            case SensorFaultPattern::AOA_VANE_DAMAGE:
                base_point.supported_faults.push_back(FaultType::SENSOR_DRIFT);
                base_point.supported_faults.push_back(FaultType::SENSOR_OSCILLATION);
                break;
            case SensorFaultPattern::EMI_INTERFERENCE:
                base_point.supported_faults.push_back(FaultType::SENSOR_NOISE);
                break;
            default:
                base_point.supported_faults.push_back(FaultType::SENSOR_BIAS);
                break;
        }
    }

    base_point.inject_callback = [this, sensor_id = sensor.sensor_id](FaultType type, double intensity) {
        // Handled by our specific injection logic
    };

    base_point.clear_callback = [this, sensor_id = sensor.sensor_id]() {
        auto it = pImpl->sensors_.find(sensor_id);
        if (it != pImpl->sensors_.end() && it->second.restore_normal) {
            it->second.restore_normal();
        }
    };

    base_point.health_check = [this, sensor_id = sensor.sensor_id]() -> bool {
        auto it = pImpl->sensors_.find(sensor_id);
        if (it != pImpl->sensors_.end() && it->second.is_faulty) {
            return !it->second.is_faulty();
        }
        return true;
    };

    pImpl->base_engine_->registerInjectionPoint(base_point);
}

void SensorFaultInjectionEngine::unregisterSensor(const std::string& sensor_id) {
    std::lock_guard<std::mutex> lock(pImpl->mutex_);

    auto it = pImpl->sensors_.find(sensor_id);
    if (it != pImpl->sensors_.end()) {
        // Restore normal operation before unregistering
        if (it->second.restore_normal) {
            it->second.restore_normal();
        }
        pImpl->sensors_.erase(it);
        pImpl->base_engine_->unregisterInjectionPoint("sensor", sensor_id);
    }
}

SensorFaultInjectionEngine::SensorFaultResult
SensorFaultInjectionEngine::injectSensorFault(const std::string& sensor_id,
                                             const SensorFaultConfig& config) {
    std::lock_guard<std::mutex> lock(pImpl->mutex_);

    auto start_time = std::chrono::steady_clock::now();
    SensorFaultResult result;

    // Find sensor injection point
    auto sensor_it = pImpl->sensors_.find(sensor_id);
    if (sensor_it == pImpl->sensors_.end()) {
        result.base_result.injected_successfully = false;
        return result;
    }

    const auto& sensor = sensor_it->second;

    // Store initial sensor value
    SensorData initial_value;
    if (sensor.get_current_value) {
        initial_value = sensor.get_current_value();
    }

    // Apply fault injection
    if (sensor.inject_fault) {
        sensor.inject_fault(config);
        pImpl->active_faults_[sensor_id] = std::make_shared<SensorFaultConfig>(config);
        result.base_result.injected_successfully = true;
    }

    auto injection_time = std::chrono::steady_clock::now();
    result.base_result.injection_latency =
        std::chrono::duration_cast<std::chrono::microseconds>(injection_time - start_time);

    // Monitor sensor response
    if (sensor.get_current_value) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10)); // Allow fault to propagate
        SensorData faulted_value = sensor.get_current_value();

        result.sensor_response_time =
            std::chrono::duration_cast<std::chrono::microseconds>(
                std::chrono::steady_clock::now() - injection_time);
    }

    // Check if redundant sensors are affected
    for (const auto& redundant_id : sensor.redundant_sensors) {
        auto redundant_it = pImpl->sensors_.find(redundant_id);
        if (redundant_it != pImpl->sensors_.end() && redundant_it->second.is_faulty) {
            if (redundant_it->second.is_faulty()) {
                result.affected_redundant_sensors.push_back(redundant_id);
            }
        }
    }

    // Track result
    pImpl->all_results_.push_back(result);

    return result;
}

SensorFaultInjectionEngine::SensorFaultResult
SensorFaultInjectionEngine::injectPitotIcing(const std::string& pitot_id,
                                            double severity,
                                            std::chrono::seconds duration) {
    SensorFaultConfig config;
    config.pattern = SensorFaultPattern::PITOT_ICING;
    config.type = FaultType::SENSOR_FREEZE;
    config.severity = severity > 0.8 ? FaultSeverity::CRITICAL : FaultSeverity::MAJOR;
    config.duration = duration;

    // Physical modeling for icing
    config.physical_params.initial_value = 250.0;  // Normal airspeed (knots)
    config.physical_params.target_value = 40.0;    // Frozen value
    config.physical_params.rate_of_change = -10.0 * severity; // Knots/second
    config.physical_params.temperature = -20.0;    // Icing conditions

    // Progressive icing with some randomness
    config.physical_params.noise_amplitude = 5.0;
    config.physical_params.noise_frequency = 0.1;

    config.probability = 1.0;
    config.intensity = severity;
    config.ramp_time = std::chrono::seconds(static_cast<int>(30 / severity));

    return injectSensorFault(pitot_id, config);
}

SensorFaultInjectionEngine::SensorFaultResult
SensorFaultInjectionEngine::injectAOAMalfunction(const std::string& aoa_id,
                                               double offset_degrees,
                                               bool add_oscillation) {
    SensorFaultConfig config;
    config.pattern = SensorFaultPattern::AOA_VANE_DAMAGE;
    config.type = add_oscillation ? FaultType::SENSOR_OSCILLATION : FaultType::SENSOR_BIAS;
    config.severity = std::abs(offset_degrees) > 10 ? FaultSeverity::CRITICAL : FaultSeverity::MAJOR;

    config.physical_params.initial_value = 5.0;  // Normal cruise AOA
    config.physical_params.target_value = 5.0 + offset_degrees;

    if (add_oscillation) {
        config.physical_params.noise_amplitude = 3.0;  // +/- 3 degrees
        config.physical_params.noise_frequency = 2.0;  // 2 Hz oscillation
    }

    config.probability = 1.0;
    config.intensity = 1.0;
    config.duration = std::chrono::seconds(300);  // 5 minutes

    return injectSensorFault(aoa_id, config);
}

SensorFaultInjectionEngine::SensorFaultResult
SensorFaultInjectionEngine::injectGPSJamming(const std::string& gps_id,
                                            double signal_degradation,
                                            std::chrono::seconds duration) {
    SensorFaultConfig config;
    config.pattern = SensorFaultPattern::GPS_JAMMING;
    config.type = FaultType::SENSOR_DROPOUT;
    config.severity = signal_degradation > 0.8 ? FaultSeverity::CRITICAL : FaultSeverity::MAJOR;
    config.duration = duration;

    // GPS-specific parameters
    config.sensor_params["signal_to_noise_ratio"] = 30.0 * (1.0 - signal_degradation);
    config.sensor_params["satellites_visible"] = std::max(3.0, 12.0 * (1.0 - signal_degradation));
    config.sensor_params["hdop"] = 1.0 + 5.0 * signal_degradation;  // Horizontal dilution of precision

    config.probability = signal_degradation;  // Intermittent dropout
    config.intensity = signal_degradation;

    return injectSensorFault(gps_id, config);
}

SensorFaultInjectionEngine::SensorFaultResult
SensorFaultInjectionEngine::injectINSDrift(const std::string& ins_id,
                                          double drift_rate_deg_per_hour) {
    SensorFaultConfig config;
    config.pattern = SensorFaultPattern::GYRO_DRIFT_RATE;
    config.type = FaultType::SENSOR_DRIFT;
    config.severity = drift_rate_deg_per_hour > 1.0 ? FaultSeverity::MAJOR : FaultSeverity::MODERATE;

    // Convert to radians per second
    double drift_rate_rad_per_sec = drift_rate_deg_per_hour * M_PI / (180.0 * 3600.0);

    config.physical_params.rate_of_change = drift_rate_rad_per_sec;
    config.physical_params.initial_value = 0.0;

    // INS errors accumulate over time
    config.duration = std::chrono::hours(1);
    config.probability = 1.0;
    config.intensity = 1.0;

    return injectSensorFault(ins_id, config);
}

std::vector<SensorFaultInjectionEngine::SensorFaultResult>
SensorFaultInjectionEngine::injectMultiSensorFault(const MultiSensorFault& multi_fault) {
    std::vector<SensorFaultResult> results;

    for (size_t i = 0; i < multi_fault.sensor_faults.size(); ++i) {
        const auto& [sensor_id, config] = multi_fault.sensor_faults[i];

        // Apply correlation to physical parameters if specified
        if (multi_fault.correlation > 0 && i > 0) {
            SensorFaultConfig correlated_config = config;

            // Correlate the noise patterns
            correlated_config.physical_params.correlation_factor = multi_fault.correlation;

            results.push_back(injectSensorFault(sensor_id, correlated_config));
        } else {
            results.push_back(injectSensorFault(sensor_id, config));
        }

        // Stagger the injections if specified
        if (multi_fault.stagger_time.count() > 0 && i < multi_fault.sensor_faults.size() - 1) {
            std::this_thread::sleep_for(multi_fault.stagger_time);
        }
    }

    return results;
}

std::vector<SensorFaultInjectionEngine::SensorFaultResult>
SensorFaultInjectionEngine::injectCommonModeFault(
    const std::vector<std::string>& sensor_ids,
    const std::string& common_cause,
    const SensorFaultConfig& base_config) {

    std::vector<SensorFaultResult> results;

    // Adjust base config based on common cause
    SensorFaultConfig adjusted_config = base_config;

    if (common_cause == "power_supply_failure") {
        adjusted_config.pattern = SensorFaultPattern::SENSOR_POWER_BROWNOUT;
        adjusted_config.type = FaultType::SENSOR_TOTAL_FAILURE;
        adjusted_config.severity = FaultSeverity::CRITICAL;
        adjusted_config.physical_params.correlation_factor = 1.0; // All fail together
    } else if (common_cause == "emi_interference") {
        adjusted_config.pattern = SensorFaultPattern::EMI_INTERFERENCE;
        adjusted_config.type = FaultType::SENSOR_NOISE;
        adjusted_config.physical_params.correlation_factor = 0.8; // High correlation
    } else if (common_cause == "environmental_extreme") {
        adjusted_config.pattern = SensorFaultPattern::TEMPERATURE_DRIFT;
        adjusted_config.physical_params.correlation_factor = 0.9;
    }

    // Inject into all sensors simultaneously
    for (const auto& sensor_id : sensor_ids) {
        results.push_back(injectSensorFault(sensor_id, adjusted_config));
    }

    return results;
}

std::shared_ptr<SensorFaultInjectionEngine::ProgressiveFaultInjection>
SensorFaultInjectionEngine::createProgressiveFault(const std::string& sensor_id,
                                                  const SensorFaultConfig& config) {
    auto progressive = std::make_shared<ProgressiveFaultInjection>(this, sensor_id, config);
    pImpl->progressive_faults_.push_back(progressive);
    return progressive;
}

void SensorFaultInjectionEngine::modelPhysicalFault(const SensorInjectionPoint& sensor,
                                                   const SensorFaultConfig& config,
                                                   double& output_value) {
    double time_seconds = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - pImpl->init_time_).count();

    // Apply pattern-specific modeling
    switch (config.pattern) {
        case SensorFaultPattern::PITOT_ICING: {
            // Exponential decay to frozen value
            double decay_factor = std::exp(-time_seconds / 30.0); // 30 second time constant
            output_value = config.physical_params.target_value +
                          (config.physical_params.initial_value - config.physical_params.target_value) * decay_factor;
            break;
        }

        case SensorFaultPattern::AOA_VANE_DAMAGE: {
            // Offset with possible oscillation
            output_value = config.physical_params.target_value;
            if (config.physical_params.noise_frequency > 0) {
                output_value += config.physical_params.noise_amplitude *
                               std::sin(2 * M_PI * config.physical_params.noise_frequency * time_seconds);
            }
            break;
        }

        case SensorFaultPattern::GYRO_DRIFT_RATE: {
            // Linear drift accumulation
            output_value = config.physical_params.initial_value +
                          config.physical_params.rate_of_change * time_seconds;
            break;
        }

        default:
            // Generic fault model
            output_value = config.physical_params.target_value;
            break;
    }

    // Add environmental effects
    double env_effect = calculateEnvironmentalEffect(config.physical_params, sensor.sensor_type);
    output_value += env_effect;

    // Add noise if specified
    if (config.physical_params.noise_amplitude > 0) {
        applyNoisePattern(output_value, config, time_seconds);
    }

    // Clamp to sensor physical limits
    output_value = std::max(sensor.characteristics.nominal_range_min,
                          std::min(output_value, sensor.characteristics.nominal_range_max));
}

double SensorFaultInjectionEngine::calculateEnvironmentalEffect(
    const SensorFaultConfig::PhysicalParameters& params,
    SensorType sensor_type) {

    double effect = 0.0;

    switch (sensor_type) {
        case SensorType::PITOT_STATIC:
            // Temperature affects air density
            effect = (params.temperature - 15.0) * -0.5; // Knots per degree C
            break;

        case SensorType::ANGLE_OF_ATTACK:
            // Vibration can cause mechanical noise
            effect = params.vibration_level * pImpl->normal_dist_(pImpl->rng_) * 2.0;
            break;

        case SensorType::GPS:
            // Humidity affects signal propagation
            effect = (params.humidity - 50.0) * 0.01; // Meters position error
            break;

        case SensorType::INERTIAL:
            // Temperature affects gyro bias
            effect = (params.temperature - 20.0) * 0.001; // Degrees/sec per degree C
            break;
    }

    return effect;
}

void SensorFaultInjectionEngine::applyNoisePattern(double& value,
                                                  const SensorFaultConfig& config,
                                                  double time_seconds) {
    // Multiple noise components
    double noise = 0.0;

    // White noise component
    noise += config.physical_params.noise_amplitude * 0.5 * pImpl->normal_dist_(pImpl->rng_);

    // Colored noise (1/f) component
    static double accumulated_noise = 0.0;
    accumulated_noise = 0.95 * accumulated_noise + 0.05 * pImpl->normal_dist_(pImpl->rng_);
    noise += config.physical_params.noise_amplitude * 0.3 * accumulated_noise;

    // Periodic component if specified
    if (config.physical_params.noise_frequency > 0) {
        noise += config.physical_params.noise_amplitude * 0.2 *
                std::sin(2 * M_PI * config.physical_params.noise_frequency * time_seconds);
    }

    value += noise;
}

SensorFaultInjectionEngine::ValidationResults
SensorFaultInjectionEngine::validateFaultHandling(const std::vector<SensorFaultResult>& results) {
    ValidationResults validation;

    for (const auto& result : results) {
        validation.detection.total_faults_injected++;

        if (result.base_result.detected_by_system) {
            validation.detection.faults_detected++;
            validation.detection.average_detection_time =
                std::chrono::microseconds(
                    (validation.detection.average_detection_time.count() *
                     (validation.detection.faults_detected - 1) +
                     result.base_result.detection_time.count()) /
                    validation.detection.faults_detected);

            validation.detection.worst_detection_time =
                std::max(validation.detection.worst_detection_time,
                        result.base_result.detection_time);
        }

        if (result.voting_algorithm_detected) {
            validation.isolation.faults_isolated++;
        }

        if (result.base_result.recovered_successfully) {
            validation.impact.successful_recoveries++;
        }

        if (!result.base_result.safety_maintained) {
            validation.impact.safety_violations++;
        }
    }

    // Calculate rates
    if (validation.detection.total_faults_injected > 0) {
        validation.detection.detection_rate =
            static_cast<double>(validation.detection.faults_detected) /
            validation.detection.total_faults_injected;

        validation.isolation.isolation_accuracy =
            static_cast<double>(validation.isolation.faults_isolated) /
            validation.detection.faults_detected;
    }

    // Check DO-178C compliance
    validation.meets_detection_requirements =
        validation.detection.detection_rate >= 0.99 && // 99% detection rate
        validation.detection.worst_detection_time <= std::chrono::milliseconds(200);

    validation.meets_isolation_requirements =
        validation.isolation.isolation_accuracy >= 0.95 && // 95% correct isolation
        validation.isolation.average_isolation_time <= std::chrono::milliseconds(500);

    validation.meets_recovery_requirements =
        validation.impact.safety_violations == 0 &&
        static_cast<double>(validation.impact.successful_recoveries) /
        validation.detection.faults_detected >= 0.90; // 90% recovery rate

    // Identify gaps
    if (!validation.meets_detection_requirements) {
        validation.compliance_gaps.push_back("Detection rate below 99% requirement");
    }
    if (validation.detection.worst_detection_time > std::chrono::milliseconds(200)) {
        validation.compliance_gaps.push_back("Detection time exceeds 200ms requirement");
    }
    if (!validation.meets_isolation_requirements) {
        validation.compliance_gaps.push_back("Isolation accuracy below 95% requirement");
    }
    if (!validation.meets_recovery_requirements) {
        validation.compliance_gaps.push_back("Recovery rate below 90% requirement");
    }

    return validation;
}

void SensorFaultInjectionEngine::generateDO178CEvidence(const std::string& output_dir) {
    std::ofstream report(output_dir + "/sensor_fault_injection_evidence.json");

    Json::Value root;
    root["test_framework"] = "Sensor Fault Injection Framework";
    root["version"] = "1.0";
    root["timestamp"] = static_cast<Json::Int64>(
        std::chrono::system_clock::to_time_t(std::chrono::system_clock::now()));

    // Test coverage
    Json::Value coverage;
    coverage["registered_sensors"] = static_cast<int>(pImpl->sensors_.size());
    coverage["fault_patterns_supported"] = 29; // Number of patterns in enum
    coverage["total_tests_executed"] = static_cast<int>(pImpl->all_results_.size());

    // Fault pattern coverage
    std::map<std::string, int> pattern_counts;
    for (const auto& result : pImpl->all_results_) {
        // Count by fault type (would need to track pattern in result)
        pattern_counts[std::to_string(static_cast<int>(result.base_result.fault_type))]++;
    }

    Json::Value patterns;
    for (const auto& [pattern, count] : pattern_counts) {
        patterns[pattern] = count;
    }
    coverage["fault_patterns_tested"] = patterns;

    root["coverage"] = coverage;

    // Validation results
    auto validation = validateFaultHandling(pImpl->all_results_);

    Json::Value val_results;
    val_results["detection_rate"] = validation.detection.detection_rate;
    val_results["average_detection_time_us"] = validation.detection.average_detection_time.count();
    val_results["worst_detection_time_us"] = validation.detection.worst_detection_time.count();
    val_results["isolation_accuracy"] = validation.isolation.isolation_accuracy;
    val_results["recovery_rate"] =
        static_cast<double>(validation.impact.successful_recoveries) /
        validation.detection.faults_detected;
    val_results["safety_violations"] = validation.impact.safety_violations;

    root["validation_results"] = val_results;

    // DO-178C compliance
    Json::Value compliance;
    compliance["meets_detection_requirements"] = validation.meets_detection_requirements;
    compliance["meets_isolation_requirements"] = validation.meets_isolation_requirements;
    compliance["meets_recovery_requirements"] = validation.meets_recovery_requirements;

    Json::Value gaps;
    for (const auto& gap : validation.compliance_gaps) {
        gaps.append(gap);
    }
    compliance["compliance_gaps"] = gaps;

    root["do178c_compliance"] = compliance;

    Json::StreamWriterBuilder builder;
    builder["indentation"] = "  ";
    std::unique_ptr<Json::StreamWriter> writer(builder.newStreamWriter());
    writer->write(root, &report);
}

//=============================================================================
// ProgressiveFaultInjection Implementation
//=============================================================================

SensorFaultInjectionEngine::ProgressiveFaultInjection::ProgressiveFaultInjection(
    SensorFaultInjectionEngine* engine,
    const std::string& sensor_id,
    const SensorFaultConfig& config)
    : engine_(engine), sensor_id_(sensor_id), config_(config) {}

void SensorFaultInjectionEngine::ProgressiveFaultInjection::start() {
    if (active_.exchange(true)) {
        return; // Already active
    }

    start_time_ = std::chrono::steady_clock::now();

    progression_thread_ = std::thread([this]() {
        while (active_.load()) {
            auto elapsed = std::chrono::steady_clock::now() - start_time_;

            // Calculate current intensity based on elapsed time
            double progress = std::chrono::duration<double>(elapsed).count() /
                            std::chrono::duration<double>(config_.ramp_time).count();
            progress = std::min(1.0, progress);

            // Update fault intensity
            SensorFaultConfig current_config = config_;
            current_config.intensity = config_.intensity * progress;

            engine_->injectSensorFault(sensor_id_, current_config);

            // Check for detection/isolation/recovery
            // (This would interface with the actual system monitoring)

            std::this_thread::sleep_for(std::chrono::milliseconds(100));

            if (elapsed >= config_.duration) {
                active_ = false;
            }
        }
    });
}

void SensorFaultInjectionEngine::ProgressiveFaultInjection::stop() {
    active_ = false;
    if (progression_thread_.joinable()) {
        progression_thread_.join();
    }
}

double SensorFaultInjectionEngine::ProgressiveFaultInjection::getCurrentFaultIntensity() const {
    if (!active_) return 0.0;

    auto elapsed = std::chrono::steady_clock::now() - start_time_;
    double progress = std::chrono::duration<double>(elapsed).count() /
                     std::chrono::duration<double>(config_.ramp_time).count();
    return std::min(1.0, progress) * config_.intensity;
}

//=============================================================================
// SensorFaultScenario Implementation
//=============================================================================

SensorFaultInjectionEngine::SensorFaultScenario::SensorFaultScenario(
    const std::string& name, const std::string& description)
    : FaultScenario(name, description) {}

void SensorFaultInjectionEngine::SensorFaultScenario::addPitotStaticFailure(
    std::chrono::milliseconds time) {

    SensorFaultConfig config;
    config.pattern = SensorFaultPattern::PITOT_BLOCKAGE;
    config.type = FaultType::SENSOR_FREEZE;
    config.severity = FaultSeverity::CRITICAL;
    config.duration = std::chrono::seconds(300);
    config.physical_params.target_value = 0.0; // Complete blockage

    addFault("sensor:pitot_left", config, time);

    // Add cascading right pitot failure after 30 seconds
    SensorFaultConfig cascade_config = config;
    cascade_config.probability = 0.3; // 30% chance of dual failure
    addCascadingFault("pitot_left_failure", "sensor:pitot_right", cascade_config,
                      std::chrono::seconds(30));
}

void SensorFaultInjectionEngine::SensorFaultScenario::addDualAOADisagreement(
    std::chrono::milliseconds time) {

    // Left AOA reads high
    SensorFaultConfig left_config;
    left_config.pattern = SensorFaultPattern::AOA_VANE_DAMAGE;
    left_config.type = FaultType::SENSOR_BIAS;
    left_config.severity = FaultSeverity::CRITICAL;
    left_config.duration = std::chrono::seconds(120);
    left_config.physical_params.target_value = 15.0; // Erroneous high AOA

    addFault("sensor:aoa_left", left_config, time);

    // Right AOA reads normal
    SensorFaultConfig right_config;
    right_config.pattern = SensorFaultPattern::AOA_BEARING_FRICTION;
    right_config.type = FaultType::SENSOR_DRIFT;
    right_config.severity = FaultSeverity::MODERATE;
    right_config.duration = std::chrono::seconds(120);
    right_config.physical_params.rate_of_change = -0.05; // Slow drift

    addFault("sensor:aoa_right", right_config, time + std::chrono::seconds(5));
}

void SensorFaultInjectionEngine::SensorFaultScenario::setupDO178CRobustnessTest() {
    setDALLevel("A");
    setCertificationRelevant(true);

    // Test 1: Single sensor failure detection
    addFault("sensor:pitot_center",
             createSensorFaultConfig(SensorFaultPattern::PITOT_ICING, FaultSeverity::MAJOR),
             std::chrono::seconds(10));

    // Test 2: Dual sensor disagreement
    addDualAOADisagreement(std::chrono::seconds(30));

    // Test 3: Common mode failure
    addFault("sensor:power_bus_a",
             createSensorFaultConfig(SensorFaultPattern::SENSOR_POWER_BROWNOUT, FaultSeverity::CRITICAL),
             std::chrono::seconds(60));

    // Test 4: Environmental interference
    addFault("sensor:all",
             createSensorFaultConfig(SensorFaultPattern::EMI_INTERFERENCE, FaultSeverity::MODERATE),
             std::chrono::seconds(90));

    // Test 5: Progressive degradation
    addFault("sensor:gps_primary",
             createSensorFaultConfig(SensorFaultPattern::GPS_SIGNAL_ATTENUATION, FaultSeverity::MAJOR),
             std::chrono::seconds(120));

    setDuration(std::chrono::seconds(180));
}

void SensorFaultInjectionEngine::SensorFaultScenario::setupTripleRedundancyTest() {
    using namespace std::chrono_literals;
    auto blockage = createSensorFaultConfig(
        SensorFaultPattern::PITOT_BLOCKAGE, FaultSeverity::CRITICAL);
    blockage.requirement_id = "VR-SIF-01";
    blockage.expected_behavior = "Isolate the frozen probe and retain the two healthy probes";
    blockage.safety_critical = true;
    blockage.duration = 1s;

    // Restore each probe before freezing the next member of the vote.
    auto onset = 1s;
    for (const auto* probe : {"sensor:pitot_left", "sensor:pitot_center", "sensor:pitot_right"}) {
        blockage.test_case_id = std::string("single_freeze_") + probe;
        addFault(probe, blockage, onset);
        onset += 2s;
    }
    setDuration(onset);
}

void SensorFaultInjectionEngine::SensorFaultScenario::setupSensorFusionStressTest() {
    using namespace std::chrono_literals;
    auto blockage = createSensorFaultConfig(
        SensorFaultPattern::PITOT_BLOCKAGE, FaultSeverity::CRITICAL);
    auto vane = createSensorFaultConfig(
        SensorFaultPattern::AOA_VANE_DAMAGE, FaultSeverity::MAJOR);
    for (auto* fault : {&blockage, &vane}) {
        fault->requirement_id = "VR-SIF-01";
        fault->test_case_id = "simultaneous_pitot_freeze_and_aoa_drift";
        fault->expected_behavior = "Reject both faulty inputs and retain the healthy sources";
        fault->safety_critical = true;
        fault->duration = 2s;
    }
    addFault("sensor:pitot_left", blockage, 1s);
    addFault("sensor:aoa_right", vane, 1s);
    setDuration(4s);
}

//=============================================================================
// SensorFaultScenarioFactory Implementation
//=============================================================================

std::shared_ptr<SensorFaultInjectionEngine::SensorFaultScenario>
SensorFaultScenarioFactory::createTakeoffSensorFailures() {
    auto scenario = std::make_shared<SensorFaultInjectionEngine::SensorFaultScenario>(
        "Takeoff Sensor Failures",
        "Critical sensor failures during takeoff phase");

    // Airspeed indication failure at V1
    scenario->addFault("sensor:pitot_left",
                      createSensorFaultConfig(SensorFaultPattern::PITOT_BLOCKAGE, FaultSeverity::CRITICAL),
                      std::chrono::seconds(20)); // During takeoff roll

    // AOA sensor malfunction at rotation
    scenario->addFault("sensor:aoa_left",
                      createSensorFaultConfig(SensorFaultPattern::AOA_VANE_DAMAGE, FaultSeverity::CRITICAL),
                      std::chrono::seconds(25));

    scenario->setDuration(std::chrono::seconds(60));
    return scenario;
}

std::vector<std::shared_ptr<SensorFaultInjectionEngine::SensorFaultScenario>>
SensorFaultScenarioFactory::createDO178CTestSuite() {
    std::vector<std::shared_ptr<SensorFaultInjectionEngine::SensorFaultScenario>> suite;

    // Scenario 1: Detection Time Verification
    auto detection_scenario = std::make_shared<SensorFaultInjectionEngine::SensorFaultScenario>(
        "DO-178C Detection Time Test",
        "Verify fault detection within 200ms requirement");
    detection_scenario->setupDO178CRobustnessTest();
    suite.push_back(detection_scenario);

    // Scenario 2: Triple Redundancy Voting
    auto redundancy_scenario = std::make_shared<SensorFaultInjectionEngine::SensorFaultScenario>(
        "Triple Redundancy Voting Test",
        "Verify correct operation with 2-out-of-3 voting");
    redundancy_scenario->setupTripleRedundancyTest();
    suite.push_back(redundancy_scenario);

    // Scenario 3: Sensor Fusion Under Stress
    auto fusion_scenario = std::make_shared<SensorFaultInjectionEngine::SensorFaultScenario>(
        "Sensor Fusion Stress Test",
        "Verify fusion algorithms under multiple simultaneous failures");
    fusion_scenario->setupSensorFusionStressTest();
    suite.push_back(fusion_scenario);

    return suite;
}

//=============================================================================
// Helper function for creating fault configs
//=============================================================================

SensorFaultConfig createSensorFaultConfig(SensorFaultPattern pattern,
                                          FaultSeverity severity) {
    SensorFaultConfig config;
    config.pattern = pattern;
    config.severity = severity;

    // Set appropriate base fault type based on pattern
    switch (pattern) {
        case SensorFaultPattern::PITOT_ICING:
        case SensorFaultPattern::PITOT_BLOCKAGE:
            config.type = FaultType::SENSOR_FREEZE;
            break;
        case SensorFaultPattern::AOA_VANE_DAMAGE:
        case SensorFaultPattern::GYRO_DRIFT_RATE:
            config.type = FaultType::SENSOR_DRIFT;
            break;
        case SensorFaultPattern::EMI_INTERFERENCE:
            config.type = FaultType::SENSOR_NOISE;
            break;
        case SensorFaultPattern::SENSOR_POWER_BROWNOUT:
            config.type = FaultType::SENSOR_TOTAL_FAILURE;
            break;
        default:
            config.type = FaultType::SENSOR_BIAS;
            break;
    }

    return config;
}

} // namespace fault_injection
} // namespace sensors
} // namespace ap
