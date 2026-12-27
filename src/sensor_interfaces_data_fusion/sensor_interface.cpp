#include "sensor_interface.h"
#include "sensor_disagreement_limits.h"
#include "timing_validation.h"
#include "sensor_timing_validation.h"
#include "sensor_voting_algorithms.h"
#include "sensor_fusion_metadata.h"
#include "sensor_sample_validation.h"
#include "logger.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <cstdio>
#include <limits>
#include <utility>

namespace ap {

namespace {

bool freshBusSample(TimePoint timestamp, TimePoint now,
                    std::chrono::milliseconds freshness_timeout =
                        SensorInterface::MAX_BUS_SOURCE_AGE) {
    const auto effective_timeout = std::min(
        freshness_timeout, SensorInterface::MAX_BUS_SOURCE_AGE);
    return isSensorSampleFresh(timestamp, now, effective_timeout);
}

bool freshRateMeasurement(TimePoint timestamp, TimePoint now) {
    return isSensorSampleFresh(
        timestamp, now, SensorInterface::MAX_RATE_SAMPLE_AGE);
}

bool sourceSampleCoversAirspeed(const SensorData& sensor_data) {
    static const SensorReasonablenessBounds bounds;
    SensorData field;
    field.timestamp = sensor_data.timestamp;
    field.airspeed_valid = sensor_data.airspeed_valid;
    field.state.airspeed = field.airspeed_knots = sensor_data.state.airspeed;
    const auto decision = bounds.evaluateSensorData(
        field, field, 0.0, sensor_data);
    return decision.fieldAccepted("airspeed");
}


FlightPhase validationFlightPhase(const SensorData& data) {
    using Phase = SensorReasonablenessBounds::FlightPhase;
    switch (SensorReasonablenessBounds::determineFlightPhase(data)) {
        case Phase::GROUND: return FlightPhase::TAXI;
        case Phase::TAKEOFF: return FlightPhase::TAKEOFF_ROLL;
        case Phase::CLIMB: return FlightPhase::CLIMB;
        case Phase::CRUISE: return FlightPhase::CRUISE;
        case Phase::DESCENT: return FlightPhase::DESCENT;
        case Phase::APPROACH: return FlightPhase::APPROACH;
        case Phase::LANDING: return FlightPhase::LANDING;
        case Phase::GO_AROUND: return FlightPhase::GO_AROUND;
    }
    return FlightPhase::CRUISE;
}

struct AirDataDriverSample {
    std::string sensor_id;
    std::chrono::steady_clock::time_point timestamp{};
    double airspeed{0.0};
    double altitude{0.0};
    double angle_of_attack{0.0};
    double sideslip{0.0};
    bool airspeed_valid{false};
    bool altitude_valid{false};
    bool angle_of_attack_valid{false};
    bool angle_of_attack_reading_available{false};
    bool sideslip_valid{false};
};

struct InertialDriverSample {
    std::string sensor_id;
    std::chrono::steady_clock::time_point timestamp{};
    Attitude attitude{};
    DegreesPerSecond pitch_rate{0.0};
    DegreesPerSecond roll_rate{0.0};
    DegreesPerSecond yaw_rate{0.0};
    double nx{0.0};
    double ny{0.0};
    double nz{0.0};
    bool pitch_valid{false};
    bool roll_valid{false};
    bool yaw_valid{false};
    bool pitch_rate_valid{false};
    bool roll_rate_valid{false};
    bool yaw_rate_valid{false};
    bool nx_valid{false};
    bool ny_valid{false};
    bool nz_valid{false};
};

struct DriverFusionValue {
    double value{0.0};
    bool valid{false};
    double quality_factor{0.0};
    double confidence{0.0};
    double uncertainty{0.0};
    bool degraded{false};
    bool unresolved_disagreement{false};
    std::string source_id;
    std::vector<std::string> contributing_sources;
    std::vector<std::string> rejected_sources;
    std::vector<SensorSourceQuality> source_quality;
};

void addDriverSourceQuality(DriverFusionValue& fusion,
                            const std::string& measurement_id,
                            const std::vector<SensorMeasurement>& measurements,
                            bool valid) {
    const std::string source_id = sourceIdFromMeasurementId(measurement_id);
    if (source_id.empty()) {
        return;
    }

    double quality_factor = valid ? 1.0 : 0.0;
    const auto measurement = std::find_if(
        measurements.begin(), measurements.end(),
        [&measurement_id](const SensorMeasurement& value) {
            return value.sensor_id == measurement_id;
        });
    if (measurement != measurements.end()) {
        quality_factor = measurement->quality_factor;
    }

    if (valid) {
        appendUniqueSensorSource(fusion.contributing_sources, source_id);
        if (fusion.source_id.empty()) {
            fusion.source_id = source_id;
        }
    }
    auto existing = std::find_if(
        fusion.source_quality.begin(), fusion.source_quality.end(),
        [&source_id](const SensorSourceQuality& value) {
            return value.source_id == source_id;
        });
    if (existing == fusion.source_quality.end()) {
        fusion.source_quality.push_back(
            SensorSourceQuality{source_id, clampSensorQuality(quality_factor), valid});
    } else {
        existing->quality_factor = existing->valid
            ? std::min(existing->quality_factor, clampSensorQuality(quality_factor))
            : clampSensorQuality(quality_factor);
        existing->valid = existing->valid || valid;
    }
}

RedundancyLevel getDriverRedundancyLevel(size_t measurement_count) {
    if (measurement_count >= 4) {
        return RedundancyLevel::QUADRUPLEX;
    }
    if (measurement_count == 3) {
        return RedundancyLevel::TRIPLEX;
    }
    if (measurement_count == 2) {
        return RedundancyLevel::DUPLEX;
    }
    return RedundancyLevel::SIMPLEX;
}

SensorMeasurement makeDriverMeasurement(
    const std::string& sensor_id,
    std::chrono::steady_clock::time_point timestamp,
    double value,
    bool valid) {
    SensorMeasurement measurement;
    measurement.sensor_id = sensor_id;
    measurement.value = std::isfinite(value) ? value : 0.0;
    measurement.uncertainty = 0.0;
    measurement.health = valid ? SensorHealth::HEALTHY : SensorHealth::FAILED;
    measurement.timestamp = timestamp;
    measurement.quality_factor = valid ? 1.0 : 0.0;
    measurement.is_valid = valid && std::isfinite(value);
    return measurement;
}

void addDirectSourceRegistration(
    std::vector<SensorInterface::SensorSourceRegistration>& registrations,
    const Sensor& sensor,
    SensorInterface::SensorSourceType type) {
    SensorInterface::SensorSourceRegistration registration;
    registration.source_id = sensor.getName();
    registration.interface_name = "sensor_interface";
    registration.kind = SensorInterface::SensorSourceKind::DIRECT;
    registration.type = type;
    registration.nominal_rate_hz = 40.0;
    registration.redundancy_group = registration.source_id;
    registration.critical = true;
    registrations.push_back(std::move(registration));
}

}

SensorInterface::SensorInterface() 
    : sensor_voting_algorithms_(std::make_unique<SensorVotingAlgorithms>())
    , time_sync_manager_(std::make_unique<TimeSynchronizationManager>())
    , time_sync_enabled_(false)
    , last_metrics_update_(std::chrono::steady_clock::now())
    , system_start_time_(std::chrono::steady_clock::now())
    , enhanced_fault_detection_enabled_(false)
    , sensor_fault_status_(0)
    , accuracy_validator_(std::make_unique<SensorAccuracyValidation>())
    , reasonableness_bounds_(std::make_shared<SensorReasonablenessBounds>())
    , power_on_self_test_(std::make_unique<SensorPowerOnSelfTest>())
    , hardware_fault_detector_(std::make_unique<SensorHardwareFaultDetection>())
    , fallback_manager_(std::make_unique<SensorFallbackManager>())
    , validation_manager_(std::make_unique<SensorValidationManager>())
    , periodic_bit_(std::make_unique<SensorPeriodicBIT>()) {
    // Initialize empty sensor data
    current_sensor_data_.airspeed_valid = false;
    current_sensor_data_.altitude_valid = false;
    current_sensor_data_.attitude_valid = false;
    current_sensor_data_.aoa_valid = false;
    current_sensor_data_.rates_valid = false;
    current_sensor_data_.weather_radar_valid = false;
    current_sensor_data_.radio_altimeter_valid = false;
    current_sensor_data_.windshear_detection_valid = false;
    auto& status = current_sensor_data_.state.sensor_status;
    for (const auto& channel : status.physicalAoAChannels()) channel.clear();
    status.updateAggregateStatus();
    
    // Initialize performance metrics
    performance_metrics_.current_update_rate_hz = 0.0;
    performance_metrics_.avg_update_rate_hz = 0.0;
    performance_metrics_.min_update_rate_hz = std::numeric_limits<double>::max();
    performance_metrics_.max_pipeline_latency_ms = 0.0;
    performance_metrics_.avg_pipeline_latency_ms = 0.0;
    performance_metrics_.fault_detection_latency_ms = 0.0;
    performance_metrics_.total_updates = 0;
    performance_metrics_.fault_detections = 0;
    performance_metrics_.rate_violations = 0;
    performance_metrics_.latency_violations = 0;
    performance_metrics_.timing_compliance = false;
    performance_metrics_.accuracy_compliance = false;
    performance_metrics_.max_airspeed_error_knots = 0.0;
    performance_metrics_.airspeed_consensus_available = false;
    performance_metrics_.airspeed_consensus_compliance = false;
    performance_metrics_.max_airspeed_disagreement_knots = 0.0;
    performance_metrics_.max_position_error_m = 0.0;
    performance_metrics_.accuracy_measurement_available = false;
    performance_metrics_.airspeed_accuracy_measurement_available = false;
    performance_metrics_.position_accuracy_measurement_available = false;
    performance_metrics_.reference_accuracy_measurement_available = false;
    performance_metrics_.reference_accuracy_compliance = false;
    performance_metrics_.accuracy_reference_status =
        SensorAccuracyValidation::ReferenceStatus::UNAVAILABLE;
    performance_metrics_.airspeed_accuracy_measurement_timestamp = TimePoint{};
    performance_metrics_.validated_airspeed_knots.reset();
    performance_metrics_.reference_accuracy_validation_count = 0;
    performance_metrics_.reference_accuracy_violation_count = 0;
    performance_metrics_.accuracy_reference_source_id.clear();
    performance_metrics_.last_update_time = std::chrono::steady_clock::now();
    
    // Initialize enhanced timing monitoring structures
    rate_monitor_ = ProcessingRateMonitor();
    latency_monitor_ = PipelineLatencyMonitor();

    // Initialize cross-sensor validation components (nullptr by default)
    // They will be created when initializeCrossSensorValidation() is called
    cross_sensor_validator_ = nullptr;
    correlation_framework_ = nullptr;
    anomaly_engine_ = nullptr;
    health_prediction_system_ = nullptr;

    std::cout << "SensorInterface initialized with formal 40Hz rate and 50ms latency monitoring" << std::endl;
}

SensorInterface::~SensorInterface() {
    stopPeriodicBIT();

    for (const auto& source : source_registrations_) {
        if (source.kind == SensorSourceKind::BUS) {
            SensorTimingValidation::getInstance().unregisterSensor(source.source_id);
        }
    }

    // Clean up resources
    air_data_sensors_.clear();
    inertial_sensors_.clear();
    weather_radar_sensors_.clear();
    radio_altimeter_sensors_.clear();
    windshear_detection_sensors_.clear();
}

StatusCode SensorInterface::initialize() {
    std::unique_lock<std::mutex> lock(mutex_);

    SensorVotingAlgorithms::VotingConfiguration voting_config;
    voting_config.threshold_percent = 5.0;
    voting_config.noise_factor = 2.0;
    voting_config.enable_adaptive_thresholds = true;
    voting_config.enable_fault_accommodation = true;
    voting_config.min_confidence_required = 0.7;
    voting_config.min_valid_sensors = 1;
    voting_config.enable_analytical_backup = false;
    voting_config.time_consistency_window_ms = 50.0;
    if (!sensor_voting_algorithms_ ||
        sensor_voting_algorithms_->initialize(voting_config) != StatusCode::OK) {
        std::cerr << "Failed to initialize sensor voting algorithms" << std::endl;
        return StatusCode::ERROR_GENERAL;
    }

    // Initialize enhanced sensor timing validation system
    auto& sensor_timing_validator = SensorTimingValidation::getInstance();
    if (sensor_timing_validator.initialize() != StatusCode::OK) {
        std::cerr << "Failed to initialize sensor timing validation" << std::endl;
        return StatusCode::ERROR_GENERAL;
    }

    // Enable real-time monitoring for timing validation
    sensor_timing_validator.enableRealTimeMonitoring(true);

    // Set timing violation callback for critical events
    sensor_timing_validator.setViolationCallback(
        [](const SensorTimingValidation::TimingViolationEvent& event) {
            const char* unit = event.violation_type == "rate" ? "Hz" : "ms";
            if (event.critical) {
                AP_LOG_CRITICAL_FMT(Subsystem::SENSOR_INTERFACE,
                                    "Critical sensor timing violation for %s %s %.2f %s (required %.2f %s)",
                                    event.sensor_id.c_str(), event.violation_type.c_str(),
                                    event.measured_value, unit, event.required_value, unit);
            } else {
                AP_LOG_WARNING_FMT(Subsystem::SENSOR_INTERFACE,
                                   "Sensor timing violation for %s %s %.2f %s (required %.2f %s)",
                                   event.sensor_id.c_str(), event.violation_type.c_str(),
                                   event.measured_value, unit, event.required_value, unit);
            }
        }
    );

    // Initialize time synchronization manager
    if (time_sync_manager_->initialize() != StatusCode::OK) {
        std::cerr << "Failed to initialize time synchronization manager" << std::endl;
        return StatusCode::ERROR_GENERAL;
    }
    
    // Initialize all sensors
    bool all_initialized = true;
    
    // Initialize air data sensors and register them for time sync
    for (auto& sensor : air_data_sensors_) {
        if (sensor->initialize() != StatusCode::OK) {
            all_initialized = false;
            std::cerr << "Failed to initialize air data sensor: " << sensor->getName() << std::endl;
        } else {
            // Register sensor for time synchronization (assume 40 Hz nominal rate)
            time_sync_manager_->registerSensor(sensor->getName(), 40.0);

            // Register sensor for explicit timing validation (50 Hz nominal for FCCs)
            sensor_timing_validator.resetStatistics(sensor->getName());
            sensor_timing_validator.registerSensor(sensor->getName(), "airdata");
        }
    }
    
    // Initialize inertial sensors and register them for time sync
    for (auto& sensor : inertial_sensors_) {
        if (sensor->initialize() != StatusCode::OK) {
            all_initialized = false;
            std::cerr << "Failed to initialize inertial sensor: " << sensor->getName() << std::endl;
        } else {
            // Register sensor for time synchronization (assume 40 Hz nominal rate)
            time_sync_manager_->registerSensor(sensor->getName(), 40.0);

            // Register sensor for explicit timing validation (50 Hz nominal for FCCs)
            sensor_timing_validator.resetStatistics(sensor->getName());
            sensor_timing_validator.registerSensor(sensor->getName(), "inertial");
        }
    }
    
    // Initialize weather radar sensors and register them for time sync
    for (auto& sensor : weather_radar_sensors_) {
        if (sensor->initialize() != StatusCode::OK) {
            all_initialized = false;
            std::cerr << "Failed to initialize weather radar sensor: " << sensor->getName() << std::endl;
        } else {
            // Register sensor for time synchronization (weather radar typically 1-5 Hz)
            time_sync_manager_->registerSensor(sensor->getName(), 2.0);
        }
    }
    
    // Initialize radio altimeter sensors and register them for time sync
    for (auto& sensor : radio_altimeter_sensors_) {
        if (sensor->initialize() != StatusCode::OK) {
            all_initialized = false;
            std::cerr << "Failed to initialize radio altimeter sensor: " << sensor->getName() << std::endl;
        } else {
            // Register sensor for time synchronization (radio altimeter typically 40 Hz)
            time_sync_manager_->registerSensor(sensor->getName(), 40.0);
        }
    }
    
    // Initialize windshear detection sensors and register them for time sync
    for (auto& sensor : windshear_detection_sensors_) {
        if (sensor->initialize() != StatusCode::OK) {
            all_initialized = false;
            std::cerr << "Failed to initialize windshear detection sensor: " << sensor->getName() << std::endl;
        } else {
            // Register sensor for time synchronization (windshear detection typically 10 Hz)
            time_sync_manager_->registerSensor(sensor->getName(), 10.0);
        }
    }
    
    // Initialize new sensor management components
    if (all_initialized) {
        // Initialize fallback manager
        if (fallback_manager_->initialize() != StatusCode::OK) {
            std::cerr << "Failed to initialize fallback manager" << std::endl;
            all_initialized = false;
        }
        
        // Initialize validation manager with reasonableness bounds
        if (validation_manager_->initialize(reasonableness_bounds_) != StatusCode::OK) {
            std::cerr << "Failed to initialize validation manager" << std::endl;
            all_initialized = false;
        }
        
        // Initialize periodic BIT
        if (periodic_bit_->initialize(std::shared_ptr<SensorInterface>(this, [](SensorInterface*){})) != StatusCode::OK) {
            std::cerr << "Failed to initialize periodic BIT" << std::endl;
            all_initialized = false;
        }
        
        // Configure fallback for critical sensors
        SensorFallbackManager::FallbackConfig airspeed_fallback{};
        airspeed_fallback.sensor_type = "airspeed";
        airspeed_fallback.primary_sensor_ids = {"airspeed_primary"};
        airspeed_fallback.fallback_sensor_ids = {"airspeed_secondary", "airspeed_tertiary"};
        airspeed_fallback.enable_analytical_model = true;
        airspeed_fallback.enable_last_known_good = true;
        airspeed_fallback.max_frozen_duration_ms = 2000.0;
        airspeed_fallback.analytical_model_confidence = 0.7;
        airspeed_fallback.default_safe_value = 250.0;  // Safe airspeed
        airspeed_fallback.default_safe_value_description = "250 knots safe operating speed";
        fallback_manager_->configureFallback(airspeed_fallback);
        
        SensorFallbackManager::FallbackConfig altitude_fallback{};
        altitude_fallback.sensor_type = "altitude";
        altitude_fallback.primary_sensor_ids = {"altitude_primary"};
        altitude_fallback.fallback_sensor_ids = {"altitude_secondary", "gps_altitude"};
        altitude_fallback.enable_analytical_model = true;
        altitude_fallback.enable_last_known_good = true;
        altitude_fallback.max_frozen_duration_ms = 3000.0;
        altitude_fallback.analytical_model_confidence = 0.8;
        altitude_fallback.default_safe_value = 10000.0;  // Safe altitude
        altitude_fallback.default_safe_value_description = "10000 ft safe altitude";
        fallback_manager_->configureFallback(altitude_fallback);
    }
    
    if (all_initialized) {
        const bool test_direct_sources = !source_registrations_.empty() &&
            std::all_of(source_registrations_.begin(), source_registrations_.end(),
                        [](const auto& source) { return source.kind == SensorSourceKind::DIRECT; });
        lock.unlock();

        // A bus receiver cannot demonstrate connectivity until acquisition starts.
        if (test_direct_sources) {
            if (!executePowerOnSelfTest().overall_pass) {
                return StatusCode::ERROR_HARDWARE_FAILURE;
            }
        } else {
            AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, "Awaiting sensor input for startup validation");
        }

        const StatusCode periodic_bit_status = startPeriodicBIT();
        if (periodic_bit_status != StatusCode::OK) {
            AP_LOG_ERROR(Subsystem::SENSOR_INTERFACE,
                         "Failed to start periodic sensor built in tests");
            return periodic_bit_status;
        }
    }
    
    return all_initialized ? StatusCode::OK : StatusCode::ERROR_HARDWARE_FAILURE;
}

StatusCode SensorInterface::update() {
    // Start comprehensive timing validation per DO-178C Section 3.2
    VALIDATE_FCC_TIMING("SensorInterface", "update");
    auto timingValidator = TimingValidation::getInstance().createValidator("SensorInterface", "update");

    // Get sensor timing validation instance for explicit 50Hz monitoring
    auto& sensor_timing_validator = SensorTimingValidation::getInstance();

    auto update_start_time = std::chrono::steady_clock::now();
    
    bool raw_sensor_data_valid = true;
    std::optional<SensorData> active_reference_data;
    SensorData previous_for_validation;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (accuracy_reference_data_) {
            active_reference_data = accuracy_reference_data_;
        }
        previous_for_validation = last_accepted_direct_data_;
    }
    std::vector<AirDataDriverSample> air_data_samples;
    std::vector<InertialDriverSample> inertial_samples;
    air_data_samples.reserve(air_data_sensors_.size());
    inertial_samples.reserve(inertial_sensors_.size());
    
    // Initialize end-to-end pipeline latency measurement
    PipelineLatencyMonitor::LatencyMeasurement current_measurement;
    current_measurement.sensor_read_start = update_start_time;
    
    timingValidator.recordPhase("sensor_processing_start");
    
    // Read all sensors with detailed timing validation for 40Hz requirement (25ms period)
    auto sensor_read_start = std::chrono::steady_clock::now();
    current_measurement.sensor_read_start = sensor_read_start;
    
    for (auto& sensor : air_data_sensors_) {
        // Create real-time monitor for this sensor
        auto sensor_monitor = sensor_timing_validator.createMonitor(sensor->getName());

        // Record sensor read start
        sensor_monitor->recordReadStart();
        auto single_sensor_start = std::chrono::steady_clock::now();

        // Read the sensor
        const bool read_succeeded = sensor->read() == StatusCode::OK;
        const bool sensor_valid = read_succeeded && sensor->isValid();
        AirDataDriverSample driver_sample;
        driver_sample.sensor_id = sensor->getName();
        driver_sample.timestamp = sensor->getLastUpdateTime();
        const auto sample_validation_time = std::chrono::steady_clock::now();
        const bool timestamp_fresh = isSensorSampleFresh(
            driver_sample.timestamp, sample_validation_time, MAX_BUS_SOURCE_AGE);
        if (read_succeeded) {
            driver_sample.airspeed = sensor->getAirspeed();
            driver_sample.altitude = sensor->getAltitude();
            driver_sample.angle_of_attack = sensor->getAngleOfAttack();
            driver_sample.sideslip = sensor->getSideslipAngle();
            SensorData candidate;
            candidate.timestamp = driver_sample.timestamp;
            candidate.airspeed_valid = sensor_valid && timestamp_fresh;
            candidate.altitude_valid = sensor_valid && timestamp_fresh;
            candidate.aoa_valid = sensor_valid && timestamp_fresh;
            candidate.sideslip_valid = sensor_valid && timestamp_fresh;
            candidate.state.airspeed = candidate.airspeed_knots = driver_sample.airspeed;
            candidate.state.altitude = candidate.altitude_ft = driver_sample.altitude;
            candidate.state.angle_of_attack = candidate.aoa_deg =
                driver_sample.angle_of_attack;
            candidate.state.sideslip_angle = driver_sample.sideslip;
            const auto bounds = reasonableness_bounds_->evaluateSensorData(
                candidate, candidate, 0.0, candidate);
            driver_sample.angle_of_attack_reading_available =
                timestamp_fresh && std::isfinite(driver_sample.angle_of_attack);
            driver_sample.airspeed_valid = candidate.airspeed_valid &&
                bounds.fieldAccepted("airspeed");
            driver_sample.altitude_valid = candidate.altitude_valid &&
                bounds.fieldAccepted("altitude");
            driver_sample.angle_of_attack_valid = candidate.aoa_valid &&
                bounds.fieldAccepted("angle_of_attack");
            driver_sample.sideslip_valid = candidate.sideslip_valid &&
                bounds.fieldAccepted("sideslip");
            if (sensor_valid &&
                (!driver_sample.airspeed_valid || !driver_sample.altitude_valid ||
                 !driver_sample.angle_of_attack_valid || !driver_sample.sideslip_valid)) {
                raw_sensor_data_valid = false;
            }
        }
        air_data_samples.push_back(std::move(driver_sample));

        // Record validation start (minimal processing between read and validation)
        sensor_monitor->recordValidationStart();

        auto single_sensor_time = std::chrono::steady_clock::now() - single_sensor_start;
        double sensorReadTimeMs = std::chrono::duration<double, std::milli>(single_sensor_time).count();

        // Validate individual sensor read time per Section 3.2 (should be << 25ms for 40Hz)
        VALIDATE_SENSOR_PROCESSING(sensor->getName(), sensorReadTimeMs);

        // Enforce 50Hz nominal update rate for this sensor
        sensor_timing_validator.enforceNominalUpdateRate(sensor->getName());

        // Record processing end for this sensor
        sensor_monitor->recordProcessingEnd();

        if (time_sync_enabled_ && sensor_valid && timestamp_fresh) {
            // Create timestamped sensor data for time synchronization
            TimestampedSensorData timestamped_data;
            const auto& sample = air_data_samples.back();
            timestamped_data.data.state.airspeed = sample.airspeed;
            timestamped_data.data.state.altitude = sample.altitude;
            timestamped_data.data.state.angle_of_attack = sample.angle_of_attack;
            timestamped_data.data.state.sideslip_angle = sample.sideslip;
            timestamped_data.data.airspeed_valid = sample.airspeed_valid;
            timestamped_data.data.altitude_valid = sample.altitude_valid;
            timestamped_data.data.aoa_valid = sample.angle_of_attack_valid;
            timestamped_data.data.sideslip_valid = sample.sideslip_valid;
            timestamped_data.timestamp = sample.timestamp;
            timestamped_data.sensor_id = sensor->getName();
            timestamped_data.is_valid = sample.airspeed_valid || sample.altitude_valid ||
                sample.angle_of_attack_valid || sample.sideslip_valid;
            
            time_sync_manager_->addSensorData(timestamped_data);
        }
    }
    
    timingValidator.recordPhase("air_data_sensors_complete");
    
    for (auto& sensor : inertial_sensors_) {
        // Create real-time monitor for this sensor
        auto sensor_monitor = sensor_timing_validator.createMonitor(sensor->getName());

        // Record sensor read start
        sensor_monitor->recordReadStart();
        auto single_sensor_start = std::chrono::steady_clock::now();

        // Read the sensor
        const bool sensor_valid = sensor->read() == StatusCode::OK && sensor->isValid();
        InertialDriverSample driver_sample;
        driver_sample.sensor_id = sensor->getName();
        driver_sample.timestamp = sensor->getLastUpdateTime();
        const bool timestamp_fresh = isSensorSampleFresh(
            driver_sample.timestamp, std::chrono::steady_clock::now(), MAX_BUS_SOURCE_AGE);
        if (sensor_valid) {
            driver_sample.attitude = sensor->getAttitude();
            sensor->getAngularRates(driver_sample.pitch_rate,
                                    driver_sample.roll_rate,
                                    driver_sample.yaw_rate);
            sensor->getAccelerations(driver_sample.nx,
                                     driver_sample.ny,
                                     driver_sample.nz);
            SensorData candidate;
            candidate.timestamp = driver_sample.timestamp;
            candidate.attitude_valid = timestamp_fresh;
            candidate.rates_valid = timestamp_fresh;
            candidate.state.attitude = candidate.attitude = driver_sample.attitude;
            candidate.state.pitch_rate = driver_sample.pitch_rate;
            candidate.state.roll_rate = driver_sample.roll_rate;
            candidate.state.yaw_rate = driver_sample.yaw_rate;
            candidate.state.nx = driver_sample.nx;
            candidate.state.ny = driver_sample.ny;
            candidate.state.nz = driver_sample.nz;
            const auto bounds = reasonableness_bounds_->evaluateSensorData(
                candidate, candidate, 0.0, candidate);
            driver_sample.pitch_valid = timestamp_fresh && bounds.fieldAccepted("pitch");
            driver_sample.roll_valid = timestamp_fresh && bounds.fieldAccepted("roll");
            driver_sample.yaw_valid = timestamp_fresh && bounds.fieldAccepted("heading");
            driver_sample.pitch_rate_valid = timestamp_fresh && bounds.fieldAccepted("pitch_rate");
            driver_sample.roll_rate_valid = timestamp_fresh && bounds.fieldAccepted("roll_rate");
            driver_sample.yaw_rate_valid = timestamp_fresh && bounds.fieldAccepted("yaw_rate");
            driver_sample.nx_valid = timestamp_fresh && bounds.fieldAccepted("nx");
            driver_sample.ny_valid = timestamp_fresh && bounds.fieldAccepted("ny");
            driver_sample.nz_valid = timestamp_fresh && bounds.fieldAccepted("nz");
            if (!driver_sample.pitch_valid || !driver_sample.roll_valid ||
                !driver_sample.yaw_valid || !driver_sample.pitch_rate_valid ||
                !driver_sample.roll_rate_valid || !driver_sample.yaw_rate_valid ||
                !driver_sample.nx_valid || !driver_sample.ny_valid ||
                !driver_sample.nz_valid) {
                raw_sensor_data_valid = false;
            }
        }
        inertial_samples.push_back(std::move(driver_sample));

        // Record validation start
        sensor_monitor->recordValidationStart();

        auto single_sensor_time = std::chrono::steady_clock::now() - single_sensor_start;
        double sensorReadTimeMs = std::chrono::duration<double, std::milli>(single_sensor_time).count();

        // Validate individual sensor read time per Section 3.2 (should be << 25ms for 40Hz)
        VALIDATE_SENSOR_PROCESSING(sensor->getName(), sensorReadTimeMs);

        // Enforce 50Hz nominal update rate for this sensor
        sensor_timing_validator.enforceNominalUpdateRate(sensor->getName());

        // Record processing end for this sensor
        sensor_monitor->recordProcessingEnd();

        if (time_sync_enabled_ && sensor_valid && timestamp_fresh) {
            // Create timestamped sensor data for time synchronization
            TimestampedSensorData timestamped_data;
            const auto& sample = inertial_samples.back();
            timestamped_data.data.state.attitude = sample.attitude;
            timestamped_data.data.state.heading = sample.attitude.yaw;
            timestamped_data.data.state.pitch_rate = sample.pitch_rate;
            timestamped_data.data.state.roll_rate = sample.roll_rate;
            timestamped_data.data.state.yaw_rate = sample.yaw_rate;
            timestamped_data.data.state.nx = sample.nx;
            timestamped_data.data.state.ny = sample.ny;
            timestamped_data.data.state.nz = sample.nz;
            timestamped_data.data.attitude_valid = sample.pitch_valid &&
                sample.roll_valid && sample.yaw_valid;
            timestamped_data.data.rates_valid = sample.pitch_rate_valid &&
                sample.roll_rate_valid && sample.yaw_rate_valid && sample.nx_valid &&
                sample.ny_valid && sample.nz_valid;
            timestamped_data.timestamp = sample.timestamp;
            timestamped_data.sensor_id = sample.sensor_id;
            timestamped_data.is_valid = timestamped_data.data.attitude_valid ||
                timestamped_data.data.rates_valid;
            
            time_sync_manager_->addSensorData(timestamped_data);
        }
    }
    
    timingValidator.recordPhase("inertial_sensors_complete");
    
    // Read weather radar sensors with timing validation
    for (auto& sensor : weather_radar_sensors_) {
        auto single_sensor_start = std::chrono::steady_clock::now();
        sensor->read();
        auto single_sensor_time = std::chrono::steady_clock::now() - single_sensor_start;
        double sensorReadTimeMs = std::chrono::duration<double, std::milli>(single_sensor_time).count();
        
        // Validate individual sensor read time (weather radar can be slower, but should be < 100ms)
        VALIDATE_SENSOR_PROCESSING(sensor->getName(), sensorReadTimeMs);
        
        if (time_sync_enabled_ && sensor->isValid()) {
            // Create timestamped sensor data for time synchronization
            TimestampedSensorData timestamped_data;
            // Weather radar data is stored in structured format in sensor data
            timestamped_data.data.weather_radar_valid = true;
            timestamped_data.timestamp = sensor->getLastUpdateTime();
            timestamped_data.sensor_id = sensor->getName();
            timestamped_data.is_valid = true;
            
            time_sync_manager_->addSensorData(timestamped_data);
        }
    }
    
    timingValidator.recordPhase("weather_radar_sensors_complete");
    
    // Read radio altimeter sensors with timing validation (critical for landing - DAL A)
    for (auto& sensor : radio_altimeter_sensors_) {
        auto single_sensor_start = std::chrono::steady_clock::now();
        sensor->read();
        auto single_sensor_time = std::chrono::steady_clock::now() - single_sensor_start;
        double sensorReadTimeMs = std::chrono::duration<double, std::milli>(single_sensor_time).count();
        
        // Validate individual sensor read time per Section 3.2 (critical sensor - strict timing)
        VALIDATE_SENSOR_PROCESSING(sensor->getName(), sensorReadTimeMs);
        
        if (time_sync_enabled_ && sensor->isValid()) {
            // Create timestamped sensor data for time synchronization
            TimestampedSensorData timestamped_data;
            timestamped_data.data.radio_altimeter.radio_altitude = sensor->getRadioAltitude();
            timestamped_data.data.radio_altimeter.radio_altitude_rate = sensor->getRadioAltitudeRate();
            timestamped_data.data.radio_altimeter.in_valid_range = sensor->isInValidRange();
            timestamped_data.data.radio_altimeter.measurement_confidence = sensor->getMeasurementConfidence();
            timestamped_data.data.radio_altimeter_valid = true;
            timestamped_data.timestamp = sensor->getLastUpdateTime();
            timestamped_data.sensor_id = sensor->getName();
            timestamped_data.is_valid = true;
            
            time_sync_manager_->addSensorData(timestamped_data);
        }
    }
    
    timingValidator.recordPhase("radio_altimeter_sensors_complete");
    
    // Read windshear detection sensors with timing validation (critical for safety - DAL A)
    for (auto& sensor : windshear_detection_sensors_) {
        auto single_sensor_start = std::chrono::steady_clock::now();
        sensor->read();
        auto single_sensor_time = std::chrono::steady_clock::now() - single_sensor_start;
        double sensorReadTimeMs = std::chrono::duration<double, std::milli>(single_sensor_time).count();
        
        // Validate individual sensor read time per Section 3.2 (critical sensor - strict timing)
        VALIDATE_SENSOR_PROCESSING(sensor->getName(), sensorReadTimeMs);
        
        if (time_sync_enabled_ && sensor->isValid()) {
            // Create timestamped sensor data for time synchronization
            TimestampedSensorData timestamped_data;
            auto windshear_data = sensor->getWindshearData();
            timestamped_data.data.windshear_detection.severity = static_cast<int>(windshear_data.severity);
            timestamped_data.data.windshear_detection.intensity_knots = windshear_data.intensity_knots;
            timestamped_data.data.windshear_detection.gradient_per_100ft = windshear_data.gradient_per_100ft;
            timestamped_data.data.windshear_detection.wind_direction = windshear_data.wind_direction_deg;
            timestamped_data.data.windshear_detection.distance_nm = windshear_data.distance_nm;
            timestamped_data.data.windshear_detection.altitude_agl_ft = windshear_data.altitude_agl_ft;
            timestamped_data.data.windshear_detection.microburst_detected = windshear_data.microburst_detected;
            timestamped_data.data.windshear_detection.wind_gusts_detected = windshear_data.wind_gusts_detected;
            timestamped_data.data.windshear_detection.warning_active = sensor->isWindshearWarningActive();
            timestamped_data.data.windshear_detection.caution_active = sensor->isWindshearCautionActive();
            timestamped_data.data.windshear_detection_valid = true;
            timestamped_data.timestamp = sensor->getLastUpdateTime();
            timestamped_data.sensor_id = sensor->getName();
            timestamped_data.is_valid = true;
            
            time_sync_manager_->addSensorData(timestamped_data);
        }
    }
    
    timingValidator.recordPhase("windshear_detection_sensors_complete");
    
    // Create new sensor data
    SensorData new_sensor_data;
    new_sensor_data.timestamp = update_start_time;
    new_sensor_data.state.timestamp = update_start_time;
    
    // Initialize validity flags
    new_sensor_data.airspeed_valid = false;
    new_sensor_data.altitude_valid = false;
    new_sensor_data.attitude_valid = false;
    new_sensor_data.aoa_valid = false;
    new_sensor_data.rates_valid = false;
    new_sensor_data.weather_radar_valid = false;
    new_sensor_data.radio_altimeter_valid = false;
    new_sensor_data.windshear_detection_valid = false;
    
    // Process weather radar sensors  
    int valid_weather_radar_count = 0;
    WeatherRadarData fused_weather_radar;
    std::vector<WeatherCell> all_weather_cells;
    double total_radar_range = 0.0;
    double total_radar_tilt = 0.0;
    int max_intensity_overall = 0;
    bool weather_hazard_detected = false;
    
    for (const auto& sensor : weather_radar_sensors_) {
        if (sensor->isValid()) {
            valid_weather_radar_count++;
            
            // Accumulate weather cells from all radars
            auto weather_cells = sensor->getWeatherCells();
            all_weather_cells.insert(all_weather_cells.end(), weather_cells.begin(), weather_cells.end());
            
            total_radar_range += sensor->getRadarRange();
            total_radar_tilt += sensor->getRadarTilt();
            
            // Track maximum intensity and hazards
            for (const auto& cell : weather_cells) {
                if (cell.intensity_level > max_intensity_overall) {
                    max_intensity_overall = cell.intensity_level;
                }
                if (cell.intensity_level >= 4) {  // Level 4+ considered hazardous
                    weather_hazard_detected = true;
                }
            }
        }
    }
    
    // Process radio altimeter sensors (critical for landing - use most conservative approach)
    int valid_radio_altimeter_count = 0;
    RadioAltimeterData fused_radio_altimeter;
    double total_radio_altitude = 0.0;
    double total_radio_altitude_rate = 0.0;
    double min_measurement_confidence = 1.0;
    bool any_ground_proximity_warning = false;
    bool any_at_decision_height = false;
    bool all_in_valid_range = true;
    
    for (const auto& sensor : radio_altimeter_sensors_) {
        if (sensor->isValid()) {
            valid_radio_altimeter_count++;
            
            total_radio_altitude += sensor->getRadioAltitude();
            total_radio_altitude_rate += sensor->getRadioAltitudeRate();
            
            // For safety-critical functions, use most conservative values
            if (sensor->getMeasurementConfidence() < min_measurement_confidence) {
                min_measurement_confidence = sensor->getMeasurementConfidence();
            }
            
            if (sensor->getGroundProximityWarning()) {
                any_ground_proximity_warning = true;
            }
            
            if (!sensor->isInValidRange()) {
                all_in_valid_range = false;
            }
        }
    }
    
    // Process windshear detection sensors (critical for safety - use most conservative approach)
    int valid_windshear_detection_count = 0;
    WindshearDetectionData fused_windshear_detection;
    WindshearDetectionSensor::WindshearSeverity max_severity = WindshearDetectionSensor::WindshearSeverity::NO_WINDSHEAR;
    double max_intensity_knots = 0.0;
    double max_gradient_per_100ft = 0.0;
    bool any_warning_active = false;
    bool any_caution_active = false;
    bool any_microburst_detected = false;
    bool any_wind_gusts_detected = false;
    
    for (const auto& sensor : windshear_detection_sensors_) {
        if (sensor->isValid()) {
            valid_windshear_detection_count++;
            
            auto windshear_data = sensor->getWindshearData();
            
            // For safety-critical warnings, use most conservative (highest severity) values
            if (windshear_data.severity > max_severity) {
                max_severity = windshear_data.severity;
                fused_windshear_detection.wind_direction = windshear_data.wind_direction_deg;
                fused_windshear_detection.distance_nm = windshear_data.distance_nm;
                fused_windshear_detection.altitude_agl_ft = windshear_data.altitude_agl_ft;
            }
            
            if (windshear_data.intensity_knots > max_intensity_knots) {
                max_intensity_knots = windshear_data.intensity_knots;
            }
            
            if (windshear_data.gradient_per_100ft > max_gradient_per_100ft) {
                max_gradient_per_100ft = windshear_data.gradient_per_100ft;
            }
            
            // Any sensor detecting these conditions triggers the alert
            if (sensor->isWindshearWarningActive()) {
                any_warning_active = true;
            }
            
            if (sensor->isWindshearCautionActive()) {
                any_caution_active = true;
            }
            
            if (windshear_data.microburst_detected) {
                any_microburst_detected = true;
            }
            
            if (windshear_data.wind_gusts_detected) {
                any_wind_gusts_detected = true;
            }
        }
    }
    
    timingValidator.recordPhase("inertial_sensors_complete");
    
    // Calculate averages from valid sensors with fusion timing validation
    auto fusion_start = std::chrono::steady_clock::now();
    current_measurement.fusion_start = fusion_start;
    
    // Calculate and validate sensor read phase latency
    double sensor_read_time = std::chrono::duration<double, std::milli>(fusion_start - sensor_read_start).count();
    current_measurement.sensor_read_latency_ms = sensor_read_time;
    
    if (sensor_read_time > 20.0) {  // Sensor read should be much faster than total budget
        std::cerr << "WARNING: Sensor read phase exceeded 20ms: " << sensor_read_time << "ms" << std::endl;
    }
    
    const auto fuse_driver_field = [&](const auto& samples,
                                       const auto& get_value,
                                       const auto& is_valid,
                                       double absolute_tolerance) {
        DriverFusionValue fusion;
        std::vector<SensorMeasurement> measurements;
        measurements.reserve(samples.size());
        for (const auto& sample : samples) {
            measurements.push_back(makeDriverMeasurement(
                sample.sensor_id,
                sample.timestamp,
                get_value(sample),
                is_valid(sample)));
        }
        if (measurements.empty() || !sensor_voting_algorithms_) {
            return fusion;
        }

        const auto voting_result = sensor_voting_algorithms_->adaptiveVoting(
            measurements, getDriverRedundancyLevel(measurements.size()),
            absolute_tolerance);
        if (voting_result.valid_sensors.empty() ||
            !std::isfinite(voting_result.voted_value)) {
            fusion.unresolved_disagreement =
                voting_result.unresolved_disagreement;
            return fusion;
        }

        fusion.value = voting_result.voted_value;
        fusion.valid = true;
        fusion.quality_factor = clampSensorQuality(voting_result.confidence);
        fusion.confidence = clampSensorQuality(voting_result.confidence);
        fusion.uncertainty = std::max(0.0, voting_result.uncertainty);
        fusion.degraded = voting_result.degraded_mode;
        for (const auto& sensor_id : voting_result.valid_sensors) {
            addDriverSourceQuality(fusion, sensor_id, measurements, true);
        }
        for (const auto& sensor_id : voting_result.rejected_sensors) {
            addDriverSourceQuality(fusion, sensor_id, measurements, false);
            appendUniqueSensorSource(fusion.rejected_sources,
                                     sourceIdFromMeasurementId(sensor_id));
        }
        return fusion;
    };

    const auto fuse_driver_heading = [&](const auto& samples,
                                         const auto& get_value,
                                         const auto& is_valid,
                                         double absolute_tolerance) {
        DriverFusionValue fusion;
        std::vector<SensorMeasurement> measurements;
        measurements.reserve(samples.size());
        for (const auto& sample : samples) {
            const double value = get_value(sample);
            const double normalized = std::isfinite(value)
                ? std::fmod(value + 360.0, 360.0)
                : 0.0;
            measurements.push_back(makeDriverMeasurement(
                sample.sensor_id,
                sample.timestamp,
                normalized,
                is_valid(sample) && std::isfinite(value)));
        }
        if (measurements.empty() || !sensor_voting_algorithms_) {
            return fusion;
        }

        const double reference = measurements.front().value;
        for (auto& measurement : measurements) {
            while (measurement.value - reference > 180.0) {
                measurement.value -= 360.0;
            }
            while (measurement.value - reference < -180.0) {
                measurement.value += 360.0;
            }
        }

        const auto voting_result = sensor_voting_algorithms_->adaptiveVoting(
            measurements, getDriverRedundancyLevel(measurements.size()),
            absolute_tolerance);
        if (voting_result.valid_sensors.empty() ||
            !std::isfinite(voting_result.voted_value)) {
            fusion.unresolved_disagreement =
                voting_result.unresolved_disagreement;
            return fusion;
        }

        fusion.value = std::fmod(voting_result.voted_value + 360.0, 360.0);
        fusion.valid = true;
        fusion.quality_factor = clampSensorQuality(voting_result.confidence);
        fusion.confidence = clampSensorQuality(voting_result.confidence);
        fusion.uncertainty = std::max(0.0, voting_result.uncertainty);
        fusion.degraded = voting_result.degraded_mode;
        for (const auto& sensor_id : voting_result.valid_sensors) {
            addDriverSourceQuality(fusion, sensor_id, measurements, true);
        }
        for (const auto& sensor_id : voting_result.rejected_sensors) {
            addDriverSourceQuality(fusion, sensor_id, measurements, false);
            appendUniqueSensorSource(fusion.rejected_sources,
                                     sourceIdFromMeasurementId(sensor_id));
        }
        return fusion;
    };

    const DriverFusionValue airspeed = fuse_driver_field(
        air_data_samples,
        [](const AirDataDriverSample& sample) { return sample.airspeed; },
        [](const AirDataDriverSample& sample) { return sample.airspeed_valid; },
        SensorDisagreementLimits::airspeed_knots);
    const DriverFusionValue altitude = fuse_driver_field(
        air_data_samples,
        [](const AirDataDriverSample& sample) { return sample.altitude; },
        [](const AirDataDriverSample& sample) { return sample.altitude_valid; },
        SensorDisagreementLimits::altitude_feet);
    const DriverFusionValue angle_of_attack = fuse_driver_field(
        air_data_samples,
        [](const AirDataDriverSample& sample) { return sample.angle_of_attack; },
        [](const AirDataDriverSample& sample) {
            return sample.angle_of_attack_valid;
        },
        SensorDisagreementLimits::aoa_degrees);
    const DriverFusionValue sideslip = fuse_driver_field(
        air_data_samples,
        [](const AirDataDriverSample& sample) { return sample.sideslip; },
        [](const AirDataDriverSample& sample) { return sample.sideslip_valid; },
        SensorDisagreementLimits::sideslip_degrees);

    if (airspeed.valid) {
        new_sensor_data.state.airspeed = airspeed.value;
        new_sensor_data.airspeed_knots = airspeed.value;
        new_sensor_data.airspeed_valid = true;
    }
    if (altitude.valid) {
        new_sensor_data.state.altitude = altitude.value;
        new_sensor_data.altitude_ft = altitude.value;
        new_sensor_data.altitude_valid = true;
    }
    if (angle_of_attack.valid) {
        new_sensor_data.state.angle_of_attack = angle_of_attack.value;
        new_sensor_data.aoa_deg = angle_of_attack.value;
        new_sensor_data.aoa_valid = true;
    }

    auto& aoa_status = new_sensor_data.state.sensor_status;
    const auto aoa_channels = aoa_status.physicalAoAChannels();
    for (const auto& channel : aoa_channels) {
        channel.clear();
    }
    const auto aoa_status_time = std::chrono::steady_clock::now();
    for (size_t index = 0; index < air_data_samples.size() &&
                            index < aoa_channels.size(); ++index) {
        const auto& sample = air_data_samples[index];
        const auto& channel = aoa_channels[index];
        const bool timestamp_fresh = sample.timestamp != TimePoint{} &&
            sample.timestamp <= aoa_status_time &&
            aoa_status_time - sample.timestamp <= MAX_BUS_SOURCE_AGE;
        const bool rejected = std::find(
            angle_of_attack.rejected_sources.begin(),
            angle_of_attack.rejected_sources.end(), sample.sensor_id) !=
            angle_of_attack.rejected_sources.end();
        channel.sensor_id = sample.sensor_id;
        channel.timestamp = sample.timestamp;
        channel.reading_available = sample.angle_of_attack_reading_available &&
                                    timestamp_fresh;
        channel.valid = sample.angle_of_attack_valid && timestamp_fresh && !rejected;
        channel.value = sample.angle_of_attack_reading_available
            ? sample.angle_of_attack : 0.0;
        channel.quality = channel.valid ? 1.0 : 0.0;
    }
    aoa_status.aoa_degraded = aoa_status.countValidPhysicalAoASensors() < 2;
    aoa_status.updateAggregateStatus();

    if (sideslip.valid) {
        new_sensor_data.state.sideslip_angle = sideslip.value;
        new_sensor_data.sideslip_valid = true;
    }

    const DriverFusionValue pitch = fuse_driver_field(
        inertial_samples,
        [](const InertialDriverSample& sample) {
            return sample.attitude.pitch;
        },
        [](const InertialDriverSample& sample) { return sample.pitch_valid; },
        SensorDisagreementLimits::attitude_degrees);
    const DriverFusionValue roll = fuse_driver_field(
        inertial_samples,
        [](const InertialDriverSample& sample) {
            return sample.attitude.roll;
        },
        [](const InertialDriverSample& sample) { return sample.roll_valid; },
        SensorDisagreementLimits::attitude_degrees);
    const DriverFusionValue yaw = fuse_driver_heading(
        inertial_samples,
        [](const InertialDriverSample& sample) {
            return sample.attitude.yaw;
        },
        [](const InertialDriverSample& sample) { return sample.yaw_valid; },
        SensorDisagreementLimits::heading_degrees);

    if (pitch.valid) {
        new_sensor_data.state.attitude.pitch = pitch.value;
    }
    if (roll.valid) {
        new_sensor_data.state.attitude.roll = roll.value;
    }
    if (yaw.valid) {
        new_sensor_data.state.attitude.yaw = yaw.value;
        new_sensor_data.state.heading = yaw.value;
    }
    new_sensor_data.attitude = new_sensor_data.state.attitude;
    new_sensor_data.attitude_valid = pitch.valid && roll.valid && yaw.valid;

    const DriverFusionValue pitch_rate = fuse_driver_field(
        inertial_samples,
        [](const InertialDriverSample& sample) { return sample.pitch_rate; },
        [](const InertialDriverSample& sample) {
            return sample.pitch_rate_valid;
        },
        SensorDisagreementLimits::angular_rate_degrees_per_second);
    const DriverFusionValue roll_rate = fuse_driver_field(
        inertial_samples,
        [](const InertialDriverSample& sample) { return sample.roll_rate; },
        [](const InertialDriverSample& sample) {
            return sample.roll_rate_valid;
        },
        SensorDisagreementLimits::angular_rate_degrees_per_second);
    const DriverFusionValue yaw_rate = fuse_driver_field(
        inertial_samples,
        [](const InertialDriverSample& sample) { return sample.yaw_rate; },
        [](const InertialDriverSample& sample) {
            return sample.yaw_rate_valid;
        },
        SensorDisagreementLimits::angular_rate_degrees_per_second);
    if (pitch_rate.valid) {
        new_sensor_data.state.pitch_rate = pitch_rate.value;
    }
    if (roll_rate.valid) {
        new_sensor_data.state.roll_rate = roll_rate.value;
    }
    if (yaw_rate.valid) {
        new_sensor_data.state.yaw_rate = yaw_rate.value;
    }
    new_sensor_data.rates_valid = pitch_rate.valid && roll_rate.valid && yaw_rate.valid;

    constexpr double acceleration_tolerance =
        autopilot::CrossSensorReasonablenessValidator::Config{}.accelerationTolerance;
    const DriverFusionValue nx = fuse_driver_field(
        inertial_samples,
        [](const InertialDriverSample& sample) { return sample.nx; },
        [](const InertialDriverSample& sample) { return sample.nx_valid; },
        acceleration_tolerance);
    const DriverFusionValue ny = fuse_driver_field(
        inertial_samples,
        [](const InertialDriverSample& sample) { return sample.ny; },
        [](const InertialDriverSample& sample) { return sample.ny_valid; },
        acceleration_tolerance);
    const DriverFusionValue nz = fuse_driver_field(
        inertial_samples,
        [](const InertialDriverSample& sample) { return sample.nz; },
        [](const InertialDriverSample& sample) { return sample.nz_valid; },
        acceleration_tolerance);
    if (nx.valid) {
        new_sensor_data.state.nx = nx.value;
    }
    if (ny.valid) {
        new_sensor_data.state.ny = ny.value;
    }
    if (nz.valid) {
        new_sensor_data.state.nz = nz.value;
    }

    const auto record_driver_fusion = [&](const DriverFusionValue& fusion) {
        auto& metadata = new_sensor_data.fusion_metadata;
        if (!fusion.valid) {
            if (fusion.unresolved_disagreement) {
                metadata.unresolved_disagreement = true;
                metadata.degraded = true;
            }
            return;
        }

        const bool metadata_was_valid = metadata.valid;
        if (!metadata_was_valid) {
            metadata.quality_factor = clampSensorQuality(fusion.quality_factor);
            metadata.confidence = clampSensorQuality(fusion.confidence);
            metadata.uncertainty = std::max(0.0, fusion.uncertainty);
        } else {
            metadata.quality_factor = std::min(
                clampSensorQuality(metadata.quality_factor),
                clampSensorQuality(fusion.quality_factor));
            metadata.confidence = std::min(
                clampSensorQuality(metadata.confidence),
                clampSensorQuality(fusion.confidence));
            metadata.uncertainty = std::max(metadata.uncertainty,
                                            std::max(0.0, fusion.uncertainty));
        }
        metadata.valid = true;
        metadata.degraded = metadata.degraded || fusion.degraded;
        if (metadata.source_id.empty()) {
            metadata.source_id = fusion.source_id;
        }
        for (const auto& source_id : fusion.contributing_sources) {
            appendUniqueSensorSource(metadata.contributing_sources, source_id);
        }
        for (const auto& source_id : fusion.rejected_sources) {
            addRejectedSensorSource(metadata, source_id);
        }
        for (const auto& source_quality : fusion.source_quality) {
            addSensorSourceQuality(metadata, source_quality.source_id,
                                   source_quality.quality_factor,
                                   source_quality.valid);
        }
    };

    record_driver_fusion(airspeed);
    record_driver_fusion(altitude);
    record_driver_fusion(angle_of_attack);
    record_driver_fusion(sideslip);
    record_driver_fusion(pitch);
    record_driver_fusion(roll);
    record_driver_fusion(yaw);
    record_driver_fusion(pitch_rate);
    record_driver_fusion(roll_rate);
    record_driver_fusion(yaw_rate);
    record_driver_fusion(nx);
    record_driver_fusion(ny);
    record_driver_fusion(nz);

    std::optional<std::chrono::steady_clock::time_point> complete_measurement_time;
    std::optional<std::chrono::steady_clock::time_point> latest_measurement_time;
    bool complete_measurement_timestamps_valid = true;
    const auto acquisition_complete = std::chrono::steady_clock::now();
    const auto include_measurement_sources = [&](const auto& samples,
                                                 const DriverFusionValue& fusion) {
        if (!fusion.valid || fusion.contributing_sources.empty()) {
            complete_measurement_timestamps_valid = false;
            return;
        }

        for (const auto& source_id : fusion.contributing_sources) {
            const auto sample = std::find_if(
                samples.begin(), samples.end(),
                [&source_id](const auto& candidate) {
                    return sourceIdFromMeasurementId(candidate.sensor_id) == source_id;
                });
            if (sample == samples.end() ||
                sample->timestamp == TimePoint{} || sample->timestamp > acquisition_complete) {
                complete_measurement_timestamps_valid = false;
                continue;
            }
            if (!complete_measurement_time ||
                sample->timestamp < *complete_measurement_time) {
                complete_measurement_time = sample->timestamp;
            }
            if (!latest_measurement_time ||
                sample->timestamp > *latest_measurement_time) {
                latest_measurement_time = sample->timestamp;
            }
        }
    };
    include_measurement_sources(air_data_samples, airspeed);
    include_measurement_sources(air_data_samples, altitude);
    include_measurement_sources(air_data_samples, angle_of_attack);
    if (sideslip.valid) include_measurement_sources(air_data_samples, sideslip);
    include_measurement_sources(inertial_samples, pitch);
    include_measurement_sources(inertial_samples, roll);
    include_measurement_sources(inertial_samples, yaw);
    include_measurement_sources(inertial_samples, pitch_rate);
    include_measurement_sources(inertial_samples, roll_rate);
    include_measurement_sources(inertial_samples, yaw_rate);
    if (nx.valid) include_measurement_sources(inertial_samples, nx);
    if (ny.valid) include_measurement_sources(inertial_samples, ny);
    if (nz.valid) include_measurement_sources(inertial_samples, nz);
    if (complete_measurement_time) {
        new_sensor_data.state.oldest_contributing_sample = *complete_measurement_time;
    }
    if (latest_measurement_time) {
        new_sensor_data.timestamp = *latest_measurement_time;
        new_sensor_data.state.timestamp = *latest_measurement_time;
    }

    if (new_sensor_data.fusion_metadata.valid) {
        new_sensor_data.fusion_metadata.fusion_time = new_sensor_data.timestamp;
        new_sensor_data.signalQuality =
            clampSensorQuality(new_sensor_data.fusion_metadata.quality_factor);
        new_sensor_data.state.sensor_degradation = std::max(
            new_sensor_data.state.sensor_degradation,
            1.0 - new_sensor_data.signalQuality);
    }
    
    // Process weather radar sensor data (fusion combines all radar data)
    if (valid_weather_radar_count > 0) {
        fused_weather_radar.weather_cells = all_weather_cells;
        fused_weather_radar.radar_range_nm = total_radar_range / valid_weather_radar_count;
        fused_weather_radar.radar_tilt = total_radar_tilt / valid_weather_radar_count;
        fused_weather_radar.weather_hazard_on_path = weather_hazard_detected;
        fused_weather_radar.max_intensity_ahead = max_intensity_overall;
        
        new_sensor_data.weather_radar = fused_weather_radar;
        new_sensor_data.weather_radar_valid = true;
    }
    
    // Process radio altimeter sensor data (use averaged values with conservative safety flags)
    if (valid_radio_altimeter_count > 0) {
        fused_radio_altimeter.radio_altitude = total_radio_altitude / valid_radio_altimeter_count;
        fused_radio_altimeter.radio_altitude_rate = total_radio_altitude_rate / valid_radio_altimeter_count;
        fused_radio_altimeter.measurement_confidence = min_measurement_confidence;
        fused_radio_altimeter.ground_proximity_warning = any_ground_proximity_warning;
        fused_radio_altimeter.at_decision_height = any_at_decision_height;
        fused_radio_altimeter.in_valid_range = all_in_valid_range;
        
        new_sensor_data.radio_altimeter = fused_radio_altimeter;
        new_sensor_data.radio_altimeter_valid = true;
    }
    
    // Process windshear detection sensor data (use most conservative/severe values for safety)
    if (valid_windshear_detection_count > 0) {
        fused_windshear_detection.severity = static_cast<int>(max_severity);
        fused_windshear_detection.intensity_knots = max_intensity_knots;
        fused_windshear_detection.gradient_per_100ft = max_gradient_per_100ft;
        fused_windshear_detection.microburst_detected = any_microburst_detected;
        fused_windshear_detection.wind_gusts_detected = any_wind_gusts_detected;
        fused_windshear_detection.warning_active = any_warning_active;
        fused_windshear_detection.caution_active = any_caution_active;
        
        // Generate escape guidance if warning is active
        if (any_warning_active && valid_windshear_detection_count > 0) {
            // Use first valid sensor for escape guidance (they should be consistent)
            for (const auto& sensor : windshear_detection_sensors_) {
                if (sensor->isValid() && sensor->isWindshearWarningActive()) {
                    fused_windshear_detection.escape_guidance = sensor->getWindshearEscapeGuidance(
                        new_sensor_data.state.airspeed, 
                        new_sensor_data.state.altitude
                    );
                    break;
                }
            }
        }
        
        new_sensor_data.windshear_detection = fused_windshear_detection;
        new_sensor_data.windshear_detection_valid = true;
    }
    
    auto fusion_time = std::chrono::steady_clock::now() - fusion_start;
    double fusionTimeMs = std::chrono::duration<double, std::milli>(fusion_time).count();
    timingValidator.recordPhase("data_fusion_complete");
    timingValidator.recordMetric("fusion_time_ms", fusionTimeMs);
    
    // Validate the sensor data with fault detection timing validation per Section 3.1 (≤ 200ms)
    auto validation_start = std::chrono::steady_clock::now();
    current_measurement.validation_start = validation_start;

    // Calculate and validate data fusion phase latency
    double fusion_latency_ms = std::chrono::duration<double, std::milli>(validation_start - fusion_start).count();
    current_measurement.fusion_latency_ms = fusion_latency_ms;

    if (fusion_latency_ms > 15.0) {  // Fusion should be fast
        std::cerr << "WARNING: Data fusion phase exceeded 15ms: " << fusion_latency_ms << "ms" << std::endl;
    }

    // CHECK SENSOR TIMING COMPLIANCE before data validation
    for (const auto& sensor : air_data_sensors_) {
        if (!sensor_timing_validator.isSensorCompliant(sensor->getName())) {
            std::cerr << "CRITICAL: Sensor " << sensor->getName() << " timing requirements not met" << std::endl;

            // Get timing margins to understand the violation
            auto margins = sensor_timing_validator.getTimingMargins(sensor->getName());
            for (const auto& [requirement, margin] : margins) {
                if (margin < 0) {
                    std::cerr << "  - " << requirement << " margin: " << margin << "%" << std::endl;
                }
            }
        }
    }

    for (const auto& sensor : inertial_sensors_) {
        if (!sensor_timing_validator.isSensorCompliant(sensor->getName())) {
            std::cerr << "CRITICAL: Sensor " << sensor->getName() << " timing requirements not met" << std::endl;
        }
    }

    // Check overall system timing compliance
    if (!sensor_timing_validator.isSystemCompliant()) {
        std::cerr << "CRITICAL: Overall sensor timing system not compliant" << std::endl;
        sensor_fault_status_ |= FAULT_UPDATE_RATE | FAULT_PIPELINE_LATENCY;
    }

    // Validate fault detection timing
    if (!sensor_timing_validator.validateFaultDetectionTiming(0.0)) {  // Will be updated below
        sensor_fault_status_ |= FAULT_FAULT_DETECTION_TIME;
    }

    const double reasonableness_dt = previous_for_validation.timestamp != TimePoint{} &&
        new_sensor_data.timestamp > previous_for_validation.timestamp
        ? std::chrono::duration<double>(
              new_sensor_data.timestamp - previous_for_validation.timestamp).count()
        : 0.0;
    const auto reasonableness_decision = reasonableness_bounds_->evaluateSensorData(
        new_sensor_data, previous_for_validation, reasonableness_dt, new_sensor_data);
    const bool complete = validateSensorData(new_sensor_data);
    bool dataValid = raw_sensor_data_valid && complete &&
        !new_sensor_data.fusion_metadata.unresolved_disagreement &&
        reasonableness_decision.accepted &&
        validateCandidateCrossSensorData(new_sensor_data);
    auto validation_end = std::chrono::steady_clock::now();
    current_measurement.pipeline_end = validation_end;
    
    auto validation_time = validation_end - validation_start;
    double validationTimeMs = std::chrono::duration<double, std::milli>(validation_time).count();
    current_measurement.validation_latency_ms = validationTimeMs;
    
    // Validate fault detection timing per DO-178C Section 3.1 (≤ 200ms)
    VALIDATE_SENSOR_FAULT_DETECTION("SensorInterface", validationTimeMs);
    
    if (validationTimeMs > 200.0) {
        std::cerr << "WARNING: Sensor fault detection timing violation: " << validationTimeMs 
                  << "ms exceeds 200ms requirement (Section 3.1)" << std::endl;
    }
    
    timingValidator.recordPhase("validation_complete");
    timingValidator.recordMetric("validation_time_ms", validationTimeMs);
    
    for (const auto& [parameter, check] : reasonableness_decision.checks) {
        if (!check.overall_reasonable) {
            std::cerr << "Sensor reasonableness check failed for " << parameter
                      << ". " << check.failure_reason << std::endl;
        }
    }
    if (dataValid) {
        // Perform additional validation with new components
        
        // 1. Reference accuracy validation
        const bool accuracy_compliant = active_reference_data
            ? validateSensorAccuracy(new_sensor_data, &*active_reference_data)
            : validateSensorAccuracy(new_sensor_data, nullptr);
        if (active_reference_data && !accuracy_compliant) {
            std::cerr << "Sensor accuracy validation failed" << std::endl;
            dataValid = false;
        }
        
        // 3. Hardware fault detection
        for (const auto& sensor : air_data_sensors_) {
            auto hw_status = hardware_fault_detector_->detectHardwareFaults(sensor->getName());
            if (hw_status.fault_detected && hw_status.severity >= SensorHardwareFaultDetection::FaultSeverity::MAJOR) {
                std::cerr << "Hardware fault detected in " << sensor->getName() 
                          << ": " << hw_status.fault_description << std::endl;
                dataValid = false;
            }
        }
        
        for (const auto& sensor : inertial_sensors_) {
            auto hw_status = hardware_fault_detector_->detectHardwareFaults(sensor->getName());
            if (hw_status.fault_detected && hw_status.severity >= SensorHardwareFaultDetection::FaultSeverity::MAJOR) {
                std::cerr << "Hardware fault detected in " << sensor->getName() 
                          << ": " << hw_status.fault_description << std::endl;
                dataValid = false;
            }
        }
        
    }

    const auto completed = std::chrono::steady_clock::now();
    const auto acquired = complete_measurement_time.value_or(update_start_time);
    current_measurement.sensor_read_start = acquired;
    current_measurement.pipeline_end = completed;
    current_measurement.validation_latency_ms =
        std::chrono::duration<double, std::milli>(completed - validation_start).count();
    const double totalLatencyMs =
        std::chrono::duration<double, std::milli>(completed - acquired).count();
    current_measurement.total_latency_ms = totalLatencyMs;
    current_measurement.meets_requirement = totalLatencyMs < MAX_PIPELINE_LATENCY_MS;
    const bool latency_compliant = verifyPipelineLatency(current_measurement) &&
        complete_measurement_timestamps_valid && complete_measurement_time.has_value();
    VALIDATE_SENSOR_LATENCY("SensorInterface", totalLatencyMs);
    timingValidator.recordMetric("total_latency_ms", totalLatencyMs);

    double current_rate_hz;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!dataValid) sensor_fault_status_ |= FAULT_DATA_QUALITY;
        if (!latency_compliant) sensor_fault_status_ |= FAULT_PIPELINE_LATENCY;
        const bool accepted = dataValid && latency_compliant;
        if (accepted) {
            last_accepted_direct_data_ = new_sensor_data;
            current_sensor_data_ = new_sensor_data;
        } else if (!complete || new_sensor_data.fusion_metadata.unresolved_disagreement) {
            current_sensor_data_ = new_sensor_data;
            current_sensor_data_.fusion_metadata.valid = false;
        }
        current_rate_hz = updatePerformanceMetricsLocked(
            totalLatencyMs, current_measurement.validation_latency_ms,
            accepted ? acquired : TimePoint{});
    }
    timingValidator.recordMetric("update_period_ms", current_rate_hz > 0.0 ? 1000.0 / current_rate_hz : 0.0);
    timingValidator.recordMetric("update_rate_hz", current_rate_hz);
    if (!dataValid) return StatusCode::ERROR_SENSOR_FAILURE;
    if (!latency_compliant) return StatusCode::ERROR_TIMING_VIOLATION;
    runCrossSensorValidation(new_sensor_data);
    return StatusCode::OK;
}

SensorData SensorInterface::normalizeExternalSensorData(const SensorData& sensor_data) const {
    SensorData normalized = sensor_data;
    const auto now = std::chrono::steady_clock::now();

    if (normalized.timestamp == TimePoint()) {
        normalized.timestamp = now;
    }
    normalized.state.timestamp = normalized.timestamp;

    if (normalized.airspeed_valid) {
        normalized.airspeed_knots = normalized.state.airspeed;
    }
    if (normalized.altitude_valid) {
        normalized.altitude_ft = normalized.state.altitude;
    }
    if (normalized.attitude_valid) {
        normalized.attitude = normalized.state.attitude;
        if (normalized.state.heading == 0.0 &&
            normalized.state.attitude.yaw != 0.0) {
            normalized.state.heading = normalized.state.attitude.yaw;
        }
        normalized.state.bank_angle = normalized.state.attitude.roll;
    }
    if (normalized.aoa_valid) {
        normalized.aoa_deg = normalized.state.angle_of_attack;
    }
    if (normalized.gps_valid) {
        normalized.gps_latitude_deg = normalized.state.position.latitude;
        normalized.gps_longitude_deg = normalized.state.position.longitude;
    }

    prepareSensorFusionMetadata(normalized, "EXTERNAL_SENSOR_DATA");

    return normalized;
}

StatusCode SensorInterface::processExternalSensorData(
    const SensorData& sensor_data,
    const SensorData* reference_data,
    SensorValidationManager::AirspeedEncoding encoding,
    std::optional<TimePoint> airspeed_timestamp,
    InputValidationResult* result) {
    const auto update_start_time = std::chrono::steady_clock::now();
    if (!isSensorSampleFresh(sensor_data.timestamp, update_start_time, MAX_BUS_SOURCE_AGE) ||
        sensor_data.state.oldest_contributing_sample > sensor_data.timestamp) {
        return StatusCode::ERROR_TIMING_VIOLATION;
    }
    SensorData normalized_data = normalizeExternalSensorData(sensor_data);
    const bool unresolved_sensor_disagreement =
        normalized_data.fusion_metadata.unresolved_disagreement;
    std::optional<SensorData> configured_reference;
    SensorData previous_data;
    bool fallback_enabled;
    bool validation_enabled;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        previous_data = last_accepted_external_data_;
        fallback_enabled = fallback_management_enabled_ &&
                           !unresolved_sensor_disagreement;
        validation_enabled = validation_manager_enabled_;
        if (!reference_data && accuracy_reference_data_) {
            configured_reference = accuracy_reference_data_;
            reference_data = &*configured_reference;
        }
    }

    const auto validation_start = std::chrono::steady_clock::now();
    const auto fresh_reading = [&](const SensorData& data) {
        const auto oldest = data.state.oldest_contributing_sample;
        return freshBusSample(data.timestamp, update_start_time) &&
            (oldest == TimePoint{} || freshBusSample(oldest, update_start_time));
    };
    bool expired_fallback = false;
    const auto recent_previous = [&](bool valid) {
        if (!valid) return false;
        if (fresh_reading(previous_data)) return true;
        expired_fallback = true;
        return false;
    };

    const auto make_airspeed_data = [](const SensorData& source) {
        SensorData field = source;
        field.altitude_valid = false;
        field.attitude_valid = false;
        field.aoa_valid = false;
        field.sideslip_valid = false;
        field.rates_valid = false;
        field.gps_valid = false;
        return field;
    };
    const auto make_altitude_data = [](const SensorData& source) {
        SensorData field = source;
        field.airspeed_valid = false;
        field.attitude_valid = false;
        field.aoa_valid = false;
        field.sideslip_valid = false;
        field.rates_valid = false;
        field.gps_valid = false;
        return field;
    };
    const auto make_attitude_data = [](const SensorData& source) {
        SensorData field = source;
        field.airspeed_valid = false;
        field.altitude_valid = false;
        field.aoa_valid = false;
        field.sideslip_valid = false;
        field.rates_valid = false;
        field.gps_valid = false;
        return field;
    };
    const auto make_aoa_data = [](const SensorData& source) {
        SensorData field = source;
        field.airspeed_valid = false;
        field.altitude_valid = false;
        field.attitude_valid = false;
        field.sideslip_valid = false;
        field.rates_valid = false;
        field.gps_valid = false;
        return field;
    };
    const auto make_rates_data = [](const SensorData& source) {
        SensorData field = source;
        field.airspeed_valid = false;
        field.altitude_valid = false;
        field.attitude_valid = false;
        field.aoa_valid = false;
        field.sideslip_valid = false;
        field.gps_valid = false;
        return field;
    };

    const auto validate_external_field = [&](const std::string& sensor_id,
                                             const std::string& sensor_type,
                                             const SensorData& field_data) {
        if (!validation_enabled || !validation_manager_) {
            return true;
        }

        const auto result = validation_manager_->validateSensorData(
            sensor_id,
            sensor_type,
            field_data,
            field_data.timestamp,
            normalized_data.fault_occurrence_time,
            encoding,
            &normalized_data);
        return result.is_valid;
    };

    SensorData airspeed_primary = make_airspeed_data(normalized_data);
    if (airspeed_timestamp) {
        airspeed_primary.timestamp = *airspeed_timestamp;
        airspeed_primary.state.timestamp = *airspeed_timestamp;
        airspeed_primary.fusion_metadata.fusion_time = *airspeed_timestamp;
        airspeed_primary.airspeed_valid = airspeed_primary.airspeed_valid &&
            freshBusSample(*airspeed_timestamp, update_start_time) &&
            *airspeed_timestamp <= normalized_data.timestamp;
    }
    SensorData altitude_primary = make_altitude_data(normalized_data);
    SensorData attitude_primary = make_attitude_data(normalized_data);
    SensorData aoa_primary = make_aoa_data(normalized_data);
    SensorData rates_primary = make_rates_data(normalized_data);
    const auto ranges = reasonableness_bounds_->evaluateSensorData(
        normalized_data, normalized_data, 0.0, normalized_data);

    const bool airspeed_validation_valid = airspeed_primary.airspeed_valid &&
        validate_external_field("airspeed_primary", "airspeed", airspeed_primary);
    const bool altitude_validation_valid = normalized_data.altitude_valid &&
        validate_external_field("altitude_primary", "altitude", altitude_primary);
    const bool attitude_validation_valid = normalized_data.attitude_valid &&
        validate_external_field("attitude_primary", "attitude", attitude_primary);
    const bool aoa_validation_valid = normalized_data.aoa_valid &&
        validate_external_field("aoa_primary", "aoa", aoa_primary);
    const bool rates_validation_valid = normalized_data.rates_valid &&
        validate_external_field("rates_primary", "rates", rates_primary);

    airspeed_primary.airspeed_valid = ranges.fieldAccepted("airspeed") && airspeed_validation_valid;
    altitude_primary.altitude_valid = ranges.fieldAccepted("altitude") && altitude_validation_valid;
    attitude_primary.attitude_valid = ranges.attitudeAccepted() && attitude_validation_valid;
    aoa_primary.aoa_valid = ranges.fieldAccepted("angle_of_attack") && aoa_validation_valid;
    rates_primary.rates_valid = ranges.ratesAccepted() && rates_validation_valid;

    SensorData processed_data = normalized_data;
    bool fallback_used = false;

    const auto merge_source_metadata = [&](const SensorData& source) {
        auto& oldest = processed_data.state.oldest_contributing_sample;
        const auto prior = source.state.oldest_contributing_sample;
        const auto acquired = prior == TimePoint{} ? source.timestamp
                                                    : std::min(prior, source.timestamp);
        if (oldest == TimePoint{} || acquired < oldest) oldest = acquired;
        SensorData source_with_metadata = source;
        prepareSensorFusionMetadata(source_with_metadata, "EXTERNAL_SENSOR_DATA");
        mergeSensorFusionMetadata(processed_data.fusion_metadata,
                                  source_with_metadata.fusion_metadata);
        processed_data.signalQuality = std::min(
            clampSensorQuality(processed_data.signalQuality),
            clampSensorQuality(source_with_metadata.signalQuality));
        processed_data.noiseLevel = std::max(
            processed_data.noiseLevel,
            std::max(0.0, source_with_metadata.noiseLevel));
    };

    const auto apply_fallback_metadata = [&](SensorData& source,
                                             const std::string& sensor_type) {
        if (!fallback_manager_) {
            return;
        }

        const auto fallback_status =
            fallback_manager_->getFallbackStatus(sensor_type);
        if (!fallback_status.is_degraded) {
            return;
        }

        const std::string source_id = fallback_status.active_sensor_id.empty()
            ? sensor_type + "_FALLBACK"
            : fallback_status.active_sensor_id;
        const double fallback_quality = clampSensorQuality(
            fallback_status.data_quality_factor);
        prepareSensorFusionMetadata(source, source_id);
        addSensorSourceQuality(source.fusion_metadata,
                               source_id,
                               fallback_quality,
                               true);
        source.fusion_metadata.valid = true;
        source.fusion_metadata.quality_factor = std::min(
            clampSensorQuality(source.fusion_metadata.quality_factor),
            fallback_quality);
        source.fusion_metadata.confidence = std::min(
            clampSensorQuality(source.fusion_metadata.confidence),
            fallback_quality);
        source.fusion_metadata.degraded = true;
        source.signalQuality = std::min(
            clampSensorQuality(source.signalQuality), fallback_quality);
    };

    const auto copy_airspeed = [&](const SensorData& source) {
        processed_data.state.airspeed = source.state.airspeed;
        processed_data.airspeed_knots = source.state.airspeed;
        processed_data.airspeed_valid = source.airspeed_valid;
        merge_source_metadata(source);
    };
    const auto copy_altitude = [&](const SensorData& source) {
        processed_data.state.altitude = source.state.altitude;
        processed_data.altitude_ft = source.state.altitude;
        processed_data.altitude_valid = source.altitude_valid;
        merge_source_metadata(source);
    };
    const auto copy_attitude = [&](const SensorData& source) {
        processed_data.state.attitude = source.state.attitude;
        processed_data.attitude = source.state.attitude;
        processed_data.state.heading = source.state.heading;
        processed_data.state.bank_angle = source.state.bank_angle;
        processed_data.attitude_valid = source.attitude_valid;
        merge_source_metadata(source);
    };
    const auto copy_aoa = [&](const SensorData& source) {
        processed_data.state.angle_of_attack = source.state.angle_of_attack;
        processed_data.aoa_deg = source.state.angle_of_attack;
        processed_data.aoa_valid = source.aoa_valid;
        merge_source_metadata(source);
    };
    const auto copy_rates = [&](const SensorData& source) {
        processed_data.state.pitch_rate = source.state.pitch_rate;
        processed_data.state.roll_rate = source.state.roll_rate;
        processed_data.state.yaw_rate = source.state.yaw_rate;
        processed_data.state.nx = source.state.nx;
        processed_data.state.ny = source.state.ny;
        processed_data.state.nz = source.state.nz;
        processed_data.rates_valid = source.rates_valid;
        merge_source_metadata(source);
    };

    if (fallback_enabled && fallback_manager_) {
        SensorData airspeed_output = airspeed_primary;
        if (fallback_manager_->processSensorData(
                "airspeed", airspeed_primary, {}, airspeed_output) != StatusCode::OK) {
            return StatusCode::ERROR_SENSOR_FAILURE;
        }
        apply_fallback_metadata(airspeed_output, "airspeed");
        if (airspeed_output.airspeed_valid && fresh_reading(airspeed_output)) {
            fallback_used = fallback_used || !airspeed_primary.airspeed_valid ||
                airspeed_output.state.airspeed != airspeed_primary.state.airspeed;
            copy_airspeed(airspeed_output);
        } else if (recent_previous(previous_data.airspeed_valid)) {
            fallback_used = true;
            copy_airspeed(previous_data);
        } else {
            processed_data.airspeed_valid = false;
        }
    } else if (airspeed_primary.airspeed_valid) {
        copy_airspeed(airspeed_primary);
    } else {
        processed_data.airspeed_valid = false;
    }

    if (fallback_enabled && fallback_manager_) {
        SensorData altitude_output = altitude_primary;
        if (fallback_manager_->processSensorData(
                "altitude", altitude_primary, {}, altitude_output) != StatusCode::OK) {
            return StatusCode::ERROR_SENSOR_FAILURE;
        }
        apply_fallback_metadata(altitude_output, "altitude");
        if (altitude_output.altitude_valid && fresh_reading(altitude_output)) {
            fallback_used = fallback_used || !altitude_primary.altitude_valid ||
                altitude_output.state.altitude != altitude_primary.state.altitude;
            copy_altitude(altitude_output);
        } else if (recent_previous(previous_data.altitude_valid)) {
            fallback_used = true;
            copy_altitude(previous_data);
        } else {
            processed_data.altitude_valid = false;
        }
    } else if (altitude_primary.altitude_valid) {
        copy_altitude(altitude_primary);
    } else {
        processed_data.altitude_valid = false;
    }

    if (attitude_primary.attitude_valid) {
        copy_attitude(attitude_primary);
    } else if (fallback_enabled && recent_previous(previous_data.attitude_valid)) {
        fallback_used = true;
        copy_attitude(previous_data);
    } else {
        processed_data.attitude_valid = false;
    }

    if (aoa_primary.aoa_valid) {
        copy_aoa(aoa_primary);
    } else if (fallback_enabled &&
               !normalized_data.state.sensor_status.all_aoa_invalid &&
               recent_previous(previous_data.aoa_valid)) {
        fallback_used = true;
        copy_aoa(previous_data);
    } else {
        processed_data.aoa_valid = false;
    }

    if (rates_primary.rates_valid) {
        copy_rates(rates_primary);
    } else if (fallback_enabled && recent_previous(previous_data.rates_valid)) {
        fallback_used = true;
        copy_rates(previous_data);
    } else {
        processed_data.rates_valid = false;
    }

    if (normalized_data.sideslip_valid && !ranges.fieldAccepted("sideslip")) {
        if (fallback_enabled && recent_previous(previous_data.sideslip_valid)) {
            processed_data.state.sideslip_angle = previous_data.state.sideslip_angle;
            processed_data.sideslip_valid = true;
            merge_source_metadata(previous_data);
            fallback_used = true;
        } else {
            processed_data.sideslip_valid = false;
        }
    }

    if (normalized_data.gps_valid && !ranges.positionAccepted()) {
        if (fallback_enabled && recent_previous(previous_data.gps_valid)) {
            processed_data.gps_latitude_deg = previous_data.gps_latitude_deg;
            processed_data.gps_longitude_deg = previous_data.gps_longitude_deg;
            processed_data.state.position = previous_data.state.position;
            processed_data.gps_valid = true;
            merge_source_metadata(previous_data);
            fallback_used = true;
        } else {
            processed_data.gps_valid = false;
        }
    }

    processed_data.timestamp = normalized_data.timestamp;
    processed_data.state.timestamp = normalized_data.timestamp;
    if (fallback_used) {
        processed_data.signalQuality = std::min(processed_data.signalQuality, 0.5);
        processed_data.fusion_metadata.quality_factor = std::min(
            clampSensorQuality(processed_data.fusion_metadata.quality_factor), 0.5);
        processed_data.fusion_metadata.confidence = std::min(
            clampSensorQuality(processed_data.fusion_metadata.confidence), 0.5);
        processed_data.fusion_metadata.degraded = true;
        processed_data.state.sensor_degradation =
            std::max(processed_data.state.sensor_degradation, 0.5);
    }

    processed_data.fusion_metadata.fusion_time = processed_data.timestamp;
    prepareSensorFusionMetadata(processed_data, "EXTERNAL_SENSOR_DATA");

    const auto validate_external_data = [&](const SensorData& data) {
        return data.airspeed_valid || data.altitude_valid || data.attitude_valid ||
               data.aoa_valid || data.rates_valid || data.sideslip_valid ||
               data.gps_valid;
    };

    const bool provided_fields_recovered =
        (!normalized_data.airspeed_valid || processed_data.airspeed_valid) &&
        (!normalized_data.altitude_valid || processed_data.altitude_valid) &&
        (!normalized_data.attitude_valid || processed_data.attitude_valid) &&
        (!normalized_data.aoa_valid || processed_data.aoa_valid) &&
        (!normalized_data.rates_valid || processed_data.rates_valid) &&
        (!normalized_data.sideslip_valid || processed_data.sideslip_valid) &&
        (!normalized_data.gps_valid || processed_data.gps_valid);
    const bool reference_accuracy_valid = validateSensorAccuracy(processed_data, reference_data);
    const double reasonableness_dt = previous_data.timestamp != TimePoint{} &&
        processed_data.timestamp > previous_data.timestamp
        ? std::chrono::duration<double>(
              processed_data.timestamp - previous_data.timestamp).count()
        : 0.0;
    const auto reasonableness_decision = reasonableness_bounds_->evaluateSensorData(
        processed_data, previous_data, reasonableness_dt, normalized_data);
    const bool data_valid = provided_fields_recovered &&
        reasonableness_decision.accepted &&
        validateCandidateCrossSensorData(processed_data) &&
        validate_external_data(processed_data) &&
        (!reference_data || reference_accuracy_valid);

    const auto validation_end = std::chrono::steady_clock::now();
    const auto oldest = processed_data.state.oldest_contributing_sample;
    bool current_airspeed = airspeed_primary.airspeed_valid &&
        processed_data.airspeed_valid &&
        processed_data.state.airspeed == airspeed_primary.state.airspeed &&
        freshRateMeasurement(airspeed_primary.timestamp, validation_end);
    const bool complete_primary_measurement =
        current_airspeed && altitude_primary.altitude_valid &&
        attitude_primary.attitude_valid && aoa_primary.aoa_valid &&
        rates_primary.rates_valid && !fallback_used;
    bool current_inputs = complete_primary_measurement &&
        oldest <= sensor_data.timestamp && freshRateMeasurement(oldest, validation_end);
    // A partial delivery can still carry fresh airspeed for stall protection.
    const bool airspeed_only = !current_inputs && current_airspeed &&
        (airspeed_timestamp.has_value() || !complete_primary_measurement);
    const auto acquired = airspeed_only ? airspeed_primary.timestamp : oldest;
    const auto pipeline_start = acquired != TimePoint{} && acquired <= update_start_time
        ? acquired : update_start_time;
    const double validation_latency_ms =
        std::chrono::duration<double, std::milli>(validation_end - validation_start).count();
    const double total_latency_ms =
        std::chrono::duration<double, std::milli>(validation_end - pipeline_start).count();

    PipelineLatencyMonitor::LatencyMeasurement measurement{};
    measurement.sensor_read_start = pipeline_start;
    measurement.fusion_start = validation_start;
    measurement.validation_start = validation_start;
    measurement.pipeline_end = validation_end;
    measurement.sensor_read_latency_ms =
        std::chrono::duration<double, std::milli>(update_start_time - pipeline_start).count();
    measurement.fusion_latency_ms =
        std::chrono::duration<double, std::milli>(validation_start - update_start_time).count();
    measurement.validation_latency_ms = validation_latency_ms;
    measurement.total_latency_ms = total_latency_ms;
    measurement.meets_requirement = total_latency_ms < MAX_PIPELINE_LATENCY_MS;

    const bool latency_compliant = verifyPipelineLatency(measurement);

    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!data_valid) sensor_fault_status_ |= FAULT_DATA_QUALITY;
        if (!latency_compliant || expired_fallback) sensor_fault_status_ |= FAULT_PIPELINE_LATENCY;
        if (encoding == SensorValidationManager::AirspeedEncoding::ARINC429 &&
            latency_compliant) {
            applyMeasurementFreshnessLocked(processed_data, validation_end);
            current_airspeed = current_airspeed && processed_data.airspeed_valid;
        }
        if (data_valid && latency_compliant) {
            current_inputs = current_inputs && current_airspeed &&
                processed_data.altitude_valid && processed_data.attitude_valid &&
                processed_data.rates_valid && processed_data.aoa_valid;
            if (!fallback_used && !unresolved_sensor_disagreement) {
                last_accepted_external_data_ = processed_data;
            }
            current_sensor_data_ = processed_data;
        }
        updatePerformanceMetricsLocked(total_latency_ms, validation_latency_ms,
            data_valid && latency_compliant && current_inputs ? oldest : TimePoint{});
    }

    if (!data_valid && result && encoding == SensorValidationManager::AirspeedEncoding::ARINC429 &&
        latency_compliant && (!reference_data || reference_accuracy_valid) &&
        current_airspeed && reasonableness_decision.fieldAccepted("airspeed")) {
        // The FCC may use this validated speed for warnings without accepting control data.
        result->current_airspeed_accepted = true;
        result->data = make_airspeed_data(processed_data);
    }
    if (!provided_fields_recovered && expired_fallback) {
        return StatusCode::ERROR_TIMING_VIOLATION;
    }
    if (!data_valid) {
        return StatusCode::ERROR_SENSOR_FAILURE;
    }
    if (!latency_compliant) {
        return StatusCode::ERROR_TIMING_VIOLATION;
    }

    runCrossSensorValidation(processed_data);
    if (result) {
        // A substituted reading may keep the interface available, but does
        // not validate the original measurement for another consumer.
        result->current_airspeed_accepted = current_airspeed;
        result->current_control_inputs_accepted = current_inputs;
        result->data = std::move(processed_data);
    }
    return StatusCode::OK;
}

StatusCode SensorInterface::update(const SensorData& sensor_data,
                                   InputValidationResult* result) {
    if (result) *result = {};
    return processExternalSensorData(sensor_data, nullptr,
        SensorValidationManager::AirspeedEncoding::DIRECT, std::nullopt, result);
}

StatusCode SensorInterface::update(const SensorData& sensor_data,
                                   const SensorData& reference_data) {
    return processExternalSensorData(sensor_data, &reference_data);
}

StatusCode SensorInterface::setAccuracyReferenceData(
    const SensorData& reference_data,
    const std::string& reference_source_id) {
    const auto& metadata = reference_data.fusion_metadata;
    if (!sensorDataHasValidFields(reference_data) || reference_data.timestamp == TimePoint{} ||
        (metadata.source_id.empty() && reference_source_id.empty()) ||
        (!metadata.source_id.empty() && !reference_source_id.empty() &&
         metadata.source_id != reference_source_id)) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    SensorData reference = reference_data;
    if (metadata.source_id.empty()) {
        reference.fusion_metadata.source_id = reference_source_id;
        prepareSensorFusionMetadata(reference, reference_source_id);
    }
    std::lock_guard<std::mutex> lock(mutex_);
    accuracy_reference_data_ = std::move(reference);
    resetReferenceMetricsLocked();
    return StatusCode::OK;
}

void SensorInterface::clearAccuracyReferenceData() {
    std::lock_guard<std::mutex> lock(mutex_);
    accuracy_reference_data_.reset();
    resetReferenceMetricsLocked();
}

void SensorInterface::resetReferenceMetricsLocked() {
    performance_metrics_.reference_accuracy_measurement_available = false;
    performance_metrics_.reference_accuracy_compliance = false;
    performance_metrics_.accuracy_reference_status =
        SensorAccuracyValidation::ReferenceStatus::UNAVAILABLE;
    performance_metrics_.airspeed_accuracy_measurement_available = false;
    performance_metrics_.airspeed_accuracy_compliance = false;
    performance_metrics_.accuracy_measurement_available = false;
    performance_metrics_.accuracy_compliance = false;
    performance_metrics_.airspeed_accuracy_measurement_timestamp = TimePoint{};
    performance_metrics_.validated_airspeed_knots.reset();
    performance_metrics_.accuracy_reference_source_id.clear();
}

bool SensorInterface::hasAccuracyReferenceData() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return accuracy_reference_data_.has_value();
}

bool SensorInterface::sourceSampleCoversType(
    const SensorData& sensor_data, SensorSourceType type) {
    static const SensorReasonablenessBounds bounds;
    SensorData field;
    field.timestamp = sensor_data.timestamp;
    switch (type) {
        case SensorSourceType::AIR_DATA:
            field.airspeed_valid = sensor_data.airspeed_valid;
            field.altitude_valid = sensor_data.altitude_valid;
            field.state.airspeed = field.airspeed_knots = sensor_data.state.airspeed;
            field.state.altitude = field.altitude_ft = sensor_data.state.altitude;
            {
                const auto decision = bounds.evaluateSensorData(
                    field, field, 0.0, sensor_data);
                return decision.fieldAccepted("airspeed") &&
                       decision.fieldAccepted("altitude");
            }
        case SensorSourceType::INERTIAL:
            field.attitude_valid = sensor_data.attitude_valid;
            field.rates_valid = sensor_data.rates_valid;
            field.attitude = field.state.attitude = sensor_data.state.attitude;
            field.state.pitch_rate = sensor_data.state.pitch_rate;
            field.state.roll_rate = sensor_data.state.roll_rate;
            field.state.yaw_rate = sensor_data.state.yaw_rate;
            field.state.nx = sensor_data.state.nx;
            field.state.ny = sensor_data.state.ny;
            field.state.nz = sensor_data.state.nz;
            {
                const auto decision = bounds.evaluateSensorData(
                    field, field, 0.0, sensor_data);
                return decision.attitudeAccepted() && decision.ratesAccepted();
            }
        case SensorSourceType::ANGLE_OF_ATTACK:
            field.aoa_valid = sensor_data.aoa_valid;
            field.aoa_deg = field.state.angle_of_attack =
                sensor_data.state.angle_of_attack;
            return bounds.evaluateSensorData(field, field, 0.0, sensor_data)
                .fieldAccepted("angle_of_attack");
        case SensorSourceType::POSITION:
            field.gps_valid = sensor_data.gps_valid;
            field.gps_latitude_deg = sensor_data.gps_latitude_deg;
            field.gps_longitude_deg = sensor_data.gps_longitude_deg;
            {
                const auto decision = bounds.evaluateSensorData(
                    field, field, 0.0, sensor_data);
                return decision.positionAccepted();
            }
    }

    return false;
}

StatusCode SensorInterface::updateFromRedundantSources(
    const std::vector<RedundantSourceSample>& source_samples,
    const SensorData& fused_sensor_data,
    std::optional<TimePoint> airspeed_timestamp,
    InputValidationResult* result) {
    if (result) *result = {};
    const auto now = std::chrono::steady_clock::now();
    std::vector<std::string> sample_interfaces;
    std::vector<std::string> valid_source_ids;
    SensorData runtime_data = fused_sensor_data;

    {
        std::lock_guard<std::mutex> lock(mutex_);

        for (const auto& sample : source_samples) {
            if (sample.interface_name.empty() ||
                std::find(sample_interfaces.begin(), sample_interfaces.end(),
                          sample.interface_name) != sample_interfaces.end()) {
                return StatusCode::ERROR_INVALID_PARAMETER;
            }

            const auto registration = std::find_if(
                source_registrations_.begin(), source_registrations_.end(),
                [&sample](const SensorSourceRegistration& value) {
                    return value.kind == SensorSourceKind::BUS &&
                           value.interface_name == sample.interface_name;
                });
            if (registration == source_registrations_.end()) {
                return StatusCode::ERROR_INVALID_SOURCE;
            }
            sample_interfaces.push_back(sample.interface_name);
        }

        auto& aoa_status = runtime_data.state.sensor_status;
        const auto aoa_channels = aoa_status.physicalAoAChannels();
        size_t aoa_slot_count = 0;

        for (const auto& registration : source_registrations_) {
            if (registration.kind != SensorSourceKind::BUS ||
                !registration.critical) {
                continue;
            }

            const bool is_aoa_source =
                registration.type == SensorSourceType::ANGLE_OF_ATTACK;

            auto runtime_status = source_runtime_status_.find(
                registration.source_id);
            if (runtime_status == source_runtime_status_.end()) {
                SensorSourceRuntimeStatus initial_status;
                initial_status.source_id = registration.source_id;
                initial_status.interface_name = registration.interface_name;
                initial_status.physical_sensor_id = registration.physical_sensor_id;
                initial_status.type = registration.type;
                initial_status.configured = true;
                runtime_status = source_runtime_status_.emplace(
                    registration.source_id, std::move(initial_status)).first;
            }

            auto sample = std::find_if(
                source_samples.begin(), source_samples.end(),
                [&registration](const RedundantSourceSample& value) {
                    return value.interface_name == registration.interface_name;
                });

            bool valid = false;
            bool fresh = false;
            bool new_measurement = false;
            TimePoint sample_timestamp{};
            if (sample != source_samples.end()) {
                runtime_status->second.freshness_timeout =
                    sample->freshness_timeout;
                sample_timestamp = registration.type == SensorSourceType::AIR_DATA
                    ? sample->air_data_timestamp.value_or(sample->sensor_data.timestamp)
                    : registration.type == SensorSourceType::ANGLE_OF_ATTACK
                        ? sample->aoa_timestamp.value_or(sample->sensor_data.timestamp)
                        : registration.type == SensorSourceType::INERTIAL
                            ? sample->inertial_timestamp.value_or(sample->sensor_data.timestamp)
                            : sample->position_timestamp.value_or(sample->sensor_data.timestamp);
                fresh = freshBusSample(sample_timestamp, now,
                                       sample->freshness_timeout) &&
                        sample_timestamp <= sample->sensor_data.timestamp &&
                        sample_timestamp >= runtime_status->second.last_update;
                valid = fresh && sourceSampleCoversType(
                    sample->sensor_data, registration.type);
                if (fresh && sample_timestamp > runtime_status->second.last_update) {
                    new_measurement = true;
                    runtime_status->second.last_update = sample_timestamp;
                }
            }

            if (registration.type == SensorSourceType::AIR_DATA) {
                auto& status = runtime_status->second;
                const TimePoint airspeed_timestamp = sample == source_samples.end()
                    ? TimePoint{}
                    : sample->airspeed_timestamp.value_or(sample_timestamp);
                status.airspeed_fresh = sample != source_samples.end() &&
                    freshBusSample(airspeed_timestamp, now, status.freshness_timeout) &&
                    airspeed_timestamp <= sample->sensor_data.timestamp &&
                    airspeed_timestamp >= status.airspeed_last_update;
                status.airspeed_valid = status.airspeed_fresh &&
                    (valid || sourceSampleCoversAirspeed(sample->sensor_data));
                if (status.airspeed_fresh) status.airspeed_last_update = airspeed_timestamp;
            }

            if (is_aoa_source) {
                const bool reading_available =
                    sample != source_samples.end() && fresh &&
                    sample->sensor_data.aoa_valid &&
                    std::isfinite(sample->sensor_data.state.angle_of_attack);
                const double quality = reading_available
                    ? clampSensorQuality(sample->sensor_data.signalQuality)
                    : 0.0;
                const bool aoa_rejected = sample != source_samples.end() &&
                                          sample->aoa_rejected;
                valid = valid && quality > 0.0 && !aoa_rejected;
                if (aoa_slot_count == 0) {
                    for (const auto& channel : aoa_channels) channel.clear();
                }
                if (aoa_slot_count < aoa_channels.size()) {
                    const auto& channel = aoa_channels[aoa_slot_count];
                    channel.sensor_id = registration.physical_sensor_id;
                    channel.timestamp = sample_timestamp;
                    channel.reading_available = reading_available;
                    channel.valid = valid;
                    channel.quality = quality;
                    if (reading_available) {
                        channel.value = sample->sensor_data.state.angle_of_attack;
                    }
                }
                ++aoa_slot_count;
            }

            runtime_status->second.configured = true;
            runtime_status->second.valid = valid;
            runtime_status->second.fresh = fresh;
            if (valid) {
                if (new_measurement) {
                    ++runtime_status->second.accepted_updates;
                }
                valid_source_ids.push_back(registration.source_id);
                // The adapter carries the exact acquisition times of accepted fields.
                // For callers without that detail, retain the earliest valid bus input.
                if (fused_sensor_data.state.oldest_contributing_sample == TimePoint{} &&
                    registration.type != SensorSourceType::POSITION) {
                    auto& oldest = runtime_data.state.oldest_contributing_sample;
                    if (oldest == TimePoint{} || sample_timestamp < oldest) oldest = sample_timestamp;
                }
            } else {
                ++runtime_status->second.rejected_updates;
                if (result && registration.type != SensorSourceType::POSITION) {
                    result->rejected_control_interfaces.push_back(registration.interface_name);
                }
            }
        }

        if (aoa_slot_count != 0) {
            aoa_status.aoa_degraded =
                aoa_slot_count > aoa_channels.size() || aoa_status.countValidPhysicalAoASensors() < 2;
            aoa_status.updateAggregateStatus();
            if (aoa_status.all_aoa_invalid) {
                runtime_data.aoa_valid = false;
            }
        }

        runtime_bus_sensor_redundancy_compliant_ = hasFreshBusRedundancy(now);

        if (runtime_bus_sensor_redundancy_compliant_) {
            sensor_fault_status_ &= ~FAULT_REDUNDANCY_LOSS;
        } else {
            sensor_fault_status_ |= FAULT_REDUNDANCY_LOSS;
        }
    }

    const bool has_fused_data = fused_sensor_data.airspeed_valid ||
                                 fused_sensor_data.altitude_valid ||
                                 fused_sensor_data.attitude_valid ||
                                 fused_sensor_data.aoa_valid ||
                                 fused_sensor_data.rates_valid ||
                                 fused_sensor_data.gps_valid;
    if (!has_fused_data) {
        return StatusCode::ERROR_INSUFFICIENT_REDUNDANCY;
    }

    bool runtime_redundancy_compliant = false;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        runtime_redundancy_compliant = runtime_bus_sensor_redundancy_compliant_;
    }

    runtime_data.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE;
    runtime_data.state.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE;
    runtime_data.fusion_metadata.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE;
    prepareSensorFusionMetadata(runtime_data, "ARINC429_FUSED");
    for (const auto& source_id : valid_source_ids) {
        addSensorSourceQuality(runtime_data.fusion_metadata,
                               source_id,
                               runtime_data.signalQuality,
                               true);
    }
    runtime_data.fusion_metadata.valid =
        runtime_data.fusion_metadata.valid || !valid_source_ids.empty();
    runtime_data.fusion_metadata.fusion_time = runtime_data.timestamp;
    if (!runtime_redundancy_compliant) {
        runtime_data.signalQuality = std::min(runtime_data.signalQuality, 0.75);
        runtime_data.fusion_metadata.quality_factor = std::min(
            clampSensorQuality(runtime_data.fusion_metadata.quality_factor), 0.75);
        runtime_data.fusion_metadata.confidence = std::min(
            clampSensorQuality(runtime_data.fusion_metadata.confidence), 0.75);
        runtime_data.fusion_metadata.degraded = true;
        runtime_data.state.sensor_degradation = std::max(
            runtime_data.state.sensor_degradation, 0.25);
    }

    return processExternalSensorData(runtime_data, nullptr,
        SensorValidationManager::AirspeedEncoding::ARINC429, airspeed_timestamp, result);
}

std::vector<SensorInterface::SensorSourceRuntimeStatus>
SensorInterface::getSensorSourceRuntimeStatus() const {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<SensorSourceRuntimeStatus> result;
    result.reserve(source_runtime_status_.size());
    const auto now = std::chrono::steady_clock::now();
    for (const auto& entry : source_runtime_status_) {
        auto& status = result.emplace_back(entry.second);
        status.fresh = status.fresh && freshBusSample(
            status.last_update, now, status.freshness_timeout);
        status.valid = status.valid && status.fresh;
        status.airspeed_fresh = status.airspeed_fresh && freshBusSample(
            status.airspeed_last_update, now,
            status.freshness_timeout);
        status.airspeed_valid = status.airspeed_valid && status.airspeed_fresh;
    }
    std::sort(result.begin(), result.end(),
              [](const SensorSourceRuntimeStatus& left,
                 const SensorSourceRuntimeStatus& right) {
                  return left.source_id < right.source_id;
              });
    return result;
}

StatusCode SensorInterface::recordBusDiagnosticStatus(
    const std::string& interface_name,
    bool built_in_test_passed,
    bool healthy,
    double built_in_test_duration_ms,
    TimePoint built_in_test_checked_at) {
    if (interface_name.empty() || !std::isfinite(built_in_test_duration_ms) ||
        built_in_test_duration_ms < 0.0 || built_in_test_checked_at == TimePoint{} ||
        built_in_test_checked_at > std::chrono::steady_clock::now()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    const bool registered = std::any_of(
        source_registrations_.begin(), source_registrations_.end(),
        [&](const SensorSourceRegistration& source) {
            return source.kind == SensorSourceKind::BUS &&
                   source.interface_name == interface_name;
        });
    if (!registered) return StatusCode::ERROR_NOT_FOUND;

    SensorBusDiagnosticStatus status;
    status.interface_name = interface_name;
    status.built_in_test_passed = built_in_test_passed;
    status.healthy = healthy;
    status.built_in_test_duration_ms = built_in_test_duration_ms;
    status.built_in_test_checked_at = built_in_test_checked_at;
    status.health_checked_at = std::chrono::steady_clock::now();
    bus_diagnostic_statuses_[interface_name] = std::move(status);
    return StatusCode::OK;
}

std::vector<SensorInterface::SensorBusDiagnosticStatus>
SensorInterface::getBusDiagnosticStatuses() const {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<SensorBusDiagnosticStatus> result;
    result.reserve(bus_diagnostic_statuses_.size());
    for (const auto& entry : bus_diagnostic_statuses_) {
        result.push_back(entry.second);
    }
    std::sort(result.begin(), result.end(),
              [](const SensorBusDiagnosticStatus& left,
                 const SensorBusDiagnosticStatus& right) {
                  return left.interface_name < right.interface_name;
              });
    return result;
}

int SensorInterface::countFreshBusSources(SensorSourceType type, TimePoint now) const {
    return static_cast<int>(std::count_if(
        source_runtime_status_.begin(), source_runtime_status_.end(),
        [&](const auto& entry) {
            const auto& sensor = entry.second;
            return sensor.type == type && sensor.configured && sensor.valid && sensor.fresh &&
                   freshBusSample(sensor.last_update, now,
                                  sensor.freshness_timeout);
        }));
}

int SensorInterface::countFreshBusAirspeedSources(TimePoint now) const {
    return static_cast<int>(std::count_if(
        source_runtime_status_.begin(), source_runtime_status_.end(),
        [&](const auto& entry) {
            const auto& sensor = entry.second;
            return sensor.type == SensorSourceType::AIR_DATA &&
                   sensor.configured && sensor.airspeed_valid &&
                   sensor.airspeed_fresh &&
                   freshBusSample(sensor.airspeed_last_update, now,
                                  sensor.freshness_timeout);
        }));
}

bool SensorInterface::hasFreshBusRedundancy(TimePoint now) const {
    // Registration enforces one source per interface and measurement type.
    // Two interfaces reporting the same physical probe still count as one.
    if (countFreshBusSources(SensorSourceType::AIR_DATA, now) < 2 ||
        countFreshBusSources(SensorSourceType::INERTIAL, now) < 2 ||
        countFreshBusSources(SensorSourceType::POSITION, now) < 2) {
        return false;
    }
    const std::string* first_probe = nullptr;
    for (const auto& entry : source_runtime_status_) {
        const auto& sensor = entry.second;
        if (sensor.type != SensorSourceType::ANGLE_OF_ATTACK || !sensor.configured ||
            !sensor.valid || !sensor.fresh || sensor.physical_sensor_id.empty() ||
            !freshBusSample(sensor.last_update, now,
                            sensor.freshness_timeout)) {
            continue;
        }
        if (first_probe && *first_probe != sensor.physical_sensor_id) return true;
        first_probe = &sensor.physical_sensor_id;
    }
    return false;
}

bool SensorInterface::isRuntimeBusSensorRedundancyCompliant() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return runtime_bus_sensor_redundancy_compliant_ &&
           hasFreshBusRedundancy(std::chrono::steady_clock::now());
}

SensorData SensorInterface::getSensorData() const {
    std::lock_guard<std::mutex> lock(mutex_);
    SensorData data = current_sensor_data_;
    applyMeasurementFreshnessLocked(data, std::chrono::steady_clock::now());
    return data;
}

void SensorInterface::applyMeasurementFreshnessLocked(SensorData& data, TimePoint now) const {
    auto& status = data.state.sensor_status;
    const auto has_bus_registration = [this](SensorSourceType type) {
        return std::any_of(
            source_registrations_.begin(), source_registrations_.end(),
            [type](const SensorSourceRegistration& registration) {
                return registration.critical && registration.kind == SensorSourceKind::BUS &&
                       registration.type == type;
            });
    };

    if (has_bus_registration(SensorSourceType::AIR_DATA)) {
        if (countFreshBusAirspeedSources(now) == 0) {
            data.airspeed_valid = false;
        }
        if (countFreshBusSources(SensorSourceType::AIR_DATA, now) == 0) {
            data.altitude_valid = false;
        }
    }
    if (has_bus_registration(SensorSourceType::INERTIAL) &&
        countFreshBusSources(SensorSourceType::INERTIAL, now) == 0) {
        data.attitude_valid = false;
        data.rates_valid = false;
        data.inertial_velocity_valid = false;
        data.state.track_valid = false;
    }
    if (has_bus_registration(SensorSourceType::POSITION) &&
        countFreshBusSources(SensorSourceType::POSITION, now) == 0) {
        data.gps_valid = false;
        data.gps_horizontal_accuracy_valid = false;
        data.state.position_ecef_valid = false;
    }

    const bool bus_probes = has_bus_registration(SensorSourceType::ANGLE_OF_ATTACK);
    auto channels = status.physicalAoAChannels();
    const bool direct_probes = !air_data_sensors_.empty() && std::any_of(
        channels.begin(), channels.end(),
        [](const auto& channel) { return channel.timestamp != TimePoint{}; });
    if (bus_probes) {
        size_t channel_index = 0;
        for (const auto& registration : source_registrations_) {
            if (registration.kind != SensorSourceKind::BUS ||
                registration.type != SensorSourceType::ANGLE_OF_ATTACK ||
                !registration.critical) {
                continue;
            }
            if (channel_index >= channels.size()) {
                break;
            }
            const auto runtime_status = source_runtime_status_.find(registration.source_id);
            auto& channel = channels[channel_index++];
            const bool same_source_measurement =
                runtime_status != source_runtime_status_.end() &&
                channel.sensor_id == registration.physical_sensor_id &&
                channel.timestamp == runtime_status->second.last_update;
            const bool fresh = same_source_measurement && runtime_status->second.fresh &&
                freshBusSample(channel.timestamp, now,
                               runtime_status->second.freshness_timeout);
            channel.valid = channel.valid && fresh && runtime_status->second.valid;
            if (!fresh) {
                channel.reading_available = false;
                channel.quality = 0.0;
            }
        }
        while (channel_index < channels.size()) channels[channel_index++].clear();
    } else if (direct_probes) {
        for (const auto& channel : channels) {
            if (!freshBusSample(channel.timestamp, now)) {
                channel.valid = false;
                channel.reading_available = false;
                channel.quality = 0.0;
            }
        }
    }
    if (bus_probes || direct_probes) {
        status.aoa_degraded = status.aoa_degraded || status.countValidPhysicalAoASensors() < 2;
    }
    if (!data.airspeed_valid) {
        status.airspeed_primary_valid = false;
        status.airspeed_secondary_valid = false;
        status.airspeed_standby_valid = false;
        status.airspeed_degraded = true;
    }
    const TimePoint last_status_update = status.last_update;
    status.updateAggregateStatus();
    status.last_update = last_status_update;
    data.aoa_valid = data.aoa_valid && status.any_aoa_valid;
}

StatusCode SensorInterface::addAirDataSensor(std::unique_ptr<AirDataSensor> sensor) {
    if (!sensor) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    std::lock_guard<std::mutex> lock(mutex_);
    addDirectSourceRegistration(source_registrations_, *sensor,
                                SensorSourceType::AIR_DATA);
    air_data_sensors_.push_back(std::move(sensor));
    return StatusCode::OK;
}

StatusCode SensorInterface::addInertialSensor(std::unique_ptr<InertialSensor> sensor) {
    if (!sensor) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    std::lock_guard<std::mutex> lock(mutex_);
    addDirectSourceRegistration(source_registrations_, *sensor,
                                SensorSourceType::INERTIAL);
    inertial_sensors_.push_back(std::move(sensor));
    return StatusCode::OK;
}

StatusCode SensorInterface::addWeatherRadarSensor(std::unique_ptr<WeatherRadarSensor> sensor) {
    if (!sensor) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    std::lock_guard<std::mutex> lock(mutex_);
    addDirectSourceRegistration(source_registrations_, *sensor,
                                SensorSourceType::AIR_DATA);
    weather_radar_sensors_.push_back(std::move(sensor));
    return StatusCode::OK;
}

StatusCode SensorInterface::addRadioAltimeterSensor(std::unique_ptr<RadioAltimeterSensor> sensor) {
    if (!sensor) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    std::lock_guard<std::mutex> lock(mutex_);
    addDirectSourceRegistration(source_registrations_, *sensor,
                                SensorSourceType::POSITION);
    radio_altimeter_sensors_.push_back(std::move(sensor));
    return StatusCode::OK;
}

StatusCode SensorInterface::addWindshearDetectionSensor(std::unique_ptr<WindshearDetectionSensor> sensor) {
    if (!sensor) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    std::lock_guard<std::mutex> lock(mutex_);
    addDirectSourceRegistration(source_registrations_, *sensor,
                                SensorSourceType::INERTIAL);
    windshear_detection_sensors_.push_back(std::move(sensor));
    return StatusCode::OK;
}

StatusCode SensorInterface::registerBusSensorSource(
    const std::string& source_id,
    const std::string& interface_name,
    SensorSourceType type,
    double nominal_rate_hz,
    const std::string& redundancy_group,
    const std::string& physical_sensor_id) {
    if (source_id.empty() || interface_name.empty() ||
        redundancy_group.empty() || !std::isfinite(nominal_rate_hz) ||
        nominal_rate_hz <= 0.0) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    std::scoped_lock lock(mutex_, bus_timing_mutex_);
    const auto duplicate = std::find_if(
        source_registrations_.begin(), source_registrations_.end(),
        [&source_id](const SensorSourceRegistration& registration) {
            return registration.source_id == source_id;
        });
    if (duplicate != source_registrations_.end()) {
        return StatusCode::ERROR_ALREADY_EXISTS;
    }

    const auto duplicate_interface_type = std::find_if(
        source_registrations_.begin(), source_registrations_.end(),
        [&interface_name, type](const SensorSourceRegistration& registration) {
            return registration.kind == SensorSourceKind::BUS &&
                   registration.interface_name == interface_name &&
                   registration.type == type;
        });
    if (duplicate_interface_type != source_registrations_.end()) {
        return StatusCode::ERROR_ALREADY_EXISTS;
    }

    const char* timing_type;
    switch (type) {
        case SensorSourceType::AIR_DATA: timing_type = "airdata"; break;
        case SensorSourceType::INERTIAL: timing_type = "inertial"; break;
        case SensorSourceType::ANGLE_OF_ATTACK: timing_type = "angle_of_attack"; break;
        case SensorSourceType::POSITION: timing_type = "position"; break;
        default: return StatusCode::ERROR_INVALID_PARAMETER;
    }
    const auto status = SensorTimingValidation::getInstance().registerSensor(source_id, timing_type);
    if (status != StatusCode::OK) return status;

    bus_diagnostic_statuses_.erase(interface_name);

    SensorSourceRegistration registration;
    registration.source_id = source_id;
    registration.interface_name = interface_name;
    registration.physical_sensor_id = physical_sensor_id;
    registration.kind = SensorSourceKind::BUS;
    registration.type = type;
    registration.nominal_rate_hz = nominal_rate_hz;
    registration.redundancy_group = redundancy_group;
    registration.critical = true;
    bus_timing_sources_.push_back({source_id, interface_name, type, {}});
    source_registrations_.push_back(std::move(registration));

    SensorSourceRuntimeStatus runtime_status;
    runtime_status.source_id = source_id;
    runtime_status.interface_name = interface_name;
    runtime_status.physical_sensor_id = physical_sensor_id;
    runtime_status.type = type;
    runtime_status.configured = true;
    source_runtime_status_[source_id] = std::move(runtime_status);
    runtime_bus_sensor_redundancy_compliant_ = false;
    return StatusCode::OK;
}

StatusCode SensorInterface::unregisterBusSensorSource(const std::string& source_id) {
    if (source_id.empty()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    std::scoped_lock lock(mutex_, bus_timing_mutex_);
    const auto registration = std::find_if(
        source_registrations_.begin(), source_registrations_.end(),
        [&source_id](const SensorSourceRegistration& value) {
            return value.source_id == source_id &&
                   value.kind == SensorSourceKind::BUS;
        });
    if (registration == source_registrations_.end()) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    const std::string interface_name = registration->interface_name;

    bus_timing_sources_.erase(
        std::remove_if(bus_timing_sources_.begin(), bus_timing_sources_.end(),
            [&](const BusTimingSource& source) { return source.source_id == source_id; }),
        bus_timing_sources_.end());
    source_registrations_.erase(registration);
    source_runtime_status_.erase(source_id);
    bus_diagnostic_statuses_.erase(interface_name);
    SensorTimingValidation::getInstance().unregisterSensor(source_id);
    runtime_bus_sensor_redundancy_compliant_ = false;
    return StatusCode::OK;
}

void SensorInterface::recordBusSensorTiming(
    const std::string& interface_name, SensorSourceType type,
    TimePoint first, TimePoint last, TimePoint received) {
    if (first == TimePoint{} || last < first || received < last) return;

    std::lock_guard<std::mutex> lock(bus_timing_mutex_);
    const auto registration = std::find_if(
        bus_timing_sources_.begin(), bus_timing_sources_.end(),
        [&](const BusTimingSource& source) {
            return source.type == type && source.interface_name == interface_name;
        });
    // Every field must be newer than the last complete group on this bus.
    if (registration == bus_timing_sources_.end() || first <= registration->last_complete_sample) {
        return;
    }
    registration->last_complete_sample = last;

    const auto end = std::chrono::steady_clock::now();
    using Milliseconds = std::chrono::duration<double, std::milli>;
    SensorTimingValidation::SensorTimingMeasurement measurement{};
    measurement.sensor_id = registration->source_id;
    measurement.read_start_time = first;
    measurement.validation_start_time = received;
    measurement.processing_end_time = end;
    measurement.loop_end_time = end;
    measurement.sensor_read_time_ms = Milliseconds(received - first).count();
    measurement.validation_time_ms = Milliseconds(end - received).count();
    measurement.processing_time_ms = Milliseconds(end - first).count();
    measurement.total_pipeline_latency_ms = measurement.processing_time_ms;
    measurement.loop_delay_ms = measurement.processing_time_ms;
    SensorTimingValidation::getInstance().recordMeasurement(measurement);
}

std::vector<SensorInterface::SensorSourceRegistration>
SensorInterface::getRegisteredSensorSources() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return source_registrations_;
}

size_t SensorInterface::getRegisteredBusSensorSourceCount() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return static_cast<size_t>(std::count_if(
        source_registrations_.begin(), source_registrations_.end(),
        [](const SensorSourceRegistration& registration) {
            return registration.kind == SensorSourceKind::BUS;
        }));
}

bool SensorInterface::checkBusSensorRedundancyCompliance() const {
    std::lock_guard<std::mutex> lock(mutex_);

    constexpr std::array<SensorSourceType, 4> critical_types = {
        SensorSourceType::AIR_DATA,
        SensorSourceType::INERTIAL,
        SensorSourceType::ANGLE_OF_ATTACK,
        SensorSourceType::POSITION};

    for (const auto type : critical_types) {
        std::vector<std::string> independent_sources;
        for (const auto& registration : source_registrations_) {
            if (registration.kind != SensorSourceKind::BUS ||
                !registration.critical || registration.type != type) {
                continue;
            }

            const std::string& source_identity =
                type == SensorSourceType::ANGLE_OF_ATTACK
                    ? registration.physical_sensor_id
                    : registration.interface_name;
            if (!source_identity.empty() &&
                std::find(independent_sources.begin(), independent_sources.end(),
                          source_identity) == independent_sources.end()) {
                independent_sources.push_back(source_identity);
            }
        }

        if (independent_sources.size() < 2) {
            return false;
        }
    }

    return true;
}

bool SensorInterface::checkBusSensorRedundancyCompliance(
    const std::vector<std::string>& active_interface_names) const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (active_interface_names.empty()) {
        return false;
    }

    constexpr std::array<SensorSourceType, 4> critical_types = {
        SensorSourceType::AIR_DATA,
        SensorSourceType::INERTIAL,
        SensorSourceType::ANGLE_OF_ATTACK,
        SensorSourceType::POSITION};

    for (const auto type : critical_types) {
        std::vector<std::string> active_independent_sources;
        for (const auto& registration : source_registrations_) {
            if (registration.kind != SensorSourceKind::BUS ||
                !registration.critical || registration.type != type) {
                continue;
            }

            if (std::find(active_interface_names.begin(),
                          active_interface_names.end(),
                          registration.interface_name) ==
                active_interface_names.end()) {
                continue;
            }

            const std::string& source_identity =
                type == SensorSourceType::ANGLE_OF_ATTACK
                    ? registration.physical_sensor_id
                    : registration.interface_name;
            if (!source_identity.empty() &&
                std::find(active_independent_sources.begin(),
                          active_independent_sources.end(), source_identity) ==
                    active_independent_sources.end()) {
                active_independent_sources.push_back(source_identity);
            }
        }

        if (active_independent_sources.size() < 2) {
            return false;
        }
    }

    return true;
}

std::vector<std::pair<std::string, bool>> SensorInterface::getDirectSensorConnectivity() const {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<std::pair<std::string, bool>> result;
    const auto inspect = [&](const auto& sensors) {
        for (const auto& sensor : sensors) {
            result.emplace_back(sensor->getName(), sensor->isValid());
        }
    };
    inspect(air_data_sensors_);
    inspect(inertial_sensors_);
    inspect(weather_radar_sensors_);
    inspect(radio_altimeter_sensors_);
    inspect(windshear_detection_sensors_);
    return result;
}

SensorInterface::SensorConnectivitySnapshot
SensorInterface::getSensorConnectivitySnapshot(
    std::optional<TimePoint> requested_time) const {
    struct DirectSensorQuery {
        const Sensor* sensor;
        SensorSourceType type;
    };

    std::vector<DirectSensorQuery> direct_sensors;
    SensorConnectivitySnapshot snapshot;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        direct_sensors.reserve(air_data_sensors_.size() + inertial_sensors_.size());
        snapshot.sources.reserve(air_data_sensors_.size() + inertial_sensors_.size() +
                                 source_registrations_.size());
        for (const auto& sensor : air_data_sensors_) {
            direct_sensors.push_back({sensor.get(), SensorSourceType::AIR_DATA});
        }
        for (const auto& sensor : inertial_sensors_) {
            direct_sensors.push_back({sensor.get(), SensorSourceType::INERTIAL});
        }

        // Registration creates the runtime entry before the first bus sample.
        for (const auto& entry : source_runtime_status_) {
            snapshot.sources.push_back(entry.second);
        }
    }

    for (const auto& query : direct_sensors) {
        SensorSourceRuntimeStatus status;
        status.source_id = query.sensor->getName();
        status.interface_name = "sensor_interface";
        status.kind = SensorSourceKind::DIRECT;
        status.type = query.type;
        status.configured = true;
        status.valid = query.sensor->isValid();
        status.last_update = query.sensor->getLastUpdateTime();
        snapshot.sources.push_back(std::move(status));
    }

    const TimePoint now = requested_time.value_or(std::chrono::steady_clock::now());
    for (auto& source : snapshot.sources) {
        source.fresh = (source.kind == SensorSourceKind::DIRECT || source.fresh) &&
            freshBusSample(source.last_update, now, source.freshness_timeout);
        source.valid = source.configured && source.valid && source.fresh;
        if (!source.valid) continue;
        if (source.type == SensorSourceType::AIR_DATA) {
            ++snapshot.available_air_data_sources;
        } else if (source.type == SensorSourceType::INERTIAL) {
            ++snapshot.available_inertial_sources;
        }
    }

    std::sort(snapshot.sources.begin(), snapshot.sources.end(),
              [](const SensorSourceRuntimeStatus& left,
                 const SensorSourceRuntimeStatus& right) {
                  return left.source_id < right.source_id;
              });

    return snapshot;
}

int SensorInterface::getValidAirDataSensorCount() const {
    return static_cast<int>(getSensorConnectivitySnapshot().available_air_data_sources);
}

int SensorInterface::getValidInertialSensorCount() const {
    return static_cast<int>(getSensorConnectivitySnapshot().available_inertial_sources);
}

int SensorInterface::getValidWeatherRadarSensorCount() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    return std::count_if(weather_radar_sensors_.begin(), weather_radar_sensors_.end(),
                        [](const auto& sensor) { return sensor->isValid(); });
}

int SensorInterface::getValidRadioAltimeterSensorCount() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    return std::count_if(radio_altimeter_sensors_.begin(), radio_altimeter_sensors_.end(),
                        [](const auto& sensor) { return sensor->isValid(); });
}

int SensorInterface::getValidWindshearDetectionSensorCount() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    return std::count_if(windshear_detection_sensors_.begin(), windshear_detection_sensors_.end(),
                        [](const auto& sensor) { return sensor->isValid(); });
}

bool SensorInterface::runBuiltInTests() {
    const auto connectivity = getSensorConnectivitySnapshot();
    return connectivity.available_air_data_sources > 0 &&
           connectivity.available_inertial_sources > 0;
}

bool SensorInterface::validateSensorData(const SensorData& sensor_data) const {
    if (!sensor_data.airspeed_valid || !sensor_data.altitude_valid || 
        !sensor_data.attitude_valid || !sensor_data.aoa_valid || !sensor_data.rates_valid) {
        return false;
    }

    const auto finite = [](double value) {
        return std::isfinite(value);
    };

    if (!finite(sensor_data.state.airspeed) ||
        !finite(sensor_data.state.altitude) ||
        !finite(sensor_data.state.attitude.pitch) ||
        !finite(sensor_data.state.attitude.roll) ||
        !finite(sensor_data.state.attitude.yaw) ||
        !finite(sensor_data.state.angle_of_attack) ||
        !finite(sensor_data.state.pitch_rate) ||
        !finite(sensor_data.state.roll_rate) ||
        !finite(sensor_data.state.yaw_rate) ||
        !finite(sensor_data.state.nx) ||
        !finite(sensor_data.state.ny) ||
        !finite(sensor_data.state.nz)) {
        return false;
    }
    
    return true;
}

SynchronizedSensorData SensorInterface::getSynchronizedSensorData() {
    if (!time_sync_enabled_ || !time_sync_manager_) {
        // Return empty synchronized data if time sync is not enabled
        return SynchronizedSensorData{};
    }
    
    return time_sync_manager_->getSynchronizedData();
}

StatusCode SensorInterface::enableTimeSynchronization(bool enable) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (enable && !time_sync_manager_->isSynchronizationValid()) {
        std::cerr << "WARNING: Time synchronization enabled but not valid" << std::endl;
    }
    
    time_sync_enabled_ = enable;
    
    if (enable) {
        std::cout << "Time synchronization enabled for sensor interface" << std::endl;
    } else {
        std::cout << "Time synchronization disabled for sensor interface" << std::endl;
    }
    
    return StatusCode::OK;
}

TimeSynchronizationManager::SyncPerformanceMetrics SensorInterface::getTimeSyncMetrics() const {
    if (!time_sync_manager_) {
        return TimeSynchronizationManager::SyncPerformanceMetrics{};
    }
    
    return time_sync_manager_->getPerformanceMetrics();
}

double SensorInterface::updatePerformanceMetricsLocked(
    double latency_ms, double fault_detection_latency_ms, TimePoint accepted_sample) {
    const auto now = std::chrono::steady_clock::now();
    const bool complete_measurement_accepted = recordCompleteMeasurementLocked(accepted_sample, now);
    const double rate_hz = getCurrentValidatedRateHzLocked(now);
    if (complete_measurement_accepted) {
        if (rate_monitor_.rate_compliant) sensor_fault_status_ &= ~FAULT_UPDATE_RATE;
        else sensor_fault_status_ |= FAULT_UPDATE_RATE;
    }
    performance_metrics_.latency_violations = latency_monitor_.latency_violations;
    performance_metrics_.total_updates++;
    performance_metrics_.current_update_rate_hz = rate_hz;
    performance_metrics_.fault_detection_latency_ms = fault_detection_latency_ms;
    performance_metrics_.rate_violations = rate_monitor_.rate_violations;
    
    // Update latency metrics
    latency_history_.push_back(latency_ms);
    if (latency_history_.size() > TIMING_HISTORY_SIZE) { // Keep last N samples
        latency_history_.erase(latency_history_.begin());
    }
    
    performance_metrics_.max_pipeline_latency_ms = std::max(performance_metrics_.max_pipeline_latency_ms, latency_ms);
    
    double sum_latency = 0.0;
    for (double lat : latency_history_) {
        sum_latency += lat;
    }
    performance_metrics_.avg_pipeline_latency_ms = sum_latency / latency_history_.size();
    
    if (complete_measurement_accepted && rate_hz > 0.0) {
        update_rate_history_.push_back(rate_hz);
        if (update_rate_history_.size() > TIMING_HISTORY_SIZE) {
            update_rate_history_.erase(update_rate_history_.begin());
        }

        performance_metrics_.min_update_rate_hz = std::min(
            performance_metrics_.min_update_rate_hz, rate_hz);

        double sum_rate = 0.0;
        for (double rate : update_rate_history_) {
            sum_rate += rate;
        }
        performance_metrics_.avg_update_rate_hz =
            sum_rate / update_rate_history_.size();
    }

    performance_metrics_.timing_compliance = isCurrentValidatedRateCompliantLocked(now) &&
        latency_monitor_.latency_compliant &&
        fault_detection_latency_ms <= MAX_FAULT_DETECTION_TIME_MS;
    performance_metrics_.rate_monitor = rate_monitor_;
    performance_metrics_.latency_monitor = latency_monitor_;
    performance_metrics_.last_update_time = now;
    return rate_hz;
}

double SensorInterface::getCurrentValidatedRateHzLocked(
    std::chrono::steady_clock::time_point now) const {
    if (rate_monitor_.last_complete_delivery_time ==
            std::chrono::steady_clock::time_point{} ||
        now < rate_monitor_.last_complete_delivery_time ||
        rate_monitor_.current_rate_hz <= 0.0) {
        return 0.0;
    }

    const auto age = now - rate_monitor_.last_complete_delivery_time;
    const std::chrono::duration<double, std::milli> dropout_limit(
        MAX_ACCEPTABLE_PERIOD_MS * MAX_CONSECUTIVE_RATE_VIOLATIONS);
    if (age >= dropout_limit) {
        return 0.0;
    }

    const double age_ms = std::chrono::duration<double, std::milli>(age).count();
    if (age_ms <= 0.0) {
        return rate_monitor_.current_rate_hz;
    }
    return std::min(rate_monitor_.current_rate_hz, 1000.0 / age_ms);
}

bool SensorInterface::isCurrentValidatedRateCompliantLocked(
    std::chrono::steady_clock::time_point now) const {
    const auto last_delivery = rate_monitor_.last_complete_delivery_time;
    return rate_monitor_.rate_compliant && rate_monitor_.total_updates >= 2 &&
           now >= last_delivery && now - last_delivery <=
               std::chrono::duration<double, std::milli>(MAX_ACCEPTABLE_PERIOD_MS);
}

SensorInterface::SensorPerformanceMetrics SensorInterface::getPerformanceMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    SensorPerformanceMetrics metrics = performance_metrics_;
    const auto now = std::chrono::steady_clock::now();
    metrics.current_update_rate_hz = getCurrentValidatedRateHzLocked(now);
    if (update_rate_history_.empty()) {
        metrics.min_update_rate_hz = 0.0;
    }
    if (metrics.rate_monitor.total_updates < 2) {
        metrics.rate_monitor.min_rate_hz = 0.0;
    }
    metrics.rate_monitor.current_rate_hz = metrics.current_update_rate_hz;
    metrics.rate_monitor.rate_compliant = isCurrentValidatedRateCompliantLocked(now);
    metrics.timing_compliance = metrics.rate_monitor.rate_compliant &&
        latency_monitor_.latency_compliant &&
        metrics.fault_detection_latency_ms <= MAX_FAULT_DETECTION_TIME_MS;
    return metrics;
}

bool SensorInterface::validateSensorAccuracy(const SensorData& sensor_data, const SensorData* reference_data) const {
    SensorData measured = normalizeExternalSensorData(sensor_data);
    std::optional<SensorData> reference;
    auto reference_status =
        SensorAccuracyValidation::ReferenceStatus::UNAVAILABLE;
    std::string reference_source_id;
    if (reference_data) {
        const auto assessment = SensorAccuracyValidation::assessReferenceSample(
            *reference_data, measured.fusion_metadata, sensor_data.timestamp,
            std::chrono::steady_clock::now());
        reference_status = assessment.status;
        reference_source_id = assessment.source_id;
        if (reference_status == SensorAccuracyValidation::ReferenceStatus::VALID) {
            reference = normalizeExternalSensorData(*reference_data);
        }
    }

    bool accuracy_ok = true;
    bool consensus_ok = true;
    bool reference_comparison_performed = false;
    bool airspeed_accuracy_measurement_available = false;
    bool airspeed_consensus_available = false;
    bool position_accuracy_measurement_available = false;
    double max_airspeed_error_knots = 0.0;
    double max_airspeed_disagreement_knots = 0.0;
    double max_position_error_m = 0.0;
    const auto fault_detection_start = std::chrono::steady_clock::now();

    auto* mutable_interface = const_cast<SensorInterface*>(this);
    const auto set_fault = [mutable_interface](uint32_t fault) {
        std::lock_guard<std::mutex> lock(mutable_interface->mutex_);
        mutable_interface->sensor_fault_status_ |= fault;
    };

    if (measured.airspeed_valid) {
        if (air_data_sensors_.size() >= 2) {
            std::vector<double> airspeed_readings;
            for (const auto& sensor : air_data_sensors_) {
                if (sensor->isValid() && std::isfinite(sensor->getAirspeed())) {
                    airspeed_readings.push_back(sensor->getAirspeed());
                }
            }

            if (airspeed_readings.size() >= 2) {
                airspeed_consensus_available = true;
                const double mean_airspeed = std::accumulate(
                    airspeed_readings.begin(), airspeed_readings.end(), 0.0) /
                    static_cast<double>(airspeed_readings.size());
                for (size_t index = 0; index < airspeed_readings.size(); ++index) {
                    const double error = std::abs(airspeed_readings[index] - mean_airspeed);
                    max_airspeed_disagreement_knots = std::max(
                        max_airspeed_disagreement_knots, error);
                    if (error > MIN_AIRSPEED_ACCURACY_KNOTS) {
                        std::cerr << "CRITICAL: Airspeed cross sensor disagreement on sensor "
                                  << index << ": " << error << " knots" << std::endl;
                        consensus_ok = false;
                        set_fault(FAULT_AIRSPEED_DISAGREEMENT);
                    }
                }
            }
        }

        if (reference && reference->airspeed_valid) {
            if (!std::isfinite(measured.state.airspeed) ||
                !std::isfinite(reference->state.airspeed) ||
                reference->state.airspeed < 40.0 || reference->state.airspeed > 500.0) {
                reference_status = SensorAccuracyValidation::ReferenceStatus::INVALID;
            } else {
                reference_comparison_performed = true;
                airspeed_accuracy_measurement_available = true;
                const double error = std::abs(
                    measured.state.airspeed - reference->state.airspeed);
                max_airspeed_error_knots = std::max(max_airspeed_error_knots, error);
                const bool valid = accuracy_validator_->validateAirspeedAccuracy(
                    measured.state.airspeed, reference->state.airspeed);
                if (!valid) {
                    std::cerr << "CRITICAL: Airspeed reference accuracy violation: "
                              << error << " knots" << std::endl;
                    accuracy_ok = false;
                    set_fault(FAULT_AIRSPEED_ACCURACY);
                }
            }
        }
    }

    if (measured.altitude_valid) {
        if (air_data_sensors_.size() >= 2) {
            std::vector<double> altitude_readings;
            for (const auto& sensor : air_data_sensors_) {
                if (sensor->isValid() && std::isfinite(sensor->getAltitude())) {
                    altitude_readings.push_back(sensor->getAltitude());
                }
            }

            if (altitude_readings.size() >= 2) {
                const double mean_altitude = std::accumulate(
                    altitude_readings.begin(), altitude_readings.end(), 0.0) /
                    static_cast<double>(altitude_readings.size());
                for (size_t index = 0; index < altitude_readings.size(); ++index) {
                    const double error_m = std::abs(
                        altitude_readings[index] - mean_altitude) * 0.3048;
                    max_position_error_m = std::max(max_position_error_m, error_m);
                    position_accuracy_measurement_available = true;
                    if (error_m > MIN_GPS_ACCURACY_METERS) {
                        std::cerr << "CRITICAL: Altitude cross sensor accuracy violation on sensor "
                                  << index << ": " << error_m << " meters" << std::endl;
                        accuracy_ok = false;
                        set_fault(FAULT_GPS_ACCURACY);
                    }
                }
            }
        }

        if (reference && reference->altitude_valid) {
            reference_comparison_performed = true;
            const bool valid = accuracy_validator_->validateAltitudeAccuracy(
                measured.state.altitude, reference->state.altitude);
            if (!valid) {
                std::cerr << "CRITICAL: Altitude reference accuracy violation: "
                          << std::abs(measured.state.altitude - reference->state.altitude)
                          << " feet" << std::endl;
                accuracy_ok = false;
                set_fault(FAULT_ALTITUDE_ACCURACY);
            }
        }
    }

    if (measured.gps_valid) {
        if (reference && reference->gps_valid) {
                SensorAccuracyValidation::GPSPosition measured_position{};
                measured_position.latitude_deg = measured.gps_latitude_deg;
                measured_position.longitude_deg = measured.gps_longitude_deg;
                SensorAccuracyValidation::GPSPosition reference_position{};
                reference_position.latitude_deg = reference->gps_latitude_deg;
                reference_position.longitude_deg = reference->gps_longitude_deg;
                const bool valid = accuracy_validator_->validateGPSPositionAccuracy(
                    measured_position, reference_position);
                const auto status = accuracy_validator_->getAccuracyStatus();
                reference_comparison_performed = true;
                position_accuracy_measurement_available = true;
                max_position_error_m = std::max(
                    max_position_error_m, status.gps_position_error_meters);
                if (!valid) {
                    std::cerr << "CRITICAL: GPS reference accuracy violation: "
                              << status.gps_position_error_meters << " meters" << std::endl;
                    accuracy_ok = false;
                    set_fault(FAULT_GPS_ACCURACY);
                }
        }
    }

    if (measured.attitude_valid) {
        if (reference && reference->attitude_valid) {
            const bool roll_valid = accuracy_validator_->validateRollAccuracy(
                measured.state.attitude.roll, reference->state.attitude.roll);
            const bool pitch_valid = accuracy_validator_->validatePitchAccuracy(
                measured.state.attitude.pitch, reference->state.attitude.pitch);
            const bool heading_valid = accuracy_validator_->validateHeadingAccuracy(
                measured.state.attitude.yaw, reference->state.attitude.yaw);
            reference_comparison_performed = true;
            if (!roll_valid || !pitch_valid || !heading_valid) {
                std::cerr << "CRITICAL: Attitude reference accuracy violation" << std::endl;
                accuracy_ok = false;
            }
        }
    }

    if (measured.aoa_valid) {
        if (reference && reference->aoa_valid) {
            reference_comparison_performed = true;
            const bool valid = accuracy_validator_->validateAoAAccuracy(
                measured.state.angle_of_attack, reference->state.angle_of_attack);
            if (!valid) {
                std::cerr << "CRITICAL: Angle of attack reference accuracy violation" << std::endl;
                accuracy_ok = false;
            }
        }
    }

    const auto fault_detection_end = std::chrono::steady_clock::now();
    const double fault_detection_ms = std::chrono::duration<double, std::milli>(
        fault_detection_end - fault_detection_start).count();
    if (fault_detection_ms > MAX_FAULT_DETECTION_TIME_MS) {
        std::cerr << "CRITICAL: Sensor fault detection timing violation: "
                  << fault_detection_ms << " ms" << std::endl;
        set_fault(FAULT_FAULT_DETECTION_TIME);
        accuracy_ok = false;
    }

    const bool reference_compliant = reference_comparison_performed && accuracy_ok &&
        (!measured.airspeed_valid || airspeed_accuracy_measurement_available);
    {
        std::lock_guard<std::mutex> lock(mutable_interface->mutex_);
        auto& metrics = mutable_interface->performance_metrics_;
        metrics.fault_detection_latency_ms = fault_detection_ms;
        mutable_interface->fault_detection_times_.push_back(fault_detection_end);
        metrics.airspeed_consensus_available = airspeed_consensus_available;
        metrics.airspeed_consensus_compliance =
            airspeed_consensus_available && consensus_ok;
        if (airspeed_consensus_available) {
            metrics.max_airspeed_disagreement_knots = std::max(
                metrics.max_airspeed_disagreement_knots,
                max_airspeed_disagreement_knots);
        }
        if (airspeed_accuracy_measurement_available) {
            metrics.max_airspeed_error_knots = std::max(
                metrics.max_airspeed_error_knots, max_airspeed_error_knots);
        }
        metrics.airspeed_accuracy_measurement_available =
            airspeed_accuracy_measurement_available;
        metrics.airspeed_accuracy_compliance = airspeed_accuracy_measurement_available &&
            max_airspeed_error_knots <= SensorAccuracyValidation::AIRSPEED_ACCURACY_TOLERANCE_KNOTS;
        metrics.airspeed_accuracy_measurement_timestamp =
            airspeed_accuracy_measurement_available ? measured.timestamp : TimePoint{};
        if (airspeed_accuracy_measurement_available) {
            metrics.validated_airspeed_knots = measured.state.airspeed;
        } else {
            metrics.validated_airspeed_knots.reset();
        }
        if (position_accuracy_measurement_available) {
            metrics.max_position_error_m = std::max(
                metrics.max_position_error_m, max_position_error_m);
        }
        metrics.position_accuracy_measurement_available =
            position_accuracy_measurement_available;
        metrics.accuracy_measurement_available =
            airspeed_accuracy_measurement_available ||
            position_accuracy_measurement_available || reference_comparison_performed;
        metrics.reference_accuracy_measurement_available =
            reference_comparison_performed;
        if (reference_comparison_performed) {
            metrics.reference_accuracy_validation_count++;
            if (!accuracy_ok) {
                metrics.reference_accuracy_violation_count++;
            }
        }
        metrics.reference_accuracy_compliance = reference_compliant;
        metrics.accuracy_compliance = reference_compliant;
        metrics.accuracy_reference_status = reference_status;
        metrics.accuracy_reference_source_id = reference_source_id;
    }

    return accuracy_ok && consensus_ok;
}

bool SensorInterface::checkDALARedundancyCompliance() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // For DAL A, require at least 2 independent sensors of each critical type
    int valid_air_data_count = std::count_if(
        air_data_sensors_.begin(), air_data_sensors_.end(),
        [](const auto& sensor) { return sensor->isValid(); });
    int valid_inertial_count = std::count_if(
        inertial_sensors_.begin(), inertial_sensors_.end(),
        [](const auto& sensor) { return sensor->isValid(); });
    
    bool redundancy_compliant = (valid_air_data_count >= 2) && (valid_inertial_count >= 2);
    
    if (!redundancy_compliant) {
        std::cerr << "WARNING: DAL A redundancy requirement not met - Air Data: " 
                  << valid_air_data_count << "/2, Inertial: " << valid_inertial_count << "/2" << std::endl;
    }
    
    return redundancy_compliant;
}

void SensorInterface::enableEnhancedFaultDetection(bool enable) {
    std::lock_guard<std::mutex> lock(mutex_);
    enhanced_fault_detection_enabled_ = enable;
    
    if (enable) {
        std::cout << "Enhanced fault detection enabled for DAL A compliance" << std::endl;
    } else {
        std::cout << "Enhanced fault detection disabled" << std::endl;
    }
}

uint32_t SensorInterface::getSensorFaultStatus() const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (runtime_bus_sensor_redundancy_compliant_ &&
        !hasFreshBusRedundancy(std::chrono::steady_clock::now())) {
        return sensor_fault_status_ | FAULT_REDUNDANCY_LOSS;
    }
    return sensor_fault_status_;
}

bool SensorInterface::enforce40HzRateValidation() const {
    std::lock_guard<std::mutex> lock(mutex_);
    const double current_rate_hz =
        getCurrentValidatedRateHzLocked(std::chrono::steady_clock::now());
    const bool rate_compliant =
        isCurrentValidatedRateCompliantLocked(std::chrono::steady_clock::now());
    const bool current_rate_ok = current_rate_hz >= MIN_UPDATE_RATE_HZ;
    
    if (!rate_compliant || !current_rate_ok) {
        std::cerr << "ENFORCEMENT: 40Hz rate validation FAILED - Current rate: " 
                  << current_rate_hz << "Hz, Minimum required: "
                  << MIN_UPDATE_RATE_HZ << "Hz (Section 3.2)" << std::endl;
        return false;
    }
    
    std::cout << "ENFORCEMENT: 40Hz rate validation PASSED - Current rate: " 
              << current_rate_hz << "Hz" << std::endl;
    return true;
}

bool SensorInterface::enforceAirspeedAccuracyValidation(const SensorData& sensor_data) const {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto& metrics = performance_metrics_;
    return sensor_data.airspeed_valid && std::isfinite(sensor_data.state.airspeed) &&
           freshRateMeasurement(sensor_data.timestamp, std::chrono::steady_clock::now()) &&
           metrics.airspeed_accuracy_compliance &&
           metrics.accuracy_reference_status == SensorAccuracyValidation::ReferenceStatus::VALID &&
           metrics.airspeed_accuracy_measurement_timestamp == sensor_data.timestamp &&
           metrics.validated_airspeed_knots == sensor_data.state.airspeed;
}

bool SensorInterface::enforceGPSAccuracyValidation(const SensorData& sensor_data) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Check if GPS accuracy fault is present
    bool accuracy_violated = (sensor_fault_status_ & FAULT_GPS_ACCURACY) != 0;
    
    if (accuracy_violated) {
        std::cerr << "ENFORCEMENT: ±10m GPS position accuracy validation FAILED - " 
                  << "Accuracy violation detected (Section 3.2)" << std::endl;
        return false;
    }
    
    // Additional real-time validation
    if (sensor_data.altitude_valid && air_data_sensors_.size() >= 2) {
        std::vector<double> altitude_readings;
        for (const auto& sensor : air_data_sensors_) {
            if (sensor->isValid()) {
                altitude_readings.push_back(sensor->getAltitude());
            }
        }
        
        if (altitude_readings.size() >= 2) {
            double mean_altitude = 0.0;
            for (double alt : altitude_readings) {
                mean_altitude += alt;
            }
            mean_altitude /= altitude_readings.size();
            
            for (double alt : altitude_readings) {
                double error_ft = std::abs(alt - mean_altitude);
                double error_m = error_ft * 0.3048; // Convert feet to meters
                if (error_m > MIN_GPS_ACCURACY_METERS) {
                    std::cerr << "ENFORCEMENT: ±10m GPS position accuracy validation FAILED - " 
                              << "Error: " << error_m << " meters (Section 3.2)" << std::endl;
                    return false;
                }
            }
        }
    }
    
    std::cout << "ENFORCEMENT: ±10m GPS position accuracy validation PASSED" << std::endl;
    return true;
}

bool SensorInterface::enforce200msFaultDetectionTiming() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Check if fault detection timing violation is present
    bool timing_violated = (sensor_fault_status_ & FAULT_FAULT_DETECTION_TIME) != 0;
    
    if (timing_violated) {
        std::cerr << "ENFORCEMENT: 200ms fault detection timing validation FAILED - " 
                  << "Timing violation detected (Section 3.1)" << std::endl;
        return false;
    }
    
    // Check current fault detection latency
    double current_latency = performance_metrics_.fault_detection_latency_ms;
    if (current_latency > MAX_FAULT_DETECTION_TIME_MS) {
        std::cerr << "ENFORCEMENT: 200ms fault detection timing validation FAILED - " 
                  << "Current latency: " << current_latency << "ms (Section 3.1)" << std::endl;
        return false;
    }
    
    std::cout << "ENFORCEMENT: 200ms fault detection timing validation PASSED - " 
              << "Current latency: " << current_latency << "ms" << std::endl;
    return true;
}

bool SensorInterface::recordCompleteMeasurementLocked(TimePoint acquisition, TimePoint delivery) {
    if (!freshRateMeasurement(acquisition, delivery) ||
        acquisition <= rate_monitor_.last_update_time ||
        delivery <= rate_monitor_.last_complete_delivery_time) {
        return false;
    }
    const auto last_delivery = rate_monitor_.last_complete_delivery_time;
    rate_monitor_.last_update_time = acquisition;
    rate_monitor_.last_complete_delivery_time = delivery;
    ++rate_monitor_.total_updates;
    if (last_delivery == TimePoint{}) return true;

    const double period_ms = std::chrono::duration<double, std::milli>(
        delivery - last_delivery).count();
    const double current_rate = 1000.0 / period_ms;
    rate_monitor_.current_rate_hz = current_rate;
    
    // Update period history
    rate_monitor_.recent_periods_ms.push_back(period_ms);
    if (rate_monitor_.recent_periods_ms.size() > TIMING_HISTORY_SIZE) {
        rate_monitor_.recent_periods_ms.erase(rate_monitor_.recent_periods_ms.begin());
    }
    
    // Calculate statistics
    double sum_periods = 0.0;
    for (double p : rate_monitor_.recent_periods_ms) {
        sum_periods += p;
    }
    double avg_period = sum_periods / rate_monitor_.recent_periods_ms.size();
    rate_monitor_.avg_rate_hz = (avg_period > 0.001) ? 1000.0 / avg_period : 0.0;
    rate_monitor_.min_rate_hz = std::min(rate_monitor_.min_rate_hz, current_rate);
    
    // Check compliance with 40Hz requirement (period must be ≤ 25ms)
    bool period_acceptable = (period_ms <= MAX_ACCEPTABLE_PERIOD_MS);
    bool rate_acceptable = (current_rate >= MIN_UPDATE_RATE_HZ);
    bool current_compliant = period_acceptable && rate_acceptable;
    
    if (!current_compliant) {
        const std::chrono::duration<double, std::milli> dropout_limit(
            MAX_ACCEPTABLE_PERIOD_MS * MAX_CONSECUTIVE_RATE_VIOLATIONS);
        const int missed_intervals = period_ms > dropout_limit.count()
            ? MAX_CONSECUTIVE_RATE_VIOLATIONS
            : 1;
        rate_monitor_.consecutive_violations = std::min(
            MAX_CONSECUTIVE_RATE_VIOLATIONS,
            rate_monitor_.consecutive_violations + missed_intervals);
        rate_monitor_.rate_violations += missed_intervals;
        
        std::cerr << "40Hz RATE VIOLATION: Period=" << period_ms << "ms (max " << MAX_ACCEPTABLE_PERIOD_MS 
                  << "ms), Rate=" << current_rate << "Hz (min " << MIN_UPDATE_RATE_HZ << "Hz)" << std::endl;
    } else {
        rate_monitor_.consecutive_violations = 0;
    }
    
    // Determine overall compliance status
    rate_monitor_.rate_compliant =
        rate_monitor_.consecutive_violations < MAX_CONSECUTIVE_RATE_VIOLATIONS;
    
    if (!rate_monitor_.rate_compliant) {
        std::cerr << "CRITICAL: 40Hz processing rate consistently violated (" 
                  << rate_monitor_.consecutive_violations << " consecutive violations)" << std::endl;
    }
    
    return true;
}

bool SensorInterface::verifyPipelineLatency(const PipelineLatencyMonitor::LatencyMeasurement& measurement) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Add measurement to history
    latency_monitor_.recent_measurements.push_back(measurement);
    if (latency_monitor_.recent_measurements.size() > TIMING_HISTORY_SIZE) {
        latency_monitor_.recent_measurements.erase(latency_monitor_.recent_measurements.begin());
    }
    
    // Update statistics
    latency_monitor_.current_latency_ms = measurement.total_latency_ms;
    latency_monitor_.max_latency_ms = std::max(latency_monitor_.max_latency_ms, measurement.total_latency_ms);
    
    double sum_latency = 0.0;
    for (const auto& m : latency_monitor_.recent_measurements) {
        sum_latency += m.total_latency_ms;
    }
    latency_monitor_.avg_latency_ms = sum_latency / latency_monitor_.recent_measurements.size();
    
    // Check compliance
    bool current_compliant = measurement.meets_requirement;
    if (!current_compliant) {
        latency_monitor_.latency_violations++;
        std::cerr << "PIPELINE LATENCY VIOLATION: " << measurement.total_latency_ms 
                  << "ms exceeds " << MAX_PIPELINE_LATENCY_MS << "ms requirement" << std::endl;
    }
    
    latency_monitor_.total_measurements++;
    
    // Determine overall compliance (must meet requirement consistently)
    double violation_rate = static_cast<double>(latency_monitor_.latency_violations) / latency_monitor_.total_measurements;
    latency_monitor_.latency_compliant = (violation_rate < 0.05); // Allow ≤ 5% violations
    
    if (!latency_monitor_.latency_compliant) {
        std::cerr << "CRITICAL: Pipeline latency consistently violated (" 
                  << latency_monitor_.latency_violations << "/" << latency_monitor_.total_measurements 
                  << " violations, rate: " << (violation_rate * 100.0) << "%)" << std::endl;
    }
    
    return current_compliant;
}

SensorInterface::TimingComplianceReport SensorInterface::generateTimingComplianceReport() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    TimingComplianceReport report;
    auto current_time = std::chrono::steady_clock::now();
    
    // Rate compliance
    const double current_rate_hz = getCurrentValidatedRateHzLocked(current_time);
    report.rate_compliant = rate_monitor_.total_updates >= 2 &&
        isCurrentValidatedRateCompliantLocked(current_time) &&
        current_rate_hz >= MIN_UPDATE_RATE_HZ;
    report.min_achieved_rate_hz = rate_monitor_.min_rate_hz ==
            std::numeric_limits<double>::max()
        ? 0.0
        : rate_monitor_.min_rate_hz;
    report.total_rate_violations = rate_monitor_.rate_violations;
    
    // Latency compliance
    report.latency_compliant = latency_monitor_.latency_compliant;
    report.max_achieved_latency_ms = latency_monitor_.max_latency_ms;
    report.total_latency_violations = latency_monitor_.latency_violations;
    
    // Overall compliance
    report.overall_compliant = report.rate_compliant && report.latency_compliant;
    
    // Monitoring duration
    auto monitoring_duration = current_time - system_start_time_;
    report.monitoring_duration_seconds = std::chrono::duration<double>(monitoring_duration).count();
    
    report.report_timestamp = current_time;
    
    return report;
}

SensorPowerOnSelfTest::POSTResult SensorInterface::executePowerOnSelfTest() {
    std::cout << "Executing Power-On Self-Test for all sensors..." << std::endl;
    
    // Configure POST parameters
    SensorPowerOnSelfTest::POSTConfiguration post_config;
    post_config.max_total_time_ms = 5000.0;  // 5 seconds max
    post_config.enable_cross_check_test = getRegisteredBusSensorSourceCount() != 0;
    power_on_self_test_->setConfiguration(post_config);
    
    // Execute POST
    auto post_result = power_on_self_test_->executePOST(*this);
    
    if (!post_result.overall_pass) {
        AP_LOG_CRITICAL(Subsystem::SENSOR_INTERFACE, "Sensor startup validation failed");
        std::lock_guard<std::mutex> lock(mutex_);
        sensor_fault_status_ |= FAULT_DATA_QUALITY;
    }

    // Generate and log POST report
    std::string post_report = power_on_self_test_->generatePOSTReport();
    std::cout << post_report << std::endl;
    
    return post_result;
}

void SensorInterface::enableFallbackManagement(bool enable) {
    std::lock_guard<std::mutex> lock(mutex_);
    fallback_management_enabled_ = enable;
    
    if (enable && fallback_manager_) {
        AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, "Fallback management enabled");
        // Fallback is applied automatically in the update() method when enabled
    } else {
        AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, "Fallback management disabled");
    }
}

void SensorInterface::enable200msValidation(bool enable) {
    std::lock_guard<std::mutex> lock(mutex_);
    validation_manager_enabled_ = enable;
    
    if (enable && validation_manager_) {
        AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, "200ms validation enabled");
        
        // Configure validation for critical sensor types
        SensorValidationManager::ValidationConfig airspeed_config;
        airspeed_config.sensor_type = "airspeed";
        airspeed_config.enable_range_check = true;
        airspeed_config.enable_rate_check = true;
        airspeed_config.enable_spike_detection = true;
        airspeed_config.enable_noise_detection = true;
        airspeed_config.enable_frozen_detection = true;
        airspeed_config.spike_threshold_sigma = 3.0;
        airspeed_config.noise_threshold_rms = 2.0;  // knots RMS
        airspeed_config.frozen_time_threshold_ms =
            SensorValidationManager::FROZEN_DETECTION_INTERVAL_MS;
        airspeed_config.consecutive_failures_allowed = 3;
        validation_manager_->configureValidation(airspeed_config);
        
        SensorValidationManager::ValidationConfig altitude_config;
        altitude_config.sensor_type = "altitude";
        altitude_config.enable_range_check = true;
        altitude_config.enable_rate_check = true;
        altitude_config.enable_spike_detection = true;
        altitude_config.enable_noise_detection = true;
        altitude_config.enable_frozen_detection = true;
        altitude_config.spike_threshold_sigma = 3.0;
        altitude_config.noise_threshold_rms = 10.0;  // feet RMS
        altitude_config.frozen_time_threshold_ms =
            SensorValidationManager::FROZEN_DETECTION_INTERVAL_MS;
        altitude_config.consecutive_failures_allowed = 3;
        validation_manager_->configureValidation(altitude_config);
        
        SensorValidationManager::ValidationConfig attitude_config;
        attitude_config.sensor_type = "attitude";
        attitude_config.enable_range_check = true;
        attitude_config.enable_rate_check = true;
        attitude_config.enable_spike_detection = true;
        attitude_config.enable_noise_detection = true;
        attitude_config.enable_frozen_detection = true;
        attitude_config.spike_threshold_sigma = 3.0;
        attitude_config.noise_threshold_rms = 0.5;  // degrees RMS
        attitude_config.frozen_time_threshold_ms =
            SensorValidationManager::FROZEN_DETECTION_INTERVAL_MS;
        attitude_config.consecutive_failures_allowed = 2;
        validation_manager_->configureValidation(attitude_config);
    } else {
        AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, "200ms validation disabled");
    }
}

StatusCode SensorInterface::startPeriodicBIT() {
    if (!periodic_bit_) {
        AP_LOG_ERROR(Subsystem::SENSOR_INTERFACE, "Periodic BIT not initialized");
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    
    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, "Starting periodic built-in tests");
    return periodic_bit_->startPeriodicTesting();
}

void SensorInterface::stopPeriodicBIT() {
    if (periodic_bit_) {
        AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, "Stopping periodic built-in tests");
        periodic_bit_->stopPeriodicTesting();
    }
}

bool SensorInterface::generateSensorTimingComplianceReport(const std::string& filename) const {
    auto& sensor_timing_validator = SensorTimingValidation::getInstance();

    // Generate comprehensive compliance report
    bool report_generated = sensor_timing_validator.generateComplianceReport(filename);

    if (report_generated) {
        AP_LOG_INFO_FMT(Subsystem::SENSOR_INTERFACE,
                   "Generated sensor timing compliance report: %s", filename.c_str());

        // Also export detailed timing data for analysis
        std::string data_filename = filename + ".csv";
        sensor_timing_validator.exportTimingData(data_filename);

        // Get system health for summary
        auto health = sensor_timing_validator.getSystemHealth();

        AP_LOG_INFO(Subsystem::SENSOR_INTERFACE,
                   "Sensor Timing Compliance Summary:");
        AP_LOG_INFO_FMT(Subsystem::SENSOR_INTERFACE,
                   " - Overall Compliant: %s", health.overall_compliant ? "YES" : "NO");
        AP_LOG_INFO_FMT(Subsystem::SENSOR_INTERFACE,
                   " - System Min Rate: %.1f Hz (required: %.1f Hz)",
                   health.system_min_rate_hz, SensorTimingValidation::MIN_SENSOR_UPDATE_RATE_HZ);
        AP_LOG_INFO_FMT(Subsystem::SENSOR_INTERFACE,
                   " - System Max Latency: %.1f ms (limit: %.1f ms)",
                   health.system_max_latency_ms, SensorTimingValidation::MAX_PIPELINE_LATENCY_MS);
        AP_LOG_INFO_FMT(Subsystem::SENSOR_INTERFACE,
                   " - Total Violations: Rate=%d, Latency=%d, Loop=%d",
                   health.total_rate_violations, health.total_latency_violations,
                   health.total_loop_delay_violations);

        // Check certification status
        if (health.overall_compliant) {
            AP_LOG_INFO(Subsystem::SENSOR_INTERFACE,
                       "DO-178C DAL A Timing Requirements: PASS");
        } else {
            AP_LOG_CRITICAL(Subsystem::SENSOR_INTERFACE,
                           "DO-178C DAL A Timing Requirements: FAIL - Not compliant for certification");
        }
    } else {
        AP_LOG_ERROR(Subsystem::SENSOR_INTERFACE,
                    "Failed to generate sensor timing compliance report");
    }

    return report_generated;
}

std::unordered_map<std::string, SensorTimingValidation::SensorTimingStatistics>
SensorInterface::getSensorTimingStats() const {
    auto& sensor_timing_validator = SensorTimingValidation::getInstance();
    std::unordered_map<std::string, SensorTimingValidation::SensorTimingStatistics> stats;

    for (const auto& sensor : getRegisteredSensorSources()) {
        stats.emplace(sensor.source_id, sensor_timing_validator.getSensorStatistics(sensor.source_id));
    }

    return stats;
}

bool SensorInterface::isSensorTimingCompliant() const {
    auto& sensor_timing_validator = SensorTimingValidation::getInstance();

    // Check overall system compliance
    bool system_compliant = sensor_timing_validator.isSystemCompliant();

    if (!system_compliant) {
        AP_LOG_WARNING(Subsystem::SENSOR_INTERFACE,
                      "Sensor timing not compliant with DO-178C requirements");

        // Get recent violations for diagnostics
        auto violations = sensor_timing_validator.getRecentViolations("", 10);
        for (const auto& violation : violations) {
            const char* unit = violation.violation_type == "rate" ? "Hz" : "ms";
            AP_LOG_WARNING_FMT(Subsystem::SENSOR_INTERFACE,
                               "Recent timing violation for %s %s %.2f %s (required %.2f %s)",
                               violation.sensor_id.c_str(), violation.violation_type.c_str(),
                               violation.measured_value, unit, violation.required_value, unit);
        }
    }

    // Also check our internal timing compliance
    std::lock_guard<std::mutex> lock(mutex_);
    const auto now = std::chrono::steady_clock::now();
    const bool internal_compliant = performance_metrics_.timing_compliance &&
                             isCurrentValidatedRateCompliantLocked(now) &&
                             getCurrentValidatedRateHzLocked(now) >= MIN_UPDATE_RATE_HZ &&
                             latency_monitor_.latency_compliant;

    return system_compliant && internal_compliant;
}

// ==================== Cross-Sensor Validation Implementation ====================

// Sensor adapter class to bridge ap::Sensor to autopilot::Sensor interface
class SensorInterface::SensorAdapter : public autopilot::Sensor {
public:
    SensorAdapter(ap::Sensor* sensor, const std::string& type, double delivery_rate)
        : sensor_(sensor), type_(type), delivery_rate_(delivery_rate) {}

    StatusCode initialize() override {
        return sensor_->initialize();
    }

    StatusCode read() override {
        return sensor_->read();
    }

    bool isValid() const override {
        return sensor_->isValid();
    }

    std::string getName() const override {
        return sensor_->getName();
    }

    std::chrono::steady_clock::time_point getLastUpdateTime() const override {
        return sensor_->getLastUpdateTime();
    }

    std::string getType() const override {
        return type_;
    }

    autopilot::SensorData getSensorData() const override {
        autopilot::SensorData data;
        data.timestamp = sensor_->getLastUpdateTime();
        data.valid = sensor_->isValid();

        // Extract value based on sensor type
        if (auto airData = dynamic_cast<AirDataSensor*>(sensor_)) {
            if (type_ == "airspeed") {
                data.value = airData->getAirspeed();
            } else if (type_ == "altitude") {
                data.value = airData->getAltitude();
            } else if (type_ == "aoa") {
                data.value = airData->getAngleOfAttack();
            }
        } else if (auto inertial = dynamic_cast<InertialSensor*>(sensor_)) {
            auto attitude = inertial->getAttitude();
            if (type_ == "pitch") {
                data.value = attitude.pitch;
            } else if (type_ == "roll") {
                data.value = attitude.roll;
            } else if (type_ == "yaw") {
                data.value = attitude.yaw;
            }
        }

        // Signal quality and noise level would need to be extracted from sensor specific interfaces
        data.signalQuality = data.valid ? 0.9 : 0.0;
        data.noiseLevel = 0.01;
        data.updateRate = data.valid && freshRateMeasurement(
            data.timestamp, std::chrono::steady_clock::now()) ? delivery_rate_ : 0.0;

        return data;
    }

private:
    ap::Sensor* sensor_;
    std::string type_;
    double delivery_rate_;
};

class SensorInterface::SensorDataAdapter : public autopilot::Sensor {
public:
    SensorDataAdapter(
        std::string name,
        std::string type,
        autopilot::SensorData data)
        : name_(std::move(name)),
          type_(std::move(type)),
          data_(std::move(data)) {}

    StatusCode initialize() override {
        return StatusCode::OK;
    }

    StatusCode read() override {
        return StatusCode::OK;
    }

    bool isValid() const override {
        return data_.valid;
    }

    std::string getName() const override {
        return name_;
    }

    std::string getType() const override {
        return type_;
    }

    std::chrono::steady_clock::time_point getLastUpdateTime() const override {
        return data_.timestamp;
    }

    autopilot::SensorData getSensorData() const override {
        return data_;
    }

private:
    std::string name_;
    std::string type_;
    autopilot::SensorData data_;
};

std::shared_ptr<SensorInterface::SensorAdapter>
SensorInterface::createSensorAdapter(Sensor* sensor) const {
    // Determine sensor type
    std::string type = "unknown";
    if (dynamic_cast<AirDataSensor*>(sensor)) {
        type = "airspeed";
    } else if (dynamic_cast<InertialSensor*>(sensor)) {
        type = "pitch";
    } else if (dynamic_cast<WeatherRadarSensor*>(sensor)) {
        type = "weather";
    } else if (dynamic_cast<RadioAltimeterSensor*>(sensor)) {
        type = "radio_alt";
    } else if (dynamic_cast<WindshearDetectionSensor*>(sensor)) {
        type = "windshear";
    }

    return std::make_shared<SensorAdapter>(
        sensor, type, getCurrentValidatedRateHzLocked(std::chrono::steady_clock::now()));
}

std::vector<std::shared_ptr<autopilot::Sensor>>
SensorInterface::createCurrentSensorDataAdapters(const SensorData* source_data) const {
    std::vector<std::shared_ptr<autopilot::Sensor>> adapters;
    const SensorData& source = source_data ? *source_data : current_sensor_data_;
    const double update_rate = getCurrentValidatedRateHzLocked(std::chrono::steady_clock::now());

    const auto add_adapter = [&](const char* name,
                                 const char* type,
                                 bool valid,
                                 double value) {
        if (!valid || !std::isfinite(value)) {
            return;
        }

        autopilot::SensorData data;
        data.timestamp = source.timestamp;
        data.valid = true;
        data.value = value;
        data.signalQuality = source.signalQuality;
        data.noiseLevel = source.noiseLevel;
        data.updateRate = update_rate;
        adapters.push_back(std::make_shared<SensorDataAdapter>(
            name, type, std::move(data)));
    };

    add_adapter("FUSED_AIRSPEED", "airspeed", source.airspeed_valid,
                source.state.airspeed);
    add_adapter("FUSED_ALTITUDE", "altitude", source.altitude_valid,
                source.state.altitude);
    add_adapter("FUSED_PITCH", "pitch", source.attitude_valid,
                source.state.attitude.pitch);
    add_adapter("FUSED_ROLL", "roll", source.attitude_valid,
                source.state.attitude.roll);
    add_adapter("FUSED_YAW", "yaw", source.attitude_valid,
                source.state.attitude.yaw);
    add_adapter("FUSED_AOA", "aoa", source.aoa_valid,
                source.state.angle_of_attack);
    add_adapter("FUSED_PITCH_RATE", "pitch_rate", source.rates_valid,
                source.state.pitch_rate);
    add_adapter("FUSED_ROLL_RATE", "roll_rate", source.rates_valid,
                source.state.roll_rate);
    add_adapter("FUSED_YAW_RATE", "yaw_rate", source.rates_valid,
                source.state.yaw_rate);
    add_adapter("FUSED_LATITUDE", "latitude", source.gps_valid,
                source.state.position.latitude);
    add_adapter("FUSED_LONGITUDE", "longitude", source.gps_valid,
                source.state.position.longitude);

    return adapters;
}

void SensorInterface::runCrossSensorValidation(const SensorData& sensor_data) {
    bool validation_enabled = false;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        validation_enabled = cross_sensor_validator_ || correlation_framework_ ||
                             anomaly_engine_ || health_prediction_system_;
    }

    if (!validation_enabled) {
        return;
    }

    const auto flight_phase = validationFlightPhase(sensor_data);
    const auto result = performCrossSensorValidation(flight_phase, &sensor_data);
    for (const auto& alert : result.criticalAlerts) {
        AP_LOG_CRITICAL_FMT(Subsystem::SENSOR_INTERFACE,
                            "Cross sensor validation alert: %s", alert.c_str());
    }

    if (!result.allValidationsPassed) {
        std::lock_guard<std::mutex> lock(mutex_);
        sensor_fault_status_ |= FAULT_DATA_QUALITY;
    }
}

bool SensorInterface::validateCandidateCrossSensorData(
    const SensorData& sensor_data) const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!cross_sensor_validator_ ||
        !cross_sensor_config_.enableCrossSensorReasonableness) {
        return true;
    }

    const auto flight_phase = validationFlightPhase(sensor_data);
    return cross_sensor_validator_->validateCandidateData(
        sensor_data, flight_phase).passed;
}

StatusCode SensorInterface::initializeCrossSensorValidation() {
    return initializeCrossSensorValidation(CrossSensorValidationConfig{});
}

StatusCode SensorInterface::initializeCrossSensorValidation(const CrossSensorValidationConfig& config) {
    std::lock_guard<std::mutex> lock(mutex_);

    try {
        if (config.crossValidationFrequency == 0 ||
            config.correlationUpdateFrequency == 0 ||
            config.anomalyCheckFrequency == 0 ||
            config.healthAssessmentFrequency == 0) {
            return StatusCode::ERROR_INVALID_PARAMETER;
        }

        // Store configuration
        cross_sensor_config_ = config;

        cross_sensor_validator_.reset();
        correlation_framework_.reset();
        anomaly_engine_.reset();
        health_prediction_system_.reset();
        crossValidationHistory_.clear();
        latestCrossSensorValidationResult_ =
            ComprehensiveCrossSensorValidationResult{};
        crossValidationUpdateCounter_ = 0;
        correlationUpdateCounter_ = 0;
        anomalyUpdateCounter_ = 0;
        healthUpdateCounter_ = 0;

        // Initialize validation components
        if (config.enableCrossSensorReasonableness) {
            cross_sensor_validator_ = std::make_unique<autopilot::CrossSensorReasonablenessValidator>();
        }

        if (config.enableCorrelationAnalysis) {
            correlation_framework_ = std::make_unique<autopilot::MultiSensorCorrelationFramework>();
        }

        if (config.enableAnomalyDetection) {
            anomaly_engine_ = std::make_unique<autopilot::SensorAnomalyDetectionEngine>();
        }

        if (config.enableHealthPrediction) {
            health_prediction_system_ = std::make_shared<autopilot::SensorHealthPredictionSystem>();
        }

        std::cout << "Cross-sensor validation initialized with features: "
                  << "Reasonableness=" << config.enableCrossSensorReasonableness
                  << ", Correlation=" << config.enableCorrelationAnalysis
                  << ", Anomaly=" << config.enableAnomalyDetection
                  << ", Health=" << config.enableHealthPrediction << std::endl;

        return StatusCode::SUCCESS;
    } catch (const std::exception& e) {
        std::cerr << "Failed to initialize cross-sensor validation: " << e.what() << std::endl;
        return StatusCode::ERROR_GENERAL;
    }
}

StatusCode SensorInterface::setSensorHealthReportCallback(
    SensorHealthReportCallback callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (callback && !health_prediction_system_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    sensor_health_report_callback_ = std::move(callback);
    return StatusCode::SUCCESS;
}

std::shared_ptr<autopilot::SensorHealthPredictionSystem>
SensorInterface::getSensorHealthPredictionSystem() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return health_prediction_system_;
}

SensorInterface::ComprehensiveCrossSensorValidationResult
SensorInterface::performCrossSensorValidation(
    autopilot::FlightPhase flightPhase,
    const SensorData* candidate_data) {
    std::unique_lock<std::mutex> lock(mutex_);
    const SensorHealthReportCallback health_report_callback =
        sensor_health_report_callback_;

    ComprehensiveCrossSensorValidationResult result;
    result.timestamp = std::chrono::steady_clock::now();

    // Convert sensors to shared_ptr format
    auto sharedSensors = getAllSensorsAsSharedPtrsLocked();
    auto anomalySensors = createCurrentSensorDataAdapters(candidate_data);
    if (anomalySensors.empty()) {
        anomalySensors = sharedSensors;
    }

    // Perform cross-sensor reasonableness validation
    if (cross_sensor_validator_ && cross_sensor_config_.enableCrossSensorReasonableness) {
        if (shouldRunValidation(crossValidationUpdateCounter_, cross_sensor_config_.crossValidationFrequency)) {
            result.crossSensorResult = candidate_data
                ? cross_sensor_validator_->validateCandidateData(*candidate_data, flightPhase)
                : cross_sensor_validator_->validateCrossSensorConsistency(
                      sharedSensors, flightPhase);

            if (!result.crossSensorResult.passed) {
                result.allValidationsPassed = false;
                result.criticalAlerts.push_back("Cross-sensor physics validation failed: " +
                                              result.crossSensorResult.failureReason);
            }

            result.overallConfidence *= result.crossSensorResult.confidenceScore;
        }
    }

    // Update sensor correlations
    if (correlation_framework_ && cross_sensor_config_.enableCorrelationAnalysis) {
        if (shouldRunValidation(correlationUpdateCounter_, cross_sensor_config_.correlationUpdateFrequency)) {
            for (size_t i = 0; i < sharedSensors.size(); ++i) {
                for (size_t j = i + 1; j < sharedSensors.size(); ++j) {
                    auto corrResult = correlation_framework_->analyzeSensorPair(
                        sharedSensors[i], sharedSensors[j]);

                    std::string pairKey = sharedSensors[i]->getName() + "_" + sharedSensors[j]->getName();
                    result.correlationResults[pairKey] = corrResult;

                    if (corrResult.correlationCoefficient < cross_sensor_config_.correlationAlertThreshold) {
                        result.warnings.push_back("Low correlation between " + pairKey +
                                                ": " + std::to_string(corrResult.correlationCoefficient));
                    }
                }
            }
        }
    }

    // Detect anomalies
    if (anomaly_engine_ && cross_sensor_config_.enableAnomalyDetection) {
        if (shouldRunValidation(anomalyUpdateCounter_, cross_sensor_config_.anomalyCheckFrequency)) {
            for (const auto& sensor : anomalySensors) {
                auto anomalyResult = anomaly_engine_->detectAnomaly(sensor, anomalySensors);
                result.anomalyResults[sensor->getName()] = anomalyResult;

                if (anomalyResult.isAnomaly && anomalyResult.anomalyScore > cross_sensor_config_.anomalyAlertThreshold) {
                    result.warnings.push_back("Anomaly detected in " + sensor->getName() +
                                            ": " + anomalyResult.anomalyType);
                }
            }
        }
    }

    // Assess sensor health
    if (health_prediction_system_ && cross_sensor_config_.enableHealthPrediction) {
        if (shouldRunValidation(healthUpdateCounter_, cross_sensor_config_.healthAssessmentFrequency)) {
            // Convert validation history
            std::vector<autopilot::CrossSensorReasonablenessValidator::ValidationResult> valHistory;
            for (const auto& hist : crossValidationHistory_) {
                valHistory.push_back(hist.crossSensorResult);
            }

            for (const auto& sensor : sharedSensors) {
                auto healthReport = health_prediction_system_->assessSensorHealth(sensor, valHistory);
                result.healthReports[sensor->getName()] = healthReport;

                if (healthReport.currentHealthScore < cross_sensor_config_.healthAlertThreshold) {
                    result.warnings.push_back("Sensor " + sensor->getName() +
                                            " health degraded: " + std::to_string(healthReport.currentHealthScore));
                }

                if (healthReport.maintenanceRequired) {
                    result.maintenanceRecommendations.push_back(
                        sensor->getName() + ": " + healthReport.maintenanceUrgency);
                }
            }
        }
    }

    // Store result in history
    latestCrossSensorValidationResult_ = result;
    crossValidationHistory_.push_back(result);
    while (crossValidationHistory_.size() > MAX_CROSS_VALIDATION_HISTORY) {
        crossValidationHistory_.pop_front();
    }

    lock.unlock();

    if (health_report_callback) {
        for (const auto& [sensor_name, health_report] : result.healthReports) {
            try {
                const StatusCode status =
                    health_report_callback(sensor_name, health_report);
                if (status != StatusCode::SUCCESS) {
                    AP_LOG_WARNING_FMT(
                        Subsystem::SENSOR_INTERFACE,
                        "Sensor health report for %s was not delivered: %d",
                        sensor_name.c_str(), static_cast<int>(status));
                }
            } catch (const std::exception& error) {
                AP_LOG_ERROR_FMT(
                    Subsystem::SENSOR_INTERFACE,
                    "Sensor health report callback failed for %s: %s",
                    sensor_name.c_str(), error.what());
            } catch (...) {
                AP_LOG_ERROR_FMT(
                    Subsystem::SENSOR_INTERFACE,
                    "Sensor health report callback failed for %s",
                    sensor_name.c_str());
            }
        }
    }

    return result;
}

bool SensorInterface::isSensorCorrelationHealthy(
    const std::string& sensor1Name,
    const std::string& sensor2Name) const {

    std::lock_guard<std::mutex> lock(mutex_);

    if (!correlation_framework_) {
        return true; // Assume healthy if not initialized
    }

    std::string pairKey = sensor1Name + "_" + sensor2Name;
    std::string reversePairKey = sensor2Name + "_" + sensor1Name;

    // Check both orderings
    auto it = latestCrossSensorValidationResult_.correlationResults.find(pairKey);
    if (it == latestCrossSensorValidationResult_.correlationResults.end()) {
        it = latestCrossSensorValidationResult_.correlationResults.find(reversePairKey);
    }

    if (it != latestCrossSensorValidationResult_.correlationResults.end()) {
        return it->second.correlationCoefficient >= cross_sensor_config_.correlationAlertThreshold;
    }

    return true; // Assume healthy if no data
}

std::vector<autopilot::SensorAnomalyDetectionEngine::AnomalyResult>
SensorInterface::getSensorAnomalyHistory(const std::string& sensorName, size_t maxCount) const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::vector<autopilot::SensorAnomalyDetectionEngine::AnomalyResult> history;

    // Extract from validation history
    for (auto it = crossValidationHistory_.rbegin();
         it != crossValidationHistory_.rend() && history.size() < maxCount; ++it) {
        auto anomalyIt = it->anomalyResults.find(sensorName);
        if (anomalyIt != it->anomalyResults.end()) {
            history.push_back(anomalyIt->second);
        }
    }

    return history;
}

std::optional<autopilot::SensorHealthPredictionSystem::HealthReport>
SensorInterface::getSensorHealthPrediction(const std::string& sensorName) const {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = latestCrossSensorValidationResult_.healthReports.find(sensorName);
    if (it != latestCrossSensorValidationResult_.healthReports.end()) {
        return it->second;
    }

    return std::nullopt;
}

void SensorInterface::trainAnomalyModels(
    const std::string& sensorName,
    const std::vector<double>& trainingData) {

    std::lock_guard<std::mutex> lock(mutex_);

    if (!anomaly_engine_) {
        return;
    }

    // Find the sensor
    std::shared_ptr<autopilot::Sensor> targetSensor;
    auto sharedSensors = getAllSensorsAsSharedPtrsLocked();

    for (const auto& sensor : sharedSensors) {
        if (sensor->getName() == sensorName) {
            targetSensor = sensor;
            break;
        }
    }

    if (!targetSensor) {
        const auto currentSensors = createCurrentSensorDataAdapters();
        for (const auto& sensor : currentSensors) {
            if (sensor->getName() == sensorName) {
                targetSensor = sensor;
                break;
            }
        }
    }

    if (targetSensor) {
        anomaly_engine_->trainModels(targetSensor, trainingData);
    }
}

void SensorInterface::addExpectedSensorRelationship(
    const autopilot::MultiSensorCorrelationFramework::ExpectedRelationship& relationship) {

    std::lock_guard<std::mutex> lock(mutex_);

    if (correlation_framework_) {
        correlation_framework_->addExpectedRelationship(relationship);
    }
}

void SensorInterface::setPhysicsValidationEnabled(
    autopilot::CrossSensorReasonablenessValidator::PhysicsRelationship relationship,
    bool enabled) {

    std::lock_guard<std::mutex> lock(mutex_);

    if (cross_sensor_validator_) {
        cross_sensor_validator_->setPhysicsRelationshipEnabled(relationship, enabled);
    }
}

std::string SensorInterface::generateCrossSensorValidationReport() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::stringstream report;
    report << "=== Cross-Sensor Validation Report ===" << std::endl;
    report << "Generated: " << std::chrono::system_clock::now().time_since_epoch().count() << std::endl;

    if (cross_sensor_validator_) {
        report << std::endl << cross_sensor_validator_->generateValidationReport();
    }

    if (correlation_framework_) {
        report << std::endl << correlation_framework_->generateCorrelationReport();
    }

    if (anomaly_engine_) {
        report << std::endl << anomaly_engine_->generateAnomalyReport();
    }

    if (health_prediction_system_) {
        report << std::endl << health_prediction_system_->generateHealthReport();
    }

    return report.str();
}

std::vector<std::shared_ptr<autopilot::Sensor>>
SensorInterface::getAllSensorsAsSharedPtrs() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return getAllSensorsAsSharedPtrsLocked();
}

std::vector<std::shared_ptr<autopilot::Sensor>>
SensorInterface::getAllSensorsAsSharedPtrsLocked() const {
    std::vector<std::shared_ptr<autopilot::Sensor>> sharedSensors;

    // Convert air data sensors
    for (const auto& sensor : air_data_sensors_) {
        if (sensor && sensor->isValid()) {
            sharedSensors.push_back(createSensorAdapter(sensor.get()));
        }
    }

    // Convert inertial sensors
    for (const auto& sensor : inertial_sensors_) {
        if (sensor && sensor->isValid()) {
            sharedSensors.push_back(createSensorAdapter(sensor.get()));
        }
    }

    // Convert weather radar sensors
    for (const auto& sensor : weather_radar_sensors_) {
        if (sensor && sensor->isValid()) {
            sharedSensors.push_back(createSensorAdapter(sensor.get()));
        }
    }

    // Convert radio altimeter sensors
    for (const auto& sensor : radio_altimeter_sensors_) {
        if (sensor && sensor->isValid()) {
            sharedSensors.push_back(createSensorAdapter(sensor.get()));
        }
    }

    // Convert windshear detection sensors
    for (const auto& sensor : windshear_detection_sensors_) {
        if (sensor && sensor->isValid()) {
            sharedSensors.push_back(createSensorAdapter(sensor.get()));
        }
    }

    return sharedSensors;
}

} // namespace ap
