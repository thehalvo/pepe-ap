#include "flight_envelope_protection.h"
#include "fep_performance_metrics.h"
#include "fep_safety_allocation.h"
#include "fep_flight_data_logger.h"
#include "timing_validation.h"
#include "logger.h"
#include "certification.h"
#include "warning_system.h"
#include <memory>
#include <unordered_map>

namespace ap {

/**
 * @brief Enhanced Flight Envelope Protection with integrated performance metrics
 * 
 * This class demonstrates how to integrate the performance metrics system
 * with the existing FEP implementation to meet DO-178C DAL A requirements.
 * 
 * DAL: A (catastrophic failure condition)
 */
class EnhancedFEPWithMetrics : public FlightEnvelopeProtection {
public:
    /**
     * @brief Constructor
     * @param config Aircraft configuration
     * @param warning_system Optional pointer to warning system for envelope violation alerts
     */
    explicit EnhancedFEPWithMetrics(const AircraftConfiguration& config,
                                  WarningSystem* warning_system = nullptr)
        : aircraft_config_(config), warning_system_(warning_system) {
        
        // Create the base FEP with safety allocation
        base_fep_ = createSafetyAllocatedFEP(config);
        
        // Create performance metrics system
        metrics_collector_ = createFEPPerformanceCollector();
        performance_monitor_ = createFEPPerformanceMonitor(metrics_collector_);
        
        // Create our own warning system if none provided
        if (!warning_system_) {
            owned_warning_system_ = createWarningSystem();
            warning_system_ = owned_warning_system_.get();
        }
    }
    
    ~EnhancedFEPWithMetrics() override = default;
    
    /**
     * @brief Initialize the enhanced FEP system
     * @return Status code indicating success or failure
     */
    StatusCode initialize() override {
        AP_REQUIREMENT_TRACE("FEP-1.1", "Initialize continuous monitoring of speed, AoA, bank, and pitch angles");
        AP_REQUIREMENT_TRACE("FEP-3.1", "Initialize DAL A software for envelope protection with MC/DC coverage");
        
        // Initialize base FEP
        StatusCode status = base_fep_->initialize();
        if (status != StatusCode::OK) {
            Logger::getInstance().log(LogLevel::ERROR, "Failed to initialize base FEP");
            return status;
        }
        
        // Initialize performance metrics
        status = metrics_collector_->initialize();
        if (status != StatusCode::OK) {
            Logger::getInstance().log(LogLevel::ERROR, "Failed to initialize metrics collector");
            return status;
        }
        
        status = performance_monitor_->initialize();
        if (status != StatusCode::OK) {
            Logger::getInstance().log(LogLevel::ERROR, "Failed to initialize performance monitor");
            return status;
        }
        
        // Initialize warning system
        status = warning_system_->initialize();
        if (status != StatusCode::OK) {
            Logger::getInstance().log(LogLevel::ERROR, "Failed to initialize warning system");
            return status;
        }
        
        // Register envelope violation warnings
        status = registerEnvelopeViolationWarnings();
        if (status != StatusCode::OK) {
            Logger::getInstance().log(LogLevel::ERROR, "Failed to register envelope violation warnings");
            return status;
        }
        
        Logger::getInstance().log(LogLevel::INFO, "Enhanced FEP with metrics and warnings initialized successfully");
        return StatusCode::OK;
    }
    
    /**
     * @brief Update the FEP with current aircraft state
     * @param state Current aircraft state
     * @return Status code indicating success or failure
     */
    StatusCode update(const AircraftState& state) override {
        current_state_ = state;
        
        // Check for approaching limits and start monitoring if needed
        checkForLimitApproach(state);
        
        // Update base FEP
        StatusCode status = base_fep_->update(state);
        
        // Update warning system
        warning_system_->update(0.02); // Assume 50Hz update rate (20ms)
        
        // Check for envelope violations and trigger warnings
        checkAndActivateEnvelopeWarnings(state);
        
        // Record any limit violations
        recordLimitViolations(state);
        
        return status;
    }
    
    /**
     * @brief Apply FEP to control commands with performance monitoring
     * @param commands Original control commands
     * @return Protected control commands
     */
    ControlCommands protectCommands(const ControlCommands& commands) override {
        AP_REQUIREMENT_TRACE("FEP-2.1", "Detect envelope exceedance and override within 200ms");
        AP_REQUIREMENT_TRACE("FEP-1.2", "Override or limit autopilot control inputs for envelope protection");
        AP_REQUIREMENT_TRACE("FEP-2.2", "Limit pitch-up commands to maintain AoA below threshold with ±0.5° accuracy");
        AP_REQUIREMENT_TRACE("FEP-2.3", "Initiate nose-up pitch or limiting action when speed approaches 5 knots below VMO");
        
        // Start comprehensive timing validation per DO-178C Section 4.2 (≤ 200ms intervention)
        VALIDATE_FCC_TIMING("EnhancedFEPWithMetrics", "protectCommands");
        auto timingValidator = TimingValidation::getInstance().createValidator("EnhancedFEPWithMetrics", "protectCommands");
        
        auto start_time = std::chrono::steady_clock::now();
        timingValidator.recordPhase("envelope_protection_start");
        
        // Detect envelope exceedance with timing validation
        auto detection_start = std::chrono::steady_clock::now();
        bool envelopeExceeded = detectEnvelopeExceedance(current_state_);
        auto detection_time = std::chrono::steady_clock::now() - detection_start;
        double detectionTimeMs = std::chrono::duration<double, std::milli>(detection_time).count();
        
        timingValidator.recordPhase("envelope_detection_complete");
        timingValidator.recordMetric("detection_time_ms", detectionTimeMs);
        
        auto intervention_start = std::chrono::steady_clock::now();
        ControlCommands protected_commands = base_fep_->protectCommands(commands);
        
        // Apply VMO-5 knots overspeed prevention logic
        double vmo = aircraft_config_.max_operating_speed; // VMO from aircraft configuration
        protected_commands = applyVMOOverspeedPrevention(protected_commands, current_state_.airspeed, vmo);
        
        // Validate AoA accuracy for any AoA-related protections
        validateAoALimitProtection(protected_commands);
        
        auto intervention_time = std::chrono::steady_clock::now() - intervention_start;
        double interventionTimeMs = std::chrono::duration<double, std::milli>(intervention_time).count();
        
        timingValidator.recordPhase("envelope_protection_complete");
        timingValidator.recordMetric("intervention_time_ms", interventionTimeMs);
        
        // Check if any protection was applied
        bool protection_applied = isProtectionApplied(commands, protected_commands);
        
        if (protection_applied) {
            // Determine engagement type
            FEPEngagementType engagement_type = determineEngagementType(commands, protected_commands);

            // Start performance monitoring if not already active
            if (!performance_monitor_->isMonitoringActive()) {
                performance_monitor_->beginProtectionMonitoring(engagement_type, current_state_, commands);
            }

            // Record the control protection
            performance_monitor_->recordControlProtection(commands, protected_commands);

            // Record accuracy metrics with formal validation
            recordAccuracyMetrics();

            // DR-FEP-03: Record protection activation to Flight Data Recorder
            if (fdr_logger_ && fdr_logger_->isHealthy()) {
                // Find the limit being protected
                auto limits = base_fep_->getLimits();
                for (const auto& limit : limits) {
                    if (limit.exceeding || limit.approaching) {
                        fdr_logger_->recordProtectionActivation(
                            engagement_type,
                            current_state_,
                            commands,
                            limit.type,
                            limit.hard_limit,
                            limit.current_value);
                        break;
                    }
                }

                // Record control override details
                fdr_logger_->recordControlOverride(commands, protected_commands, current_state_);
            }
        }
        
        // Calculate total response time (detection + intervention)
        auto total_time = std::chrono::steady_clock::now() - start_time;
        double totalResponseTimeMs = std::chrono::duration<double, std::milli>(total_time).count();
        
        timingValidator.recordMetric("total_response_time_ms", totalResponseTimeMs);
        
        // Validate FEP intervention timing per DO-178C Section 4.2 (≤ 200ms)
        std::string envelopeParam = determineEnvelopeParameter(current_state_);
        VALIDATE_FEP_INTERVENTION(envelopeParam, detectionTimeMs, interventionTimeMs);
        
        // Formal certification validation for 200ms timing requirement
        validateCertificationTiming(detectionTimeMs, interventionTimeMs, totalResponseTimeMs, envelopeParam);
        
        // DR-FEP-03: Record timing compliance to FDR
        bool meets200msRequirement = (totalResponseTimeMs <= 200.0);
        if (fdr_logger_ && fdr_logger_->isHealthy() && protection_applied) {
            fdr_logger_->recordTimingCompliance(
                detectionTimeMs,
                interventionTimeMs,
                totalResponseTimeMs,
                meets200msRequirement);
        }

        if (totalResponseTimeMs > 200.0) {
            Logger::getInstance().log(LogLevel::ERROR,
                "CRITICAL: FEP intervention timing violation: " + std::to_string(totalResponseTimeMs) +
                "ms exceeds 200ms requirement (Section 4.2)");

            // Record formal certification violation
            recordCertificationViolation("FEP-1.2", "200ms intervention timing",
                                        totalResponseTimeMs, 200.0, envelopeParam);
        }

        if (detectionTimeMs > 50.0) {
            Logger::getInstance().log(LogLevel::WARNING,
                "FEP detection timing concern: " + std::to_string(detectionTimeMs) +
                "ms may be too slow for timely intervention");
        }
        
        // Update certification timing statistics
        updateCertificationTimingStatistics(detectionTimeMs, interventionTimeMs, totalResponseTimeMs);
        
        return protected_commands;
    }
    
    /**
     * @brief Enable or disable the FEP
     * @param enabled true to enable, false to disable
     */
    void setEnabled(bool enabled) override {
        base_fep_->setEnabled(enabled);
        
        if (!enabled && performance_monitor_->isMonitoringActive()) {
            // End monitoring if FEP is disabled
            performance_monitor_->endProtectionMonitoring();
        }
    }
    
    /**
     * @brief Check if the FEP is enabled
     * @return true if enabled, false if disabled
     */
    bool isEnabled() const override {
        return base_fep_->isEnabled();
    }
    
    /**
     * @brief Check if any protection is active
     * @return true if any protection is active, false otherwise
     */
    bool isProtectionActive() const override {
        return base_fep_->isProtectionActive() || performance_monitor_->isMonitoringActive();
    }
    
    /**
     * @brief Get all current envelope limits
     * @return Vector of envelope limits
     */
    std::vector<EnvelopeLimit> getLimits() const override {
        return base_fep_->getLimits();
    }
    
    /**
     * @brief Get performance metrics collector
     * @return Shared pointer to metrics collector
     */
    std::shared_ptr<FEPPerformanceMetricsCollector> getMetricsCollector() const {
        return metrics_collector_;
    }
    
    /**
     * @brief Get performance monitor
     * @return Reference to performance monitor
     */
    const FEPPerformanceMonitor& getPerformanceMonitor() const {
        return *performance_monitor_;
    }

    /**
     * @brief Set Flight Data Recorder interface for persistent logging per DR-FEP-03
     * @param fdr_interface Shared pointer to Flight Data Recorder interface
     * @return Status code indicating success or failure
     */
    StatusCode setFlightDataRecorder(std::shared_ptr<FlightDataRecorderInterface> fdr_interface) {
        AP_REQUIREMENT_TRACE("DR-FEP-03", "Log all protection activations with timestamps and aircraft state");

        if (!fdr_interface) {
            Logger::getInstance().log(LogLevel::ERROR,
                "DR-FEP-03: Cannot set null FDR interface");
            return StatusCode::INVALID_PARAMETER;
        }

        // Create FDR logger with provided interface
        fdr_logger_ = createFEPFlightDataLogger(fdr_interface);
        if (!fdr_logger_) {
            Logger::getInstance().log(LogLevel::ERROR,
                "DR-FEP-03: Failed to create FEP Flight Data Logger");
            return StatusCode::INITIALIZATION_FAILED;
        }

        // Initialize with default configuration
        FEPFlightDataLoggerConfig fdr_config;
        fdr_config.enable_activation_logging = true;
        fdr_config.enable_parameter_logging = true;
        fdr_config.enable_aircraft_state_logging = true;
        fdr_config.enable_certification_logging = true;
        fdr_config.enable_timing_logging = true;

        StatusCode status = fdr_logger_->initialize(fdr_config);
        if (status != StatusCode::OK) {
            Logger::getInstance().log(LogLevel::ERROR,
                "DR-FEP-03: Failed to initialize FEP Flight Data Logger");
            fdr_logger_.reset();
            return status;
        }

        Logger::getInstance().log(LogLevel::INFO,
            "DR-FEP-03: FEP Flight Data Logger initialized for persistent activation logging");

        return StatusCode::OK;
    }

    /**
     * @brief Check if FDR logger is available and healthy
     * @return true if FDR logger is available and recording
     */
    bool isFDRLoggingEnabled() const {
        return fdr_logger_ && fdr_logger_->isHealthy();
    }

    /**
     * @brief Get FDR logging compliance report per DR-FEP-03
     * @return Compliance report string
     */
    std::string getFDRComplianceReport() const {
        if (!fdr_logger_) {
            return "FDR logging not configured";
        }
        return fdr_logger_->generateComplianceReport();
    }

    /**
     * @brief Check if system meets all performance requirements
     * @return true if all requirements are met, false otherwise
     */
    bool meetsPerformanceRequirements() const {
        return metrics_collector_->meetsPerformanceRequirements() &&
               performance_monitor_->checkComplianceStatus() &&
               isCertificationCompliant();
    }
    
    /**
     * @brief Generate comprehensive performance and compliance report
     * @return String containing detailed report
     */
    std::string generateComprehensiveReport() const {
        std::ostringstream report;
        
        report << "========== ENHANCED FEP COMPREHENSIVE REPORT ==========\n\n";
        
        // Performance metrics report
        report << metrics_collector_->generatePerformanceReport();
        report << "\n";
        
        // Certification compliance report
        report << metrics_collector_->generateCertificationReport();
        report << "\n";
        
        // Formal certification timing report
        report << generateCertificationTimingReport();
        report << "\n";
        
        // Safety allocation report
        if (auto safety_fep = std::dynamic_pointer_cast<SafetyAllocatedFEP>(base_fep_)) {
            report << safety_fep->getSafetyManager().generateComplianceReport();
        }
        
        report << "\n========== END COMPREHENSIVE REPORT ==========\n";
        
        return report.str();
    }
    
    /**
     * @brief Export certification data for regulatory submission
     * @param filename Output filename for certification data
     * @return Status code indicating success or failure
     */
    StatusCode exportCertificationData(const std::string& filename) const {
        std::lock_guard<std::mutex> lock(certification_mutex_);
        
        try {
            std::ofstream cert_file(filename);
            if (!cert_file.is_open()) {
                Logger::getInstance().log(LogLevel::ERROR, 
                    "Failed to open certification export file: " + filename);
                return StatusCode::FILE_ERROR;
            }
            
            // Write comprehensive certification report
            cert_file << generateCertificationTimingReport();
            
            // Write detailed timing data in CSV format
            cert_file << "\n\nDETAILED TIMING DATA (CSV Format):\n";
            cert_file << "Timestamp,Requirement,Parameter,Detection_ms,Intervention_ms,Total_ms,Required_ms,Compliant\n";
            
            for (const auto& record : certification_timing_log_) {
                cert_file << record.timestamp.time_since_epoch().count() << ",";
                cert_file << record.requirement_id << ",";
                cert_file << record.envelope_parameter << ",";
                cert_file << record.detection_time_ms << ",";
                cert_file << record.intervention_time_ms << ",";
                cert_file << record.total_time_ms << ",";
                cert_file << record.required_max_time_ms << ",";
                cert_file << (record.compliant ? "TRUE" : "FALSE") << "\n";
            }
            
            cert_file.close();
            
            Logger::getInstance().log(LogLevel::INFO, 
                "Certification data exported to: " + filename);
            return StatusCode::OK;
            
        } catch (const std::exception& e) {
            Logger::getInstance().log(LogLevel::ERROR, 
                "Exception during certification export: " + std::string(e.what()));
            return StatusCode::INTERNAL_ERROR;
        }
    }
    
    /**
     * @brief Perform comprehensive system self-test
     * @return Status code indicating test results
     */
    StatusCode performComprehensiveSelfTest() {
        Logger::getInstance().log(LogLevel::INFO, "Performing comprehensive FEP self-test");
        
        // Test base FEP
        if (auto safety_fep = std::dynamic_pointer_cast<SafetyAllocatedFEP>(base_fep_)) {
            StatusCode status = safety_fep->performSafetyTest();
            if (status != StatusCode::OK) {
                Logger::getInstance().log(LogLevel::ERROR, "Base FEP safety test failed");
                return status;
            }
        }
        
        // Test performance metrics system
        // Create a test engagement to verify metrics collection
        AircraftState test_state = current_state_;
        test_state.angle_of_attack = 16.0; // Above typical limit
        
        ControlCommands test_commands = {};
        test_commands.elevator = 0.2;
        
        uint64_t test_event = metrics_collector_->startEngagementTracking(
            FEPEngagementType::AOA_PROTECTION, test_state, test_commands);
        
        // Test timing compliance
        auto start_time = std::chrono::steady_clock::now();
        
        metrics_collector_->updateEngagementPhase(test_event, EngagementPhase::WARNING, test_state);
        metrics_collector_->recordLimitViolation(test_event, LimitType::MAX_AOA, 16.0, 15.0);
        
        ControlCommands protected_commands = test_commands;
        protected_commands.elevator = -0.1; // Protective action
        metrics_collector_->recordControlOverride(test_event, protected_commands);
        
        metrics_collector_->updateEngagementPhase(test_event, EngagementPhase::RECOVERY, test_state);
        metrics_collector_->completeEngagement(test_event, true, "Self-test engagement");
        
        auto end_time = std::chrono::steady_clock::now();
        auto duration_ms = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time).count();
        
        if (duration_ms > 200) {
            Logger::getInstance().log(LogLevel::ERROR, 
                "Self-test timing violation: " + std::to_string(duration_ms) + "ms");
            return StatusCode::SELF_TEST_FAILED;
        }
        
        // Verify metrics were properly recorded
        FEPEngagementEvent test_event_data = metrics_collector_->getEngagementEvent(test_event);
        if (!test_event_data.engagement_successful) {
            Logger::getInstance().log(LogLevel::ERROR, "Self-test engagement not recorded as successful");
            return StatusCode::SELF_TEST_FAILED;
        }
        
        // Check compliance status
        if (!meetsPerformanceRequirements()) {
            Logger::getInstance().log(LogLevel::ERROR, "System does not meet performance requirements");
            return StatusCode::SELF_TEST_FAILED;
        }
        
        Logger::getInstance().log(LogLevel::INFO, "Comprehensive FEP self-test passed");
        return StatusCode::OK;
    }

private:
    /**
     * @brief Check for aircraft approaching envelope limits
     * @param state Current aircraft state
     */
    void checkForLimitApproach(const AircraftState& state) {
        auto limits = base_fep_->getLimits();
        
        for (const auto& limit : limits) {
            if (limit.approaching && !performance_monitor_->isMonitoringActive()) {
                // Start monitoring when approaching any limit
                FEPEngagementType engagement_type = mapLimitToEngagementType(limit.type);
                ControlCommands current_commands = {}; // Would get from flight control system
                performance_monitor_->beginProtectionMonitoring(engagement_type, state, current_commands);
                
                performance_monitor_->recordLimitApproach(limit.type, limit.current_value, limit.soft_limit);
                break; // Only start one monitoring session at a time
            }
        }
    }
    
    /**
     * @brief Record any limit violations detected
     * @param state Current aircraft state
     */
    void recordLimitViolations(const AircraftState& state) {
        if (!performance_monitor_->isMonitoringActive()) {
            return;
        }

        auto limits = base_fep_->getLimits();

        for (const auto& limit : limits) {
            if (limit.exceeding) {
                performance_monitor_->recordLimitViolation(
                    limit.type, limit.current_value, limit.hard_limit);

                // DR-FEP-03: Record limit violation to Flight Data Recorder
                if (fdr_logger_ && fdr_logger_->isHealthy()) {
                    fdr_logger_->recordLimitViolation(
                        limit.type,
                        limit.hard_limit,
                        limit.current_value,
                        state);
                }
            }
        }
    }
    
    /**
     * @brief Check if protection was applied to control commands
     * @param original Original commands
     * @param protected Protected commands
     * @return true if protection was applied, false otherwise
     */
    bool isProtectionApplied(const ControlCommands& original, const ControlCommands& protected) const {
        const double threshold = 0.001; // Small threshold for floating point comparison
        
        return (std::abs(original.elevator - protected.elevator) > threshold) ||
               (std::abs(original.aileron - protected.aileron) > threshold) ||
               (std::abs(original.rudder - protected.rudder) > threshold);
    }
    
    /**
     * @brief Determine the type of FEP engagement based on control changes
     * @param original Original commands
     * @param protected Protected commands
     * @return FEP engagement type
     */
    FEPEngagementType determineEngagementType(const ControlCommands& original, const ControlCommands& protected) const {
        // Determine based on which control surface had the largest change
        double elevator_change = std::abs(original.elevator - protected.elevator);
        double aileron_change = std::abs(original.aileron - protected.aileron);
        double rudder_change = std::abs(original.rudder - protected.rudder);
        
        if (elevator_change > aileron_change && elevator_change > rudder_change) {
            // Elevator change suggests pitch or AoA protection
            if (protected.elevator < original.elevator) {
                return FEPEngagementType::AOA_PROTECTION; // Nose down for AoA protection
            } else {
                return FEPEngagementType::AIRSPEED_PROTECTION; // Nose up for speed protection
            }
        } else if (aileron_change > rudder_change) {
            return FEPEngagementType::BANK_ANGLE_PROTECTION;
        } else {
            return FEPEngagementType::LOAD_FACTOR_PROTECTION; // Default for rudder changes
        }
    }
    
    /**
     * @brief Map limit type to engagement type
     * @param limit_type Envelope limit type
     * @return Corresponding engagement type
     */
    FEPEngagementType mapLimitToEngagementType(LimitType limit_type) const {
        switch (limit_type) {
            case LimitType::MIN_SPEED:
            case LimitType::MAX_SPEED:
                return FEPEngagementType::AIRSPEED_PROTECTION;
            case LimitType::MAX_AOA:
            case LimitType::MIN_AOA:
                return FEPEngagementType::AOA_PROTECTION;
            case LimitType::MAX_BANK_ANGLE:
                return FEPEngagementType::BANK_ANGLE_PROTECTION;
            case LimitType::MAX_PITCH_UP:
            case LimitType::MAX_PITCH_DOWN:
                return FEPEngagementType::PITCH_ANGLE_PROTECTION;
            case LimitType::MAX_LOAD_FACTOR:
            case LimitType::MIN_LOAD_FACTOR:
                return FEPEngagementType::LOAD_FACTOR_PROTECTION;
            default:
                return FEPEngagementType::AOA_PROTECTION; // Default fallback
        }
    }
    
    /**
     * @brief Register all envelope violation warnings with the warning system
     * @return Status code indicating success or failure
     */
    StatusCode registerEnvelopeViolationWarnings() {
        AP_REQUIREMENT_TRACE("FEP-4.1", "Provide alerts via visual or aural warnings for envelope violations");
        
        // Define warning configurations for each limit type
        std::vector<std::pair<LimitType, WarningConfig>> warning_configs = {
            {LimitType::MIN_SPEED, createSpeedWarningConfig("FEP_MIN_SPEED", "MINIMUM AIRSPEED VIOLATION", "amber")},
            {LimitType::MAX_SPEED, createSpeedWarningConfig("FEP_MAX_SPEED", "MAXIMUM AIRSPEED VIOLATION", "red")},
            {LimitType::MAX_AOA, createAoAWarningConfig("FEP_MAX_AOA", "HIGH ANGLE OF ATTACK", "red")},
            {LimitType::MIN_AOA, createAoAWarningConfig("FEP_MIN_AOA", "LOW ANGLE OF ATTACK", "amber")},
            {LimitType::MAX_BANK_ANGLE, createBankWarningConfig("FEP_MAX_BANK", "EXCESSIVE BANK ANGLE", "amber")},
            {LimitType::MAX_PITCH_UP, createPitchWarningConfig("FEP_MAX_PITCH_UP", "EXCESSIVE PITCH UP", "amber")},
            {LimitType::MAX_PITCH_DOWN, createPitchWarningConfig("FEP_MAX_PITCH_DOWN", "EXCESSIVE PITCH DOWN", "amber")},
            {LimitType::MAX_LOAD_FACTOR, createLoadFactorWarningConfig("FEP_MAX_G", "HIGH G-FORCE", "red")},
            {LimitType::MIN_LOAD_FACTOR, createLoadFactorWarningConfig("FEP_MIN_G", "NEGATIVE G-FORCE", "amber")}
        };
        
        // Register each warning configuration
        for (const auto& [limit_type, warning_config] : warning_configs) {
            StatusCode status = warning_system_->registerWarning(warning_config);
            if (status != StatusCode::OK) {
                Logger::getInstance().log(LogLevel::ERROR, 
                    "Failed to register warning for limit type: " + std::to_string(static_cast<int>(limit_type)));
                return status;
            }
            
            // Map limit type to warning ID for easy lookup
            limit_warning_ids_[limit_type] = warning_config.id;
            warning_active_state_[limit_type] = false;
            
            Logger::getInstance().log(LogLevel::INFO, 
                "Registered envelope violation warning: " + warning_config.id);
        }
        
        return StatusCode::OK;
    }
    
    /**
     * @brief Create speed violation warning configuration
     * @param id Warning identifier
     * @param message Warning message
     * @param color Visual color
     * @return Warning configuration
     */
    WarningConfig createSpeedWarningConfig(const std::string& id, const std::string& message, const std::string& color) {
        WarningConfig config;
        config.id = id;
        config.message = message;
        config.priority = (color == "red") ? WarningPriority::HIGH : WarningPriority::MEDIUM;
        config.type = WarningType::COMBINED;  // Both visual and aural per requirements
        config.repeatable = true;
        config.auto_reset = false;
        config.duration = std::chrono::milliseconds(0);  // Persistent until condition clears
        config.repeat_interval = std::chrono::milliseconds(3000);  // 3 second repeat
        config.display_delay = std::chrono::milliseconds(200);  // ≤200ms per FEP-2.1
        config.aural_delay = std::chrono::milliseconds(200);    // ≤200ms per FEP-2.1
        config.visual_intensity = 1.0;
        config.aural_intensity = 0.8;
        config.visual_color = color;
        config.aural_frequency_hz = (color == "red") ? 1000 : 800;  // Higher frequency for critical
        config.source = Subsystem::FLIGHT_ENVELOPE_PROTECTION;
        config.coordination = WarningCoordination::INDEPENDENT;
        config.dal_b_required = true;  // FEP is DAL A, warnings are DAL B
        return config;
    }
    
    /**
     * @brief Create angle of attack violation warning configuration
     * @param id Warning identifier
     * @param message Warning message
     * @param color Visual color
     * @return Warning configuration
     */
    WarningConfig createAoAWarningConfig(const std::string& id, const std::string& message, const std::string& color) {
        WarningConfig config;
        config.id = id;
        config.message = message;
        config.priority = WarningPriority::HIGH;  // AoA violations are always high priority
        config.type = WarningType::COMBINED;
        config.repeatable = true;
        config.auto_reset = false;
        config.duration = std::chrono::milliseconds(0);  // Persistent
        config.repeat_interval = std::chrono::milliseconds(2000);  // 2 second repeat for urgency
        config.display_delay = std::chrono::milliseconds(200);  // ≤200ms per FEP-2.1
        config.aural_delay = std::chrono::milliseconds(200);    // ≤200ms per FEP-2.1
        config.visual_intensity = 1.0;
        config.aural_intensity = 1.0;  // Maximum intensity for AoA warnings
        config.visual_color = color;
        config.aural_frequency_hz = 1200;  // High frequency for urgency
        config.source = Subsystem::FLIGHT_ENVELOPE_PROTECTION;
        config.coordination = WarningCoordination::MASTER;  // AoA warnings take precedence
        config.dal_b_required = true;
        return config;
    }
    
    /**
     * @brief Create bank angle violation warning configuration
     * @param id Warning identifier
     * @param message Warning message
     * @param color Visual color
     * @return Warning configuration
     */
    WarningConfig createBankWarningConfig(const std::string& id, const std::string& message, const std::string& color) {
        WarningConfig config;
        config.id = id;
        config.message = message;
        config.priority = WarningPriority::MEDIUM;
        config.type = WarningType::COMBINED;
        config.repeatable = true;
        config.auto_reset = false;
        config.duration = std::chrono::milliseconds(0);  // Persistent
        config.repeat_interval = std::chrono::milliseconds(4000);  // 4 second repeat
        config.display_delay = std::chrono::milliseconds(200);  // ≤200ms per FEP-2.1
        config.aural_delay = std::chrono::milliseconds(200);    // ≤200ms per FEP-2.1
        config.visual_intensity = 0.8;
        config.aural_intensity = 0.6;
        config.visual_color = color;
        config.aural_frequency_hz = 600;  // Lower frequency for bank warnings
        config.source = Subsystem::FLIGHT_ENVELOPE_PROTECTION;
        config.coordination = WarningCoordination::SLAVE;  // Defers to AoA warnings
        config.coordinates_with = {"FEP_MAX_AOA", "FEP_MIN_AOA"};
        config.dal_b_required = true;
        return config;
    }
    
    /**
     * @brief Create pitch angle violation warning configuration
     * @param id Warning identifier
     * @param message Warning message
     * @param color Visual color
     * @return Warning configuration
     */
    WarningConfig createPitchWarningConfig(const std::string& id, const std::string& message, const std::string& color) {
        WarningConfig config;
        config.id = id;
        config.message = message;
        config.priority = WarningPriority::MEDIUM;
        config.type = WarningType::COMBINED;
        config.repeatable = true;
        config.auto_reset = false;
        config.duration = std::chrono::milliseconds(0);  // Persistent
        config.repeat_interval = std::chrono::milliseconds(3500);  // 3.5 second repeat
        config.display_delay = std::chrono::milliseconds(200);  // ≤200ms per FEP-2.1
        config.aural_delay = std::chrono::milliseconds(200);    // ≤200ms per FEP-2.1
        config.visual_intensity = 0.8;
        config.aural_intensity = 0.7;
        config.visual_color = color;
        config.aural_frequency_hz = 700;  // Medium frequency for pitch warnings
        config.source = Subsystem::FLIGHT_ENVELOPE_PROTECTION;
        config.coordination = WarningCoordination::SLAVE;  // Defers to AoA warnings
        config.coordinates_with = {"FEP_MAX_AOA", "FEP_MIN_AOA"};
        config.dal_b_required = true;
        return config;
    }
    
    /**
     * @brief Create load factor violation warning configuration
     * @param id Warning identifier
     * @param message Warning message
     * @param color Visual color
     * @return Warning configuration
     */
    WarningConfig createLoadFactorWarningConfig(const std::string& id, const std::string& message, const std::string& color) {
        WarningConfig config;
        config.id = id;
        config.message = message;
        config.priority = (color == "red") ? WarningPriority::HIGH : WarningPriority::MEDIUM;
        config.type = WarningType::COMBINED;
        config.repeatable = true;
        config.auto_reset = false;
        config.duration = std::chrono::milliseconds(0);  // Persistent
        config.repeat_interval = std::chrono::milliseconds(2500);  // 2.5 second repeat
        config.display_delay = std::chrono::milliseconds(200);  // ≤200ms per FEP-2.1
        config.aural_delay = std::chrono::milliseconds(200);    // ≤200ms per FEP-2.1
        config.visual_intensity = 1.0;
        config.aural_intensity = (color == "red") ? 1.0 : 0.8;
        config.visual_color = color;
        config.aural_frequency_hz = (color == "red") ? 1100 : 650;  // Higher frequency for high G
        config.source = Subsystem::FLIGHT_ENVELOPE_PROTECTION;
        config.coordination = WarningCoordination::INDEPENDENT;
        config.dal_b_required = true;
        return config;
    }
    
    /**
     * @brief Check current aircraft state and activate/deactivate envelope warnings
     * @param state Current aircraft state
     */
    void checkAndActivateEnvelopeWarnings(const AircraftState& state) {
        AP_REQUIREMENT_TRACE("FEP-2.1", "Detect envelope exceedance and activate warnings within 200ms");
        
        auto start_time = std::chrono::steady_clock::now();
        
        // Get current envelope limits from base FEP
        auto limits = base_fep_->getLimits();
        
        for (const auto& limit : limits) {
            auto warning_id_it = limit_warning_ids_.find(limit.type);
            if (warning_id_it == limit_warning_ids_.end()) {
                continue;  // No warning configured for this limit type
            }
            
            const std::string& warning_id = warning_id_it->second;
            bool currently_active = warning_active_state_[limit.type];
            
            // Check if we need to activate warning (approaching soft limit or exceeding hard limit)
            bool should_activate = limit.approaching || limit.exceeding;
            
            if (should_activate && !currently_active) {
                // Activate warning with context information
                std::unordered_map<std::string, std::string> context;
                context["limit_type"] = std::to_string(static_cast<int>(limit.type));
                context["current_value"] = std::to_string(limit.current_value);
                context["soft_limit"] = std::to_string(limit.soft_limit);
                context["hard_limit"] = std::to_string(limit.hard_limit);
                context["approaching"] = limit.approaching ? "true" : "false";
                context["exceeding"] = limit.exceeding ? "true" : "false";
                context["limit_name"] = limit.name;
                
                StatusCode status = warning_system_->activateWarning(warning_id, context);
                if (status == StatusCode::OK) {
                    warning_active_state_[limit.type] = true;
                    
                    Logger::getInstance().log(LogLevel::WARNING,
                        "Envelope violation warning activated: " + warning_id + 
                        " (Current: " + std::to_string(limit.current_value) + 
                        ", Limit: " + std::to_string(limit.exceeding ? limit.hard_limit : limit.soft_limit) + ")");
                }
            } else if (!should_activate && currently_active) {
                // Deactivate warning - condition has cleared
                StatusCode status = warning_system_->deactivateWarning(warning_id);
                if (status == StatusCode::OK) {
                    warning_active_state_[limit.type] = false;

                    Logger::getInstance().log(LogLevel::INFO,
                        "Envelope violation warning deactivated: " + warning_id +
                        " (Current: " + std::to_string(limit.current_value) + ")");

                    // DR-FEP-03: Record protection deactivation to Flight Data Recorder
                    if (fdr_logger_ && fdr_logger_->isHealthy()) {
                        FEPEngagementType engagement_type = mapLimitToEngagementType(limit.type);

                        // Calculate recovery time if available from metrics
                        uint32_t recovery_time_ms = 0;
                        if (performance_monitor_->isMonitoringActive()) {
                            auto stats = performance_monitor_->getLatestStatistics();
                            recovery_time_ms = static_cast<uint32_t>(stats.average_recovery_time_ms);
                        }

                        fdr_logger_->recordProtectionDeactivation(
                            engagement_type,
                            state,
                            true,  // Successful recovery since warning cleared
                            recovery_time_ms);

                        // End performance monitoring when all limits clear
                        bool any_limit_active = false;
                        for (const auto& [lt, active] : warning_active_state_) {
                            if (active) {
                                any_limit_active = true;
                                break;
                            }
                        }

                        if (!any_limit_active && performance_monitor_->isMonitoringActive()) {
                            // Record complete engagement event to FDR
                            uint64_t event_id = performance_monitor_->getCurrentEventId();
                            if (event_id > 0) {
                                FEPEngagementEvent event = metrics_collector_->getEngagementEvent(event_id);
                                if (event.event_id > 0) {
                                    fdr_logger_->recordEngagementEvent(event);
                                }
                            }
                            performance_monitor_->endProtectionMonitoring();
                        }
                    }
                }
            }
        }
        
        // Validate warning activation timing per DO-178C Section 4.2 (≤ 200ms)
        auto total_time = std::chrono::steady_clock::now() - start_time;
        double totalWarningTimeMs = std::chrono::duration<double, std::milli>(total_time).count();
        
        if (totalWarningTimeMs > 200.0) {
            Logger::getInstance().log(LogLevel::ERROR,
                "CRITICAL: Envelope warning timing violation: " + std::to_string(totalWarningTimeMs) + 
                "ms exceeds 200ms requirement (Section 4.2)");
        }
    }
    
    /**
     * @brief Detect if envelope is being exceeded based on current state
     * @param state Current aircraft state
     * @return true if envelope is exceeded, false otherwise
     */
    bool detectEnvelopeExceedance(const AircraftState& state) const {
        auto limits = base_fep_->getLimits();
        
        for (const auto& limit : limits) {
            if (limit.exceeding) {
                return true;
            }
        }
        
        return false;
    }
    
    /**
     * @brief Determine which envelope parameter is being violated
     * @param state Current aircraft state
     * @return String description of the violated parameter
     */
    std::string determineEnvelopeParameter(const AircraftState& state) const {
        auto limits = base_fep_->getLimits();
        
        for (const auto& limit : limits) {
            if (limit.exceeding) {
                return limit.name;
            }
        }
        
        // Check for approaching limits if no hard violations
        for (const auto& limit : limits) {
            if (limit.approaching) {
                return limit.name + " (approaching)";
            }
        }
        
        return "none";
    }
    
    /**
     * @brief Validate AoA accuracy according to DO-178C Section 4.2 (±0.5° requirement)
     * @param measured_aoa Measured angle of attack in degrees
     * @param reference_aoa Reference angle of attack in degrees
     * @return true if within accuracy tolerance, false otherwise
     */
    bool validateAoAAccuracy(double measured_aoa, double reference_aoa) const {
        AP_REQUIREMENT_TRACE("FEP-2.2", "Limit pitch-up commands to maintain AoA below threshold with ±0.5° accuracy");
        
        const double AOA_ACCURACY_TOLERANCE = 0.5; // ±0.5° per Section 4.2
        double aoa_error = std::abs(measured_aoa - reference_aoa);
        
        bool accuracy_met = aoa_error <= AOA_ACCURACY_TOLERANCE;
        
        if (!accuracy_met) {
            Logger::getInstance().log(LogLevel::ERROR,
                "CRITICAL: AoA accuracy violation: " + std::to_string(aoa_error) + 
                "° exceeds ±0.5° requirement (Section 4.2). Measured: " + 
                std::to_string(measured_aoa) + "°, Reference: " + std::to_string(reference_aoa) + "°");
        }
        
        return accuracy_met;
    }
    
    /**
     * @brief Check VMO-5 knots overspeed prevention per DO-178C Section 4.2
     * @param current_airspeed Current airspeed in knots
     * @param vmo Maximum operating speed in knots
     * @return true if overspeed prevention should activate, false otherwise
     */
    bool checkVMOOverspeedPrevention(double current_airspeed, double vmo) const {
        AP_REQUIREMENT_TRACE("FEP-2.3", "Initiate nose-up pitch or limiting action when speed approaches 5 knots below VMO");
        
        const double VMO_PREVENTION_MARGIN = 5.0; // 5 knots below VMO per Section 4.2
        double speed_threshold = vmo - VMO_PREVENTION_MARGIN;
        
        bool prevention_needed = current_airspeed >= speed_threshold;
        
        if (prevention_needed) {
            Logger::getInstance().log(LogLevel::WARNING,
                "VMO overspeed prevention activated: Current speed " + std::to_string(current_airspeed) + 
                " knots >= threshold " + std::to_string(speed_threshold) + " knots (VMO-5)");
        }
        
        return prevention_needed;
    }
    
    /**
     * @brief Apply VMO overspeed prevention control commands
     * @param commands Original control commands
     * @param current_airspeed Current airspeed in knots
     * @param vmo Maximum operating speed in knots
     * @return Modified control commands with overspeed prevention
     */
    ControlCommands applyVMOOverspeedPrevention(const ControlCommands& commands, 
                                               double current_airspeed, double vmo) {
        ControlCommands protected_commands = commands;
        
        if (!checkVMOOverspeedPrevention(current_airspeed, vmo)) {
            return protected_commands; // No prevention needed
        }
        
        // Calculate how much we're exceeding the threshold
        const double VMO_PREVENTION_MARGIN = 5.0;
        double speed_threshold = vmo - VMO_PREVENTION_MARGIN;
        double speed_excess = current_airspeed - speed_threshold;
        
        // Apply graduated nose-up command based on speed excess
        double nose_up_authority = std::min(speed_excess / VMO_PREVENTION_MARGIN, 1.0); // 0 to 1 scaling
        double max_nose_up_command = -0.3; // Maximum nose-up elevator command (negative is up)
        
        // Apply nose-up pitch command to reduce airspeed
        double prevention_elevator = max_nose_up_command * nose_up_authority;
        
        // Take the more restrictive of original command or prevention command
        if (prevention_elevator < protected_commands.elevator) {
            protected_commands.elevator = prevention_elevator;
            
            Logger::getInstance().log(LogLevel::INFO,
                "VMO overspeed prevention applied: Elevator command limited to " + 
                std::to_string(prevention_elevator) + " (speed excess: " + 
                std::to_string(speed_excess) + " knots)");
        }
        
        return protected_commands;
    }
    
    /**
     * @brief Record accuracy metrics for current engagement with formal validation
     */
    void recordAccuracyMetrics() {
        if (!performance_monitor_->isMonitoringActive()) {
            return;
        }
        
        AccuracyTrackingMetrics accuracy_metrics = {};
        
        // Get reference values from aircraft configuration or flight management system
        // For demonstration, we'll use current limits as reference points
        auto limits = base_fep_->getLimits();
        double reference_aoa = 0.0;
        double reference_airspeed = 0.0;
        
        // Find AoA and airspeed limits for reference
        for (const auto& limit : limits) {
            if (limit.type == LimitType::MAX_AOA) {
                reference_aoa = limit.hard_limit - 1.0; // 1° below hard limit as reference
            } else if (limit.type == LimitType::MAX_SPEED) {
                reference_airspeed = limit.hard_limit - 10.0; // 10 knots below VMO as reference
            }
        }
        
        // Validate AoA accuracy with formal ±0.5° requirement
        bool aoa_accuracy_valid = validateAoAAccuracy(current_state_.angle_of_attack, reference_aoa);
        accuracy_metrics.aoa_accuracy_error_degrees = std::abs(current_state_.angle_of_attack - reference_aoa);
        
        // Calculate other accuracy errors
        accuracy_metrics.airspeed_accuracy_error_knots = std::abs(current_state_.airspeed - reference_airspeed);
        accuracy_metrics.bank_angle_accuracy_error_degrees = std::abs(current_state_.bank_angle);
        accuracy_metrics.pitch_angle_accuracy_error_degrees = std::abs(current_state_.pitch_angle);
        accuracy_metrics.load_factor_accuracy_error_g = std::abs(current_state_.load_factor - 1.0);
        
        // Record maximum errors observed (would be tracked over time in real implementation)
        accuracy_metrics.max_aoa_error = accuracy_metrics.aoa_accuracy_error_degrees;
        accuracy_metrics.max_airspeed_error = accuracy_metrics.airspeed_accuracy_error_knots;
        accuracy_metrics.max_bank_error = accuracy_metrics.bank_angle_accuracy_error_degrees;
        accuracy_metrics.max_pitch_error = accuracy_metrics.pitch_angle_accuracy_error_degrees;
        accuracy_metrics.max_load_factor_error = accuracy_metrics.load_factor_accuracy_error_g;
        
        // Check if AoA accuracy requirement is violated
        if (!aoa_accuracy_valid) {
            Logger::getInstance().log(LogLevel::ERROR,
                "AoA accuracy requirement violation detected during engagement");
        }
        
        uint64_t event_id = performance_monitor_->getCurrentEventId();
        if (event_id != 0) {
            metrics_collector_->recordAccuracyMetrics(event_id, accuracy_metrics);
        }
    }
    
    /**
     * @brief Validate formal certification timing requirements
     * @param detection_time_ms Detection time in milliseconds
     * @param intervention_time_ms Intervention time in milliseconds 
     * @param total_time_ms Total response time in milliseconds
     * @param envelope_param Envelope parameter being protected
     */
    void validateCertificationTiming(double detection_time_ms, double intervention_time_ms, 
                                   double total_time_ms, const std::string& envelope_param) {
        AP_REQUIREMENT_TRACE("FEP-1.2", "Formal certification validation of 200ms intervention timing");
        
        // Create formal timing record for certification
        CertificationTimingRecord timing_record = {
            std::chrono::system_clock::now(),
            "FEP-1.2",
            envelope_param,
            detection_time_ms,
            intervention_time_ms,
            total_time_ms,
            200.0,  // Required maximum time
            total_time_ms <= 200.0,
            DevelopmentAssuranceLevel::DAL_A,
            "Flight Envelope Protection intervention timing validation"
        };
        
        // Record in formal certification log
        certification_timing_log_.push_back(timing_record);
        
        // Update compliance statistics
        total_timing_validations_++;
        if (timing_record.compliant) {
            compliant_timing_validations_++;
        } else {
            non_compliant_timing_validations_++;
        }
        
        // Calculate current compliance rate
        double compliance_rate = static_cast<double>(compliant_timing_validations_) / total_timing_validations_;
        
        // DAL A requires 100% compliance - any violation is critical
        if (!timing_record.compliant) {
            Logger::getInstance().log(LogLevel::ERROR,
                "CERTIFICATION FAILURE: FEP-1.2 timing requirement violated. " +
                "DAL A systems require 100% compliance. Current rate: " + 
                std::to_string(compliance_rate * 100.0) + "%");
        }
        
        // Log compliance status for certification evidence
        Logger::getInstance().log(LogLevel::INFO,
            "FEP Timing Validation: " + envelope_param + 
            " Detection: " + std::to_string(detection_time_ms) + "ms, " +
            "Intervention: " + std::to_string(intervention_time_ms) + "ms, " +
            "Total: " + std::to_string(total_time_ms) + "ms, " +
            "Compliant: " + (timing_record.compliant ? "YES" : "NO") +
            " (Rate: " + std::to_string(compliance_rate * 100.0) + "%)");
    }
    
    /**
     * @brief Record formal certification violation
     * @param requirement_id Requirement identifier
     * @param requirement_desc Requirement description
     * @param measured_value Measured value
     * @param required_value Required value
     * @param context Additional context
     */
    void recordCertificationViolation(const std::string& requirement_id,
                                     const std::string& requirement_desc,
                                     double measured_value, double required_value,
                                     const std::string& context) {
        CertificationViolation violation = {
            std::chrono::system_clock::now(),
            requirement_id,
            requirement_desc,
            measured_value,
            required_value,
            measured_value - required_value,
            context,
            DevelopmentAssuranceLevel::DAL_A,
            true  // All DAL A violations are critical
        };
        
        certification_violations_.push_back(violation);
        
        Logger::getInstance().log(LogLevel::ERROR,
            "CERTIFICATION VIOLATION RECORDED: " + requirement_id + 
            " - " + requirement_desc + 
            " (Measured: " + std::to_string(measured_value) + 
            ", Required: " + std::to_string(required_value) + 
            ", Context: " + context + ")");
    }
    
    /**
     * @brief Update certification timing statistics
     * @param detection_time_ms Detection time in milliseconds
     * @param intervention_time_ms Intervention time in milliseconds
     * @param total_time_ms Total response time in milliseconds
     */
    void updateCertificationTimingStatistics(double detection_time_ms, 
                                            double intervention_time_ms,
                                            double total_time_ms) {
        // Update running statistics for certification reporting
        timing_stats_.total_measurements++;
        
        // Update detection time statistics
        if (detection_time_ms < timing_stats_.min_detection_time || timing_stats_.total_measurements == 1) {
            timing_stats_.min_detection_time = detection_time_ms;
        }
        if (detection_time_ms > timing_stats_.max_detection_time) {
            timing_stats_.max_detection_time = detection_time_ms;
        }
        
        // Update intervention time statistics
        if (intervention_time_ms < timing_stats_.min_intervention_time || timing_stats_.total_measurements == 1) {
            timing_stats_.min_intervention_time = intervention_time_ms;
        }
        if (intervention_time_ms > timing_stats_.max_intervention_time) {
            timing_stats_.max_intervention_time = intervention_time_ms;
        }
        
        // Update total time statistics
        if (total_time_ms < timing_stats_.min_total_time || timing_stats_.total_measurements == 1) {
            timing_stats_.min_total_time = total_time_ms;
        }
        if (total_time_ms > timing_stats_.max_total_time) {
            timing_stats_.max_total_time = total_time_ms;
        }
        
        // Update running averages
        timing_stats_.avg_detection_time = 
            (timing_stats_.avg_detection_time * (timing_stats_.total_measurements - 1) + detection_time_ms) / 
            timing_stats_.total_measurements;
        
        timing_stats_.avg_intervention_time = 
            (timing_stats_.avg_intervention_time * (timing_stats_.total_measurements - 1) + intervention_time_ms) / 
            timing_stats_.total_measurements;
        
        timing_stats_.avg_total_time = 
            (timing_stats_.avg_total_time * (timing_stats_.total_measurements - 1) + total_time_ms) / 
            timing_stats_.total_measurements;
        
        // Update timing compliance rate
        timing_stats_.compliance_rate = 
            static_cast<double>(compliant_timing_validations_) / total_timing_validations_;
        
        timing_stats_.last_update = std::chrono::system_clock::now();
    }
    
    /**
     * @brief Generate formal certification timing report
     * @return String containing comprehensive timing certification report
     */
    std::string generateCertificationTimingReport() const {
        std::ostringstream report;
        
        report << "========== FEP CERTIFICATION TIMING REPORT ==========\n\n";
        report << "Report Generated: " << std::chrono::system_clock::now().time_since_epoch().count() << "\n";
        report << "Development Assurance Level: DAL A\n";
        report << "Requirement: FEP-1.2 (200ms intervention timing)\n\n";
        
        // Overall compliance summary
        report << "COMPLIANCE SUMMARY:\n";
        report << "Total Timing Validations: " << total_timing_validations_ << "\n";
        report << "Compliant Validations: " << compliant_timing_validations_ << "\n";
        report << "Non-Compliant Validations: " << non_compliant_timing_validations_ << "\n";
        report << "Compliance Rate: " << (timing_stats_.compliance_rate * 100.0) << "%\n";
        report << "DAL A Requirement Met: " << (timing_stats_.compliance_rate == 1.0 ? "YES" : "NO") << "\n\n";
        
        // Timing statistics
        report << "TIMING STATISTICS:\n";
        report << "Detection Time - Min: " << timing_stats_.min_detection_time << "ms, ";
        report << "Max: " << timing_stats_.max_detection_time << "ms, ";
        report << "Avg: " << timing_stats_.avg_detection_time << "ms\n";
        
        report << "Intervention Time - Min: " << timing_stats_.min_intervention_time << "ms, ";
        report << "Max: " << timing_stats_.max_intervention_time << "ms, ";
        report << "Avg: " << timing_stats_.avg_intervention_time << "ms\n";
        
        report << "Total Response Time - Min: " << timing_stats_.min_total_time << "ms, ";
        report << "Max: " << timing_stats_.max_total_time << "ms, ";
        report << "Avg: " << timing_stats_.avg_total_time << "ms\n\n";
        
        // Violations (if any)
        if (!certification_violations_.empty()) {
            report << "CERTIFICATION VIOLATIONS (" << certification_violations_.size() << " total):\n";
            for (size_t i = 0; i < certification_violations_.size(); ++i) {
                const auto& violation = certification_violations_[i];
                report << "  " << (i + 1) << ". " << violation.requirement_id 
                       << " - " << violation.description << "\n";
                report << "     Measured: " << violation.measured_value 
                       << ", Required: " << violation.required_value 
                       << ", Excess: " << violation.excess_value << "\n";
                report << "     Context: " << violation.context << "\n";
                report << "     Timestamp: " << violation.timestamp.time_since_epoch().count() << "\n\n";
            }
        } else {
            report << "NO CERTIFICATION VIOLATIONS RECORDED\n\n";
        }
        
        // Individual timing records (last 10)
        report << "RECENT TIMING VALIDATIONS (last 10):\n";
        size_t start_idx = certification_timing_log_.size() > 10 ? 
                          certification_timing_log_.size() - 10 : 0;
        
        for (size_t i = start_idx; i < certification_timing_log_.size(); ++i) {
            const auto& record = certification_timing_log_[i];
            report << "  " << (i + 1) << ". " << record.envelope_parameter 
                   << " - Total: " << record.total_time_ms << "ms ";
            report << "(Detection: " << record.detection_time_ms << "ms, ";
            report << "Intervention: " << record.intervention_time_ms << "ms) ";
            report << "[" << (record.compliant ? "PASS" : "FAIL") << "]\n";
        }
        
        report << "\n========== END CERTIFICATION TIMING REPORT ==========\n";
        return report.str();
    }
    
    /**
     * @brief Get current certification compliance status
     * @return true if all timing requirements are met, false otherwise
     */
    bool isCertificationCompliant() const {
        return timing_stats_.compliance_rate == 1.0 && certification_violations_.empty();
    }
    
    /**
     * @brief Validate AoA limit protection with ±0.5° accuracy requirement
     * @param protected_commands Control commands after protection is applied
     */
    void validateAoALimitProtection(const ControlCommands& protected_commands) {
        auto limits = base_fep_->getLimits();
        
        for (const auto& limit : limits) {
            if ((limit.type == LimitType::MAX_AOA || limit.type == LimitType::MIN_AOA) && 
                (limit.approaching || limit.exceeding)) {
                
                // Calculate expected AoA after protection command is applied
                // This is a simplified calculation - in practice would use flight dynamics model
                double expected_aoa_change = -protected_commands.elevator * 5.0; // Approx 5°/unit elevator
                double expected_aoa = current_state_.angle_of_attack + expected_aoa_change;
                
                // Validate that protected AoA will be within ±0.5° of the target
                double target_aoa = (limit.type == LimitType::MAX_AOA) ? 
                    limit.hard_limit - 1.0 : limit.hard_limit + 1.0; // 1° margin from limit
                
                bool accuracy_valid = validateAoAAccuracy(expected_aoa, target_aoa);
                
                if (!accuracy_valid) {
                    Logger::getInstance().log(LogLevel::WARNING,
                        "AoA protection accuracy concern: Expected AoA " + std::to_string(expected_aoa) + 
                        "° may not meet ±0.5° accuracy requirement (target: " + std::to_string(target_aoa) + "°)");
                }
                
                break; // Only validate the first AoA limit found
            }
        }
    }
    
    AircraftConfiguration aircraft_config_;
    std::shared_ptr<FlightEnvelopeProtection> base_fep_;
    std::shared_ptr<FEPPerformanceMetricsCollector> metrics_collector_;
    std::unique_ptr<FEPPerformanceMonitor> performance_monitor_;
    std::unique_ptr<FEPFlightDataLogger> fdr_logger_;  // DR-FEP-03: Persistent activation logging
    AircraftState current_state_;
    WarningSystem* warning_system_;  // Pointer to warning system (may be external)
    std::unique_ptr<WarningSystem> owned_warning_system_;  // Owned warning system if none provided
    std::unordered_map<LimitType, std::string> limit_warning_ids_;  // Map limit types to warning IDs
    std::unordered_map<LimitType, bool> warning_active_state_;  // Track active warning states
    
    // Certification timing validation structures
    struct CertificationTimingRecord {
        std::chrono::system_clock::time_point timestamp;
        std::string requirement_id;
        std::string envelope_parameter;
        double detection_time_ms;
        double intervention_time_ms;
        double total_time_ms;
        double required_max_time_ms;
        bool compliant;
        DevelopmentAssuranceLevel dal;
        std::string description;
    };
    
    struct CertificationViolation {
        std::chrono::system_clock::time_point timestamp;
        std::string requirement_id;
        std::string description;
        double measured_value;
        double required_value;
        double excess_value;
        std::string context;
        DevelopmentAssuranceLevel dal;
        bool critical;
    };
    
    struct CertificationTimingStatistics {
        size_t total_measurements = 0;
        double min_detection_time = 0.0;
        double max_detection_time = 0.0;
        double avg_detection_time = 0.0;
        double min_intervention_time = 0.0;
        double max_intervention_time = 0.0;
        double avg_intervention_time = 0.0;
        double min_total_time = 0.0;
        double max_total_time = 0.0;
        double avg_total_time = 0.0;
        double compliance_rate = 1.0;
        std::chrono::system_clock::time_point last_update;
    };
    
    // Certification validation data
    std::vector<CertificationTimingRecord> certification_timing_log_;
    std::vector<CertificationViolation> certification_violations_;
    CertificationTimingStatistics timing_stats_;
    
    // Certification compliance counters
    std::atomic<size_t> total_timing_validations_{0};
    std::atomic<size_t> compliant_timing_validations_{0};
    std::atomic<size_t> non_compliant_timing_validations_{0};
    
    mutable std::mutex certification_mutex_;  // Protect certification data
};

/**
 * @brief Factory function to create enhanced FEP with metrics
 * @param config Aircraft configuration
 * @param warning_system Optional pointer to warning system for envelope violation alerts
 * @return Unique pointer to enhanced FEP instance
 */
std::unique_ptr<EnhancedFEPWithMetrics> createEnhancedFEPWithMetrics(
    const AircraftConfiguration& config, WarningSystem* warning_system = nullptr) {
    return std::make_unique<EnhancedFEPWithMetrics>(config, warning_system);
}

} // namespace ap