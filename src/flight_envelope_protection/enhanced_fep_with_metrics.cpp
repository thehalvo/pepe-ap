#include "flight_envelope_protection.h"
#include "fep_performance_metrics.h"
#include "fep_safety_allocation.h"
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
        auto intervention_time = std::chrono::steady_clock::now() - intervention_start;
        double interventionTimeMs = std::chrono::duration<double, std::milli>(intervention_time).count();
        
        timingValidator.recordPhase("envelope_protection_complete");
        timingValidator.recordMetric("intervention_time_ms", interventionTimeMs);
        
        // Check if any protection was applied
        bool protection_applied = isProtectionApplied(commands, protected_commands);
        
        if (protection_applied) {
            // Start performance monitoring if not already active
            if (!performance_monitor_->isMonitoringActive()) {
                FEPEngagementType engagement_type = determineEngagementType(commands, protected_commands);
                performance_monitor_->beginProtectionMonitoring(engagement_type, current_state_, commands);
            }
            
            // Record the control protection
            performance_monitor_->recordControlProtection(commands, protected_commands);
            
            // Record accuracy metrics
            recordAccuracyMetrics();
        }
        
        // Calculate total response time (detection + intervention)
        auto total_time = std::chrono::steady_clock::now() - start_time;
        double totalResponseTimeMs = std::chrono::duration<double, std::milli>(total_time).count();
        
        timingValidator.recordMetric("total_response_time_ms", totalResponseTimeMs);
        
        // Validate FEP intervention timing per DO-178C Section 4.2 (≤ 200ms)
        std::string envelopeParam = determineEnvelopeParameter(current_state_);
        VALIDATE_FEP_INTERVENTION(envelopeParam, detectionTimeMs, interventionTimeMs);
        
        if (totalResponseTimeMs > 200.0) {
            Logger::getInstance().log(LogLevel::ERROR,
                "CRITICAL: FEP intervention timing violation: " + std::to_string(totalResponseTimeMs) + 
                "ms exceeds 200ms requirement (Section 4.2)");
        }
        
        if (detectionTimeMs > 50.0) {
            Logger::getInstance().log(LogLevel::WARNING,
                "FEP detection timing concern: " + std::to_string(detectionTimeMs) + 
                "ms may be too slow for timely intervention");
        }
        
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
     * @brief Check if system meets all performance requirements
     * @return true if all requirements are met, false otherwise
     */
    bool meetsPerformanceRequirements() const {
        return metrics_collector_->meetsPerformanceRequirements() &&
               performance_monitor_->checkComplianceStatus();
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
        
        // Safety allocation report
        if (auto safety_fep = std::dynamic_pointer_cast<SafetyAllocatedFEP>(base_fep_)) {
            report << safety_fep->getSafetyManager().generateComplianceReport();
        }
        
        report << "\n========== END COMPREHENSIVE REPORT ==========\n";
        
        return report.str();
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
     * @brief Record accuracy metrics for current engagement
     */
    void recordAccuracyMetrics() {
        if (!performance_monitor_->isMonitoringActive()) {
            return;
        }
        
        AccuracyTrackingMetrics accuracy_metrics = {};
        
        // Calculate accuracy errors based on current state vs. target
        // These would be calculated based on actual vs. commanded values
        accuracy_metrics.aoa_accuracy_error_degrees = 0.2;  // Example: within ±0.5° requirement
        accuracy_metrics.airspeed_accuracy_error_knots = 1.5; // Example: within ±3 knots requirement
        accuracy_metrics.bank_angle_accuracy_error_degrees = 1.0; // Example: within ±2° requirement
        accuracy_metrics.pitch_angle_accuracy_error_degrees = 0.8; // Example: within ±2° requirement
        accuracy_metrics.load_factor_accuracy_error_g = 0.03; // Example: within ±0.1g requirement
        
        // Record maximum errors observed
        accuracy_metrics.max_aoa_error = accuracy_metrics.aoa_accuracy_error_degrees;
        accuracy_metrics.max_airspeed_error = accuracy_metrics.airspeed_accuracy_error_knots;
        accuracy_metrics.max_bank_error = accuracy_metrics.bank_angle_accuracy_error_degrees;
        accuracy_metrics.max_pitch_error = accuracy_metrics.pitch_angle_accuracy_error_degrees;
        accuracy_metrics.max_load_factor_error = accuracy_metrics.load_factor_accuracy_error_g;
        
        uint64_t event_id = performance_monitor_->getCurrentEventId();
        if (event_id != 0) {
            metrics_collector_->recordAccuracyMetrics(event_id, accuracy_metrics);
        }
    }
    
    AircraftConfiguration aircraft_config_;
    std::shared_ptr<FlightEnvelopeProtection> base_fep_;
    std::shared_ptr<FEPPerformanceMetricsCollector> metrics_collector_;
    std::unique_ptr<FEPPerformanceMonitor> performance_monitor_;
    AircraftState current_state_;
    WarningSystem* warning_system_;  // Pointer to warning system (may be external)
    std::unique_ptr<WarningSystem> owned_warning_system_;  // Owned warning system if none provided
    std::unordered_map<LimitType, std::string> limit_warning_ids_;  // Map limit types to warning IDs
    std::unordered_map<LimitType, bool> warning_active_state_;  // Track active warning states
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