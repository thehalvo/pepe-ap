#include "mode_wcet_bounds.h"
#include <sstream>
#include <fstream>
#include <iomanip>
#include <algorithm>
#include <cmath>
#include <filesystem>

namespace ap {

// Static singleton instance
ModeWCETBoundsSpecification& ModeWCETBoundsSpecification::getInstance() {
    static ModeWCETBoundsSpecification instance;
    return instance;
}

ModeWCETBoundsSpecification::ModeWCETBoundsSpecification()
    : initialized_(false)
    , measurement_sequence_(0)
    , runtime_monitoring_enabled_(false) {
    // Default configuration
    config_.default_safety_margin = 0.2;  // 20% safety margin
    config_.cycle_time_budget_ns = 20.0 * 1e6;  // 20ms per PR-FCC-01
    config_.mode_processing_budget_ns = 5.0 * 1e6;  // 5ms for mode processing
    config_.transition_budget_ns = 2.0 * 1e6;  // 2ms for transitions
    config_.enable_runtime_monitoring = true;
    config_.generate_certification_evidence = true;
    config_.evidence_output_directory = "./wcet_evidence";
}

StatusCode ModeWCETBoundsSpecification::initialize(const ModeWCETBoundsConfig& config) {
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        config_ = config;
        initialized_ = false;
        runtime_monitoring_enabled_.store(config.enable_runtime_monitoring);
        mode_bounds_.clear();
        transition_bounds_.clear();
        execution_samples_.clear();
        transition_execution_samples_.clear();
        active_measurements_.clear();
        wcet_violations_.clear();
        violation_callback_ = nullptr;
        measurement_sequence_.store(0);
    }

    registerDefaultModeBounds();
    registerDefaultTransitionBounds();

    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        initialized_ = true;
    }

    return StatusCode::SUCCESS;
}

void ModeWCETBoundsSpecification::registerDefaultModeBounds() {
    // Per mode WCET bounds derived from timing analysis and requirements
    // All times in nanoseconds

    // NONE mode (minimal processing)
    registerModeBound({
        AutopilotMode::NONE,
        "NONE",
        0.1 * 1e6,   // 0.1ms mode processing
        0.0,         // No engagement
        0.0,         // No disengagement
        0.0,         // No control law
        0.0,         // No guidance
        0.05 * 1e6,  // 0.05ms safety check
        0.1 * 1e6,   // 0.1ms transition in
        0.1 * 1e6,   // 0.1ms transition out
        0.25 * 1e6,  // 0.25ms total cycle
        DesignAssuranceLevel::DAL_B,
        "FR-AFDM-01",
        {"FR-AFDM-01", "FR-AFDM-06"},
        false, 0.0, config_.default_safety_margin, ""
    });

    // ALTITUDE_HOLD mode (FR-FCC-04)
    registerModeBound({
        AutopilotMode::ALTITUDE_HOLD,
        "ALTITUDE_HOLD",
        0.8 * 1e6,   // 0.8ms mode processing
        1.5 * 1e6,   // 1.5ms engagement
        0.5 * 1e6,   // 0.5ms disengagement
        1.2 * 1e6,   // 1.2ms control law computation
        0.6 * 1e6,   // 0.6ms guidance computation
        0.3 * 1e6,   // 0.3ms safety check
        1.0 * 1e6,   // 1.0ms transition in
        0.8 * 1e6,   // 0.8ms transition out
        4.4 * 1e6,   // 4.4ms total cycle contribution
        DesignAssuranceLevel::DAL_B,
        "FR-FCC-04",
        {"FR-FCC-04", "PR-FCC-03", "FR-AFDM-03", "DR-AFDM-01"},
        false, 0.0, config_.default_safety_margin, ""
    });

    // HEADING_HOLD mode (FR-FCC-04)
    registerModeBound({
        AutopilotMode::HEADING_HOLD,
        "HEADING_HOLD",
        0.7 * 1e6,   // 0.7ms mode processing
        1.5 * 1e6,   // 1.5ms engagement
        0.5 * 1e6,   // 0.5ms disengagement
        1.0 * 1e6,   // 1.0ms control law computation
        0.5 * 1e6,   // 0.5ms guidance computation
        0.3 * 1e6,   // 0.3ms safety check
        1.0 * 1e6,   // 1.0ms transition in
        0.8 * 1e6,   // 0.8ms transition out
        3.8 * 1e6,   // 3.8ms total cycle contribution
        DesignAssuranceLevel::DAL_B,
        "FR-FCC-04",
        {"FR-FCC-04", "PR-FCC-04", "FR-AFDM-03", "DR-AFDM-01"},
        false, 0.0, config_.default_safety_margin, ""
    });

    // APPROACH mode (FR-FCC-04) - higher complexity
    registerModeBound({
        AutopilotMode::APPROACH,
        "APPROACH",
        1.2 * 1e6,   // 1.2ms mode processing
        2.0 * 1e6,   // 2.0ms engagement
        1.0 * 1e6,   // 1.0ms disengagement
        2.0 * 1e6,   // 2.0ms control law computation
        1.2 * 1e6,   // 1.2ms guidance computation
        0.5 * 1e6,   // 0.5ms safety check
        1.5 * 1e6,   // 1.5ms transition in
        1.2 * 1e6,   // 1.2ms transition out
        7.9 * 1e6,   // 7.9ms total cycle contribution
        DesignAssuranceLevel::DAL_B,
        "FR-FCC-04",
        {"FR-FCC-04", "FR-AFDM-03", "FR-AFDM-04", "SR-AFDM-01"},
        false, 0.0, config_.default_safety_margin, ""
    });

    // GO_AROUND mode (FR-FCC-04) - DAL A due to safety criticality
    registerModeBound({
        AutopilotMode::GO_AROUND,
        "GO_AROUND",
        1.0 * 1e6,   // 1.0ms mode processing
        1.2 * 1e6,   // 1.2ms engagement (must be fast)
        0.5 * 1e6,   // 0.5ms disengagement
        1.5 * 1e6,   // 1.5ms control law computation
        0.8 * 1e6,   // 0.8ms guidance computation
        0.5 * 1e6,   // 0.5ms safety check
        1.0 * 1e6,   // 1.0ms transition in (fast)
        0.8 * 1e6,   // 0.8ms transition out
        5.5 * 1e6,   // 5.5ms total cycle contribution
        DesignAssuranceLevel::DAL_A,  // DAL A for safety critical
        "FR-AFDM-04",
        {"FR-FCC-04", "FR-AFDM-04", "SR-AFDM-01", "PR-FEP-01"},
        false, 0.0, config_.default_safety_margin, ""
    });

    // CLIMB mode
    registerModeBound({
        AutopilotMode::CLIMB,
        "CLIMB",
        0.8 * 1e6,   // 0.8ms mode processing
        1.5 * 1e6,   // 1.5ms engagement
        0.5 * 1e6,   // 0.5ms disengagement
        1.2 * 1e6,   // 1.2ms control law computation
        0.6 * 1e6,   // 0.6ms guidance computation
        0.3 * 1e6,   // 0.3ms safety check
        1.0 * 1e6,   // 1.0ms transition in
        0.8 * 1e6,   // 0.8ms transition out
        4.4 * 1e6,   // 4.4ms total cycle contribution
        DesignAssuranceLevel::DAL_B,
        "FR-AFDM-04",
        {"FR-AFDM-04", "DR-AFDM-01", "PR-FCC-03"},
        false, 0.0, config_.default_safety_margin, ""
    });

    // DESCENT mode
    registerModeBound({
        AutopilotMode::DESCENT,
        "DESCENT",
        0.8 * 1e6,   // 0.8ms mode processing
        1.5 * 1e6,   // 1.5ms engagement
        0.5 * 1e6,   // 0.5ms disengagement
        1.2 * 1e6,   // 1.2ms control law computation
        0.6 * 1e6,   // 0.6ms guidance computation
        0.3 * 1e6,   // 0.3ms safety check
        1.0 * 1e6,   // 1.0ms transition in
        0.8 * 1e6,   // 0.8ms transition out
        4.4 * 1e6,   // 4.4ms total cycle contribution
        DesignAssuranceLevel::DAL_B,
        "FR-AFDM-04",
        {"FR-AFDM-04", "DR-AFDM-01", "PR-FCC-03"},
        false, 0.0, config_.default_safety_margin, ""
    });

    // LNAV mode (FMS lateral navigation)
    registerModeBound({
        AutopilotMode::LNAV,
        "LNAV",
        1.0 * 1e6,   // 1.0ms mode processing
        1.8 * 1e6,   // 1.8ms engagement
        0.6 * 1e6,   // 0.6ms disengagement
        1.5 * 1e6,   // 1.5ms control law computation
        1.0 * 1e6,   // 1.0ms guidance computation
        0.4 * 1e6,   // 0.4ms safety check
        1.2 * 1e6,   // 1.2ms transition in
        1.0 * 1e6,   // 1.0ms transition out
        5.5 * 1e6,   // 5.5ms total cycle contribution
        DesignAssuranceLevel::DAL_B,
        "FR-AFDM-02",
        {"FR-AFDM-02", "IR-AFDM-04", "FR-AFDM-03"},
        false, 0.0, config_.default_safety_margin, ""
    });

    // VNAV mode (FMS vertical navigation)
    registerModeBound({
        AutopilotMode::VNAV,
        "VNAV",
        1.2 * 1e6,   // 1.2ms mode processing
        2.0 * 1e6,   // 2.0ms engagement
        0.8 * 1e6,   // 0.8ms disengagement
        1.8 * 1e6,   // 1.8ms control law computation
        1.2 * 1e6,   // 1.2ms guidance computation
        0.5 * 1e6,   // 0.5ms safety check
        1.5 * 1e6,   // 1.5ms transition in
        1.2 * 1e6,   // 1.2ms transition out
        6.7 * 1e6,   // 6.7ms total cycle contribution
        DesignAssuranceLevel::DAL_B,
        "FR-AFDM-02",
        {"FR-AFDM-02", "IR-AFDM-04", "FR-AFDM-03"},
        false, 0.0, config_.default_safety_margin, ""
    });

    // LNAV_VNAV combined mode
    registerModeBound({
        AutopilotMode::LNAV_VNAV,
        "LNAV_VNAV",
        1.5 * 1e6,   // 1.5ms mode processing
        2.5 * 1e6,   // 2.5ms engagement
        1.0 * 1e6,   // 1.0ms disengagement
        2.2 * 1e6,   // 2.2ms control law computation
        1.5 * 1e6,   // 1.5ms guidance computation
        0.6 * 1e6,   // 0.6ms safety check
        1.8 * 1e6,   // 1.8ms transition in
        1.5 * 1e6,   // 1.5ms transition out
        8.6 * 1e6,   // 8.6ms total cycle contribution
        DesignAssuranceLevel::DAL_B,
        "FR-AFDM-02",
        {"FR-AFDM-02", "IR-AFDM-04", "FR-AFDM-03"},
        false, 0.0, config_.default_safety_margin, ""
    });

    // APPROACH_LNAV mode
    registerModeBound({
        AutopilotMode::APPROACH_LNAV,
        "APPROACH_LNAV",
        1.3 * 1e6,   // 1.3ms mode processing
        2.2 * 1e6,   // 2.2ms engagement
        1.0 * 1e6,   // 1.0ms disengagement
        2.0 * 1e6,   // 2.0ms control law computation
        1.3 * 1e6,   // 1.3ms guidance computation
        0.5 * 1e6,   // 0.5ms safety check
        1.5 * 1e6,   // 1.5ms transition in
        1.2 * 1e6,   // 1.2ms transition out
        7.8 * 1e6,   // 7.8ms total cycle contribution
        DesignAssuranceLevel::DAL_B,
        "FR-AFDM-04",
        {"FR-AFDM-02", "FR-AFDM-04", "IR-AFDM-04"},
        false, 0.0, config_.default_safety_margin, ""
    });

    // APPROACH_VNAV mode
    registerModeBound({
        AutopilotMode::APPROACH_VNAV,
        "APPROACH_VNAV",
        1.4 * 1e6,   // 1.4ms mode processing
        2.2 * 1e6,   // 2.2ms engagement
        1.0 * 1e6,   // 1.0ms disengagement
        2.2 * 1e6,   // 2.2ms control law computation
        1.4 * 1e6,   // 1.4ms guidance computation
        0.5 * 1e6,   // 0.5ms safety check
        1.5 * 1e6,   // 1.5ms transition in
        1.2 * 1e6,   // 1.2ms transition out
        8.2 * 1e6,   // 8.2ms total cycle contribution
        DesignAssuranceLevel::DAL_B,
        "FR-AFDM-04",
        {"FR-AFDM-02", "FR-AFDM-04", "IR-AFDM-04"},
        false, 0.0, config_.default_safety_margin, ""
    });

    // AUTOLAND mode - DAL A due to criticality
    registerModeBound({
        AutopilotMode::AUTOLAND,
        "AUTOLAND",
        1.8 * 1e6,   // 1.8ms mode processing
        2.5 * 1e6,   // 2.5ms engagement
        1.2 * 1e6,   // 1.2ms disengagement
        2.5 * 1e6,   // 2.5ms control law computation
        1.5 * 1e6,   // 1.5ms guidance computation
        0.8 * 1e6,   // 0.8ms safety check
        2.0 * 1e6,   // 2.0ms transition in
        1.5 * 1e6,   // 1.5ms transition out
        10.0 * 1e6,  // 10.0ms total cycle contribution
        DesignAssuranceLevel::DAL_A,  // DAL A for autoland
        "FR-FCC-04",
        {"FR-FCC-04", "SR-FCC-01", "PR-FCC-01", "DR-FCC-02"},
        false, 0.0, config_.default_safety_margin, ""
    });

    // LANDING mode - DAL A
    registerModeBound({
        AutopilotMode::LANDING,
        "LANDING",
        1.5 * 1e6,   // 1.5ms mode processing
        1.8 * 1e6,   // 1.8ms engagement
        1.0 * 1e6,   // 1.0ms disengagement
        2.2 * 1e6,   // 2.2ms control law computation
        1.2 * 1e6,   // 1.2ms guidance computation
        0.6 * 1e6,   // 0.6ms safety check
        1.5 * 1e6,   // 1.5ms transition in
        1.2 * 1e6,   // 1.2ms transition out
        8.0 * 1e6,   // 8.0ms total cycle contribution
        DesignAssuranceLevel::DAL_A,
        "FR-FCC-04",
        {"FR-FCC-04", "SR-FCC-01", "PR-FCC-01"},
        false, 0.0, config_.default_safety_margin, ""
    });

    // ROLLOUT mode
    registerModeBound({
        AutopilotMode::ROLLOUT,
        "ROLLOUT",
        1.2 * 1e6,   // 1.2ms mode processing
        1.5 * 1e6,   // 1.5ms engagement
        0.8 * 1e6,   // 0.8ms disengagement
        1.8 * 1e6,   // 1.8ms control law computation
        1.0 * 1e6,   // 1.0ms guidance computation
        0.5 * 1e6,   // 0.5ms safety check
        1.2 * 1e6,   // 1.2ms transition in
        1.0 * 1e6,   // 1.0ms transition out
        6.5 * 1e6,   // 6.5ms total cycle contribution
        DesignAssuranceLevel::DAL_B,
        "FR-FCC-04",
        {"FR-FCC-04", "SR-FCC-01"},
        false, 0.0, config_.default_safety_margin, ""
    });

    // EMERGENCY_DESCENT mode - DAL A, must be fast
    registerModeBound({
        AutopilotMode::EMERGENCY_DESCENT,
        "EMERGENCY_DESCENT",
        0.8 * 1e6,   // 0.8ms mode processing (fast)
        0.8 * 1e6,   // 0.8ms engagement (very fast)
        0.3 * 1e6,   // 0.3ms disengagement
        1.2 * 1e6,   // 1.2ms control law computation
        0.5 * 1e6,   // 0.5ms guidance computation
        0.4 * 1e6,   // 0.4ms safety check
        0.6 * 1e6,   // 0.6ms transition in (fast)
        0.5 * 1e6,   // 0.5ms transition out
        4.0 * 1e6,   // 4.0ms total cycle contribution
        DesignAssuranceLevel::DAL_A,  // DAL A emergency
        "FR-FEP-05",
        {"FR-FEP-05", "SR-FEP-01", "PR-FEP-01"},
        false, 0.0, config_.default_safety_margin, ""
    });

    // WINDSHEAR_ESCAPE mode - DAL A, critical timing
    registerModeBound({
        AutopilotMode::WINDSHEAR_ESCAPE,
        "WINDSHEAR_ESCAPE",
        0.6 * 1e6,   // 0.6ms mode processing (very fast)
        0.5 * 1e6,   // 0.5ms engagement (immediate)
        0.2 * 1e6,   // 0.2ms disengagement
        1.0 * 1e6,   // 1.0ms control law computation
        0.4 * 1e6,   // 0.4ms guidance computation
        0.3 * 1e6,   // 0.3ms safety check
        0.4 * 1e6,   // 0.4ms transition in (immediate)
        0.3 * 1e6,   // 0.3ms transition out
        3.0 * 1e6,   // 3.0ms total cycle contribution
        DesignAssuranceLevel::DAL_A,  // DAL A windshear escape
        "FR-FEP-05",
        {"FR-FEP-05", "SR-FEP-01", "PR-FEP-01", "FR-FEP-06"},
        false, 0.0, config_.default_safety_margin, ""
    });

    // VERTICAL_SPEED mode
    registerModeBound({
        AutopilotMode::VERTICAL_SPEED,
        "VERTICAL_SPEED",
        0.7 * 1e6,   // 0.7ms mode processing
        1.5 * 1e6,   // 1.5ms engagement
        0.5 * 1e6,   // 0.5ms disengagement
        1.0 * 1e6,   // 1.0ms control law computation
        0.5 * 1e6,   // 0.5ms guidance computation
        0.3 * 1e6,   // 0.3ms safety check
        1.0 * 1e6,   // 1.0ms transition in
        0.8 * 1e6,   // 0.8ms transition out
        3.8 * 1e6,   // 3.8ms total cycle contribution
        DesignAssuranceLevel::DAL_B,
        "FR-FCC-04",
        {"FR-FCC-04", "FR-AFDM-03"},
        false, 0.0, config_.default_safety_margin, ""
    });

    // FLIGHT_LEVEL_CHANGE mode
    registerModeBound({
        AutopilotMode::FLIGHT_LEVEL_CHANGE,
        "FLIGHT_LEVEL_CHANGE",
        0.9 * 1e6,   // 0.9ms mode processing
        1.8 * 1e6,   // 1.8ms engagement
        0.6 * 1e6,   // 0.6ms disengagement
        1.3 * 1e6,   // 1.3ms control law computation
        0.7 * 1e6,   // 0.7ms guidance computation
        0.4 * 1e6,   // 0.4ms safety check
        1.2 * 1e6,   // 1.2ms transition in
        1.0 * 1e6,   // 1.0ms transition out
        5.1 * 1e6,   // 5.1ms total cycle contribution
        DesignAssuranceLevel::DAL_B,
        "FR-FCC-04",
        {"FR-FCC-04", "FR-AFDM-03", "FR-AFDM-04"},
        false, 0.0, config_.default_safety_margin, ""
    });

    // NAVIGATION mode
    registerModeBound({
        AutopilotMode::NAVIGATION,
        "NAVIGATION",
        0.8 * 1e6,   // 0.8ms mode processing
        1.6 * 1e6,   // 1.6ms engagement
        0.5 * 1e6,   // 0.5ms disengagement
        1.2 * 1e6,   // 1.2ms control law computation
        0.6 * 1e6,   // 0.6ms guidance computation
        0.3 * 1e6,   // 0.3ms safety check
        1.0 * 1e6,   // 1.0ms transition in
        0.8 * 1e6,   // 0.8ms transition out
        4.2 * 1e6,   // 4.2ms total cycle contribution
        DesignAssuranceLevel::DAL_B,
        "FR-AFDM-02",
        {"FR-AFDM-02", "IR-AFDM-04"},
        false, 0.0, config_.default_safety_margin, ""
    });
}

void ModeWCETBoundsSpecification::registerDefaultTransitionBounds() {
    // Register WCET bounds for key mode transitions per FR-AFDM-04

    // CLIMB to ALTITUDE_HOLD transition (automatic per FR-AFDM-04)
    registerTransitionBound({
        AutopilotMode::CLIMB, AutopilotMode::ALTITUDE_HOLD,
        "CLIMB_TO_ALT_HOLD",
        0.3 * 1e6,   // 0.3ms validation
        0.4 * 1e6,   // 0.4ms state transfer
        0.8 * 1e6,   // 0.8ms control law handover
        0.2 * 1e6,   // 0.2ms annunciation
        1.7 * 1e6,   // 1.7ms total
        DesignAssuranceLevel::DAL_B,
        "FR-AFDM-04",
        false, 0.0
    });

    // DESCENT to ALTITUDE_HOLD transition
    registerTransitionBound({
        AutopilotMode::DESCENT, AutopilotMode::ALTITUDE_HOLD,
        "DESCENT_TO_ALT_HOLD",
        0.3 * 1e6,
        0.4 * 1e6,
        0.8 * 1e6,
        0.2 * 1e6,
        1.7 * 1e6,
        DesignAssuranceLevel::DAL_B,
        "FR-AFDM-04",
        false, 0.0
    });

    // APPROACH to GO_AROUND transition (critical, DAL A)
    registerTransitionBound({
        AutopilotMode::APPROACH, AutopilotMode::GO_AROUND,
        "APPROACH_TO_GA",
        0.2 * 1e6,   // 0.2ms validation (fast)
        0.3 * 1e6,   // 0.3ms state transfer (fast)
        0.6 * 1e6,   // 0.6ms control law handover (fast)
        0.15 * 1e6,  // 0.15ms annunciation
        1.25 * 1e6,  // 1.25ms total (fast for safety)
        DesignAssuranceLevel::DAL_A,
        "FR-AFDM-04",
        false, 0.0
    });

    // AUTOLAND to GO_AROUND transition (critical, DAL A)
    registerTransitionBound({
        AutopilotMode::AUTOLAND, AutopilotMode::GO_AROUND,
        "AUTOLAND_TO_GA",
        0.2 * 1e6,
        0.3 * 1e6,
        0.6 * 1e6,
        0.15 * 1e6,
        1.25 * 1e6,
        DesignAssuranceLevel::DAL_A,
        "FR-AFDM-04",
        false, 0.0
    });

    // LANDING to GO_AROUND transition
    registerTransitionBound({
        AutopilotMode::LANDING, AutopilotMode::GO_AROUND,
        "LANDING_TO_GA",
        0.2 * 1e6,
        0.3 * 1e6,
        0.6 * 1e6,
        0.15 * 1e6,
        1.25 * 1e6,
        DesignAssuranceLevel::DAL_A,
        "FR-AFDM-04",
        false, 0.0
    });

    // Any mode to WINDSHEAR_ESCAPE (emergency, fastest)
    for (int i = 0; i <= static_cast<int>(AutopilotMode::NAVIGATION); ++i) {
        AutopilotMode from_mode = static_cast<AutopilotMode>(i);
        if (from_mode != AutopilotMode::WINDSHEAR_ESCAPE) {
            std::string transition_id = getModeNameString(from_mode) + "_TO_WINDSHEAR";
            registerTransitionBound({
                from_mode, AutopilotMode::WINDSHEAR_ESCAPE,
                transition_id,
                0.1 * 1e6,   // 0.1ms validation (immediate)
                0.15 * 1e6,  // 0.15ms state transfer
                0.4 * 1e6,   // 0.4ms control law handover
                0.1 * 1e6,   // 0.1ms annunciation
                0.75 * 1e6,  // 0.75ms total (emergency speed)
                DesignAssuranceLevel::DAL_A,
                "FR-FEP-05",
                false, 0.0
            });
        }
    }

    // Any mode to EMERGENCY_DESCENT
    for (int i = 0; i <= static_cast<int>(AutopilotMode::NAVIGATION); ++i) {
        AutopilotMode from_mode = static_cast<AutopilotMode>(i);
        if (from_mode != AutopilotMode::EMERGENCY_DESCENT) {
            std::string transition_id = getModeNameString(from_mode) + "_TO_EMERGENCY";
            registerTransitionBound({
                from_mode, AutopilotMode::EMERGENCY_DESCENT,
                transition_id,
                0.15 * 1e6,
                0.2 * 1e6,
                0.5 * 1e6,
                0.1 * 1e6,
                0.95 * 1e6,
                DesignAssuranceLevel::DAL_A,
                "FR-FEP-05",
                false, 0.0
            });
        }
    }

    // LNAV_VNAV to APPROACH transition
    registerTransitionBound({
        AutopilotMode::LNAV_VNAV, AutopilotMode::APPROACH,
        "LNAV_VNAV_TO_APPROACH",
        0.4 * 1e6,
        0.5 * 1e6,
        1.0 * 1e6,
        0.25 * 1e6,
        2.15 * 1e6,
        DesignAssuranceLevel::DAL_B,
        "FR-AFDM-04",
        false, 0.0
    });

    // APPROACH to AUTOLAND transition
    registerTransitionBound({
        AutopilotMode::APPROACH, AutopilotMode::AUTOLAND,
        "APPROACH_TO_AUTOLAND",
        0.5 * 1e6,
        0.6 * 1e6,
        1.2 * 1e6,
        0.25 * 1e6,
        2.55 * 1e6,
        DesignAssuranceLevel::DAL_A,
        "FR-FCC-04",
        false, 0.0
    });

    // AUTOLAND to LANDING transition
    registerTransitionBound({
        AutopilotMode::AUTOLAND, AutopilotMode::LANDING,
        "AUTOLAND_TO_LANDING",
        0.4 * 1e6,
        0.5 * 1e6,
        1.0 * 1e6,
        0.2 * 1e6,
        2.1 * 1e6,
        DesignAssuranceLevel::DAL_A,
        "FR-FCC-04",
        false, 0.0
    });

    // LANDING to ROLLOUT transition
    registerTransitionBound({
        AutopilotMode::LANDING, AutopilotMode::ROLLOUT,
        "LANDING_TO_ROLLOUT",
        0.3 * 1e6,
        0.4 * 1e6,
        0.8 * 1e6,
        0.2 * 1e6,
        1.7 * 1e6,
        DesignAssuranceLevel::DAL_B,
        "FR-FCC-04",
        false, 0.0
    });
}

StatusCode ModeWCETBoundsSpecification::registerModeBound(const ModeWCETBound& bound) {
    std::lock_guard<std::mutex> lock(data_mutex_);

    // Apply safety margin to get safe upper bound
    ModeWCETBound safe_bound = bound;
    safe_bound.total_mode_cycle_wcet_ns = applyWCETSafetyMargin(
        bound.total_mode_cycle_wcet_ns, bound.dal);
    safe_bound.validated = false;
    safe_bound.measured_max_ns = 0.0;
    safe_bound.measurement_sample_count = 0;
    safe_bound.measurement_source = "none";
    safe_bound.validation_evidence_path.clear();

    mode_bounds_[bound.mode] = safe_bound;
    return StatusCode::SUCCESS;
}

StatusCode ModeWCETBoundsSpecification::registerTransitionBound(
    const ModeTransitionWCETBound& bound) {
    std::lock_guard<std::mutex> lock(data_mutex_);

    std::string key = std::to_string(static_cast<int>(bound.from_mode)) + ":" +
                      std::to_string(static_cast<int>(bound.to_mode));

    // Apply safety margin
    ModeTransitionWCETBound safe_bound = bound;
    safe_bound.total_transition_wcet_ns = applyWCETSafetyMargin(
        bound.total_transition_wcet_ns, bound.dal);
    safe_bound.validated = false;
    safe_bound.measured_max_ns = 0.0;
    safe_bound.measurement_sample_count = 0;

    transition_bounds_[key] = safe_bound;
    return StatusCode::SUCCESS;
}

std::optional<ModeWCETBound> ModeWCETBoundsSpecification::getModeBound(
    AutopilotMode mode) const {
    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = mode_bounds_.find(mode);
    if (it != mode_bounds_.end()) {
        return it->second;
    }
    return std::nullopt;
}

std::optional<ModeTransitionWCETBound> ModeWCETBoundsSpecification::getTransitionBound(
    AutopilotMode from_mode,
    AutopilotMode to_mode) const {
    std::lock_guard<std::mutex> lock(data_mutex_);

    std::string key = std::to_string(static_cast<int>(from_mode)) + ":" +
                      std::to_string(static_cast<int>(to_mode));

    auto it = transition_bounds_.find(key);
    if (it != transition_bounds_.end()) {
        return it->second;
    }
    return std::nullopt;
}

std::map<AutopilotMode, ModeWCETBound> ModeWCETBoundsSpecification::getAllModeBounds() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return mode_bounds_;
}

std::vector<ModeTransitionWCETBound> ModeWCETBoundsSpecification::getAllTransitionBounds() const {
    std::lock_guard<std::mutex> lock(data_mutex_);

    std::vector<ModeTransitionWCETBound> result;
    for (const auto& pair : transition_bounds_) {
        result.push_back(pair.second);
    }
    return result;
}

void ModeWCETBoundsSpecification::recordExecutionSample(const ModeWCETSample& sample) {
    if (!std::isfinite(sample.execution_time_ns) || sample.execution_time_ns <= 0.0) {
        return;
    }

    std::function<void(AutopilotMode, double, double)> callback;
    double bound_ns = 0.0;
    bool violation = false;

    {
        std::lock_guard<std::mutex> lock(data_mutex_);

        auto& samples = execution_samples_[sample.mode];
        samples.push_back(sample);
        constexpr size_t maximum_retained_samples = 100000;
        if (samples.size() > maximum_retained_samples) {
            samples.erase(samples.begin());
        }

        auto bound_it = mode_bounds_.find(sample.mode);
        if (bound_it == mode_bounds_.end()) {
            return;
        }

        auto& bound = bound_it->second;
        bound.measured_max_ns = std::max(bound.measured_max_ns, sample.execution_time_ns);
        bound.measurement_sample_count = samples.size();
        bound.measurement_source = "runtime_steady_clock";
        bound.validated = false;

        if (runtime_monitoring_enabled_.load() &&
            sample.execution_time_ns > bound.total_mode_cycle_wcet_ns) {
            wcet_violations_[sample.mode]++;
            bound_ns = bound.total_mode_cycle_wcet_ns;
            callback = violation_callback_;
            violation = true;
        }
    }

    if (violation && callback) {
        callback(sample.mode, sample.execution_time_ns, bound_ns);
    }
}

void ModeWCETBoundsSpecification::recordTransitionExecutionSample(
    AutopilotMode from_mode,
    AutopilotMode to_mode,
    double execution_time_ns,
    const std::string& execution_path) {
    if (!std::isfinite(execution_time_ns) || execution_time_ns <= 0.0) {
        return;
    }

    const std::string key = std::to_string(static_cast<int>(from_mode)) + ":" +
                            std::to_string(static_cast<int>(to_mode));
    std::lock_guard<std::mutex> lock(data_mutex_);

    auto bound_it = transition_bounds_.find(key);
    if (bound_it == transition_bounds_.end()) {
        return;
    }

    auto& samples = transition_execution_samples_[key];
    samples.push_back({
        to_mode,
        std::chrono::steady_clock::now(),
        execution_time_ns,
        execution_path,
        true,
        from_mode,
        measurement_sequence_.fetch_add(1)
    });

    constexpr size_t maximum_retained_samples = 100000;
    if (samples.size() > maximum_retained_samples) {
        samples.erase(samples.begin());
    }

    auto& bound = bound_it->second;
    bound.measured_max_ns = std::max(bound.measured_max_ns, execution_time_ns);
    bound.measurement_sample_count = samples.size();
    bound.validated = false;
}

uint64_t ModeWCETBoundsSpecification::startModeMeasurement(AutopilotMode mode) {
    uint64_t handle = measurement_sequence_.fetch_add(1);

    std::lock_guard<std::mutex> lock(data_mutex_);
    active_measurements_[handle] = {
        mode,
        std::chrono::steady_clock::now(),
        handle,
        true
    };

    return handle;
}

void ModeWCETBoundsSpecification::stopModeMeasurement(
    uint64_t handle,
    const std::string& execution_path) {

    auto end_time = std::chrono::steady_clock::now();

    std::optional<ModeWCETSample> sample;
    {
        std::lock_guard<std::mutex> lock(data_mutex_);

        auto it = active_measurements_.find(handle);
        if (it == active_measurements_.end() || !it->second.active) {
            return;
        }

        auto duration = std::chrono::duration_cast<std::chrono::nanoseconds>(
            end_time - it->second.start_time);

        sample = ModeWCETSample{
            it->second.mode,
            end_time,
            static_cast<double>(duration.count()),
            execution_path,
            false,
            AutopilotMode::NONE,
            it->second.sequence
        };

        active_measurements_.erase(it);
    }

    if (sample.has_value()) {
        recordExecutionSample(*sample);
    }
}

bool ModeWCETBoundsSpecification::isWCETViolation(
    AutopilotMode mode,
    double execution_time_ns) const {
    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = mode_bounds_.find(mode);
    if (it != mode_bounds_.end()) {
        return execution_time_ns > it->second.total_mode_cycle_wcet_ns;
    }
    return false;
}

bool ModeWCETBoundsSpecification::isTransitionWCETViolation(
    AutopilotMode from_mode,
    AutopilotMode to_mode,
    double execution_time_ns) const {
    std::lock_guard<std::mutex> lock(data_mutex_);

    std::string key = std::to_string(static_cast<int>(from_mode)) + ":" +
                      std::to_string(static_cast<int>(to_mode));

    auto it = transition_bounds_.find(key);
    if (it != transition_bounds_.end()) {
        return execution_time_ns > it->second.total_transition_wcet_ns;
    }
    return false;
}

ModeWCETComplianceResult ModeWCETBoundsSpecification::assessModeCompliance(
    AutopilotMode mode) const {
    std::lock_guard<std::mutex> lock(data_mutex_);

    ModeWCETComplianceResult result;
    result.mode = mode;
    result.assessment_time = std::chrono::system_clock::now();

    auto bound_it = mode_bounds_.find(mode);
    if (bound_it == mode_bounds_.end()) {
        result.compliant = false;
        result.violations.push_back("No WCET bound registered for mode");
        return result;
    }

    result.wcet_bound_ns = bound_it->second.total_mode_cycle_wcet_ns;
    result.requirement_id = bound_it->second.requirement_id;
    result.evidence_validated = bound_it->second.validated;
    result.sample_count = bound_it->second.measurement_sample_count;

    auto samples_it = execution_samples_.find(mode);
    if (samples_it == execution_samples_.end() || samples_it->second.empty()) {
        result.compliant = false;
        result.measurement_available = false;
        result.observed_within_bound = false;
        result.measured_max_ns = 0.0;
        result.margin_remaining_ns = 0.0;
        result.margin_percentage = 0.0;
        result.violations.push_back("No runtime timing samples are available");
        return result;
    }

    // Find maximum measured execution time
    double max_measured = 0.0;
    for (const auto& sample : samples_it->second) {
        max_measured = std::max(max_measured, sample.execution_time_ns);
    }

    result.measured_max_ns = max_measured;
    result.margin_remaining_ns = result.wcet_bound_ns - max_measured;
    result.measurement_available = true;
    result.sample_count = samples_it->second.size();
    result.observed_within_bound = max_measured <= result.wcet_bound_ns;
    result.margin_percentage = result.wcet_bound_ns > 0.0
        ? (result.margin_remaining_ns / result.wcet_bound_ns) * 100.0
        : 0.0;
    result.compliant = result.observed_within_bound && result.evidence_validated;

    if (!result.observed_within_bound) {
        std::ostringstream oss;
        oss << "WCET violation: measured " << std::fixed << std::setprecision(2)
            << (max_measured / 1e6) << "ms exceeds bound "
            << (result.wcet_bound_ns / 1e6) << "ms";
        result.violations.push_back(oss.str());
    }

    if (!result.evidence_validated) {
        result.violations.push_back("Runtime timing is not supported by validation evidence");
    }

    return result;
}

std::vector<ModeWCETComplianceResult> ModeWCETBoundsSpecification::assessAllModesCompliance() const {
    std::vector<ModeWCETComplianceResult> results;

    // Get all modes without holding the lock during assessment
    std::vector<AutopilotMode> modes;
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        for (const auto& pair : mode_bounds_) {
            modes.push_back(pair.first);
        }
    }

    for (const auto& mode : modes) {
        results.push_back(assessModeCompliance(mode));
    }

    return results;
}

bool ModeWCETBoundsSpecification::verifyCycleTimeBudget(
    AutopilotMode active_mode,
    bool pending_transition) const {
    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = mode_bounds_.find(active_mode);
    if (it == mode_bounds_.end()) {
        return false;
    }

    double total_wcet = it->second.total_mode_cycle_wcet_ns;

    if (pending_transition) {
        total_wcet += it->second.transition_out_wcet_ns;
    }

    return total_wcet <= config_.cycle_time_budget_ns;
}

double ModeWCETBoundsSpecification::getTotalModeWCET(
    AutopilotMode mode,
    bool include_transition) const {
    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = mode_bounds_.find(mode);
    if (it == mode_bounds_.end()) {
        return 0.0;
    }

    double total = it->second.total_mode_cycle_wcet_ns;
    if (include_transition) {
        total += it->second.transition_in_wcet_ns;
    }

    return total;
}

void ModeWCETBoundsSpecification::registerWithWCETTools(WCETAnalysisTools& wcet_tools) {
    std::lock_guard<std::mutex> lock(data_mutex_);

    for (const auto& pair : mode_bounds_) {
        const auto& bound = pair.second;

        // Register mode processing WCET requirement
        std::string req_id = "MODE-WCET-" + bound.mode_name + "-PROC";
        std::string func_name = "AutopilotFlightDirector::process" + bound.mode_name + "Mode";

        wcet_tools.registerRequirement({
            req_id,
            func_name,
            "AutopilotFlightDirector",
            bound.mode_processing_wcet_ns,
            bound.dal,
            "Mode " + bound.mode_name + " processing WCET bound per " + bound.requirement_id,
            true
        });

        // Register control law computation WCET requirement
        if (bound.control_law_computation_wcet_ns > 0) {
            req_id = "MODE-WCET-" + bound.mode_name + "-CTRL";
            func_name = "AutopilotFlightDirector::compute" + bound.mode_name + "ControlLaw";

            wcet_tools.registerRequirement({
                req_id,
                func_name,
                "AutopilotFlightDirector",
                bound.control_law_computation_wcet_ns,
                bound.dal,
                "Mode " + bound.mode_name + " control law computation WCET bound",
                true
            });
        }

        // Register total cycle WCET requirement
        req_id = "MODE-WCET-" + bound.mode_name + "-TOTAL";
        func_name = "AutopilotFlightDirector::execute" + bound.mode_name + "Cycle";

        wcet_tools.registerRequirement({
            req_id,
            func_name,
            "AutopilotFlightDirector",
            bound.total_mode_cycle_wcet_ns,
            bound.dal,
            "Mode " + bound.mode_name + " total cycle WCET bound per PR-FCC-01",
            true
        });
    }
}

void ModeWCETBoundsSpecification::registerWithFormalWCET(FormalWCETAnalysis& formal_wcet) {
    std::lock_guard<std::mutex> lock(data_mutex_);

    for (const auto& pair : mode_bounds_) {
        const auto& bound = pair.second;

        // Add formal timing constraint for each mode
        FormalWCETAnalysis::FormalConstraint constraint;
        constraint.id = "FORMAL-MODE-WCET-" + bound.mode_name;
        constraint.type = FormalWCETAnalysis::ConstraintType::EXECUTION_TIME_BOUND;
        constraint.scope = "AutopilotFlightDirector::process" + bound.mode_name + "Mode";
        constraint.bound_ns = bound.total_mode_cycle_wcet_ns;
        constraint.formal_expression = "wcet(process" + bound.mode_name + "Mode) <= " +
                                       std::to_string(static_cast<long long>(bound.total_mode_cycle_wcet_ns));
        constraint.dal = bound.dal;
        constraint.verified = false;
        constraint.proof_artifact = "";

        formal_wcet.addConstraint(constraint);
    }
}

StatusCode ModeWCETBoundsSpecification::generateCertificationEvidence(
    const std::string& output_path) {
    if (output_path.empty()) {
        return StatusCode::INVALID_PARAMETER;
    }

    std::error_code filesystem_error;
    std::filesystem::create_directories(output_path, filesystem_error);
    if (filesystem_error) {
        return StatusCode::FILE_ERROR;
    }

    std::lock_guard<std::mutex> lock(data_mutex_);

    std::ofstream file(output_path + "/mode_wcet_bounds_evidence.xml");
    if (!file.is_open()) {
        return StatusCode::FILE_ERROR;
    }

    auto now = std::chrono::system_clock::now();
    auto now_time_t = std::chrono::system_clock::to_time_t(now);

    file << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    file << "<ModeWCETBoundsEvidence>\n";
    file << "  <GenerationTime>" << std::ctime(&now_time_t) << "</GenerationTime>\n";
    file << "  <Standard>DO-178C</Standard>\n";
    file << "  <Requirements>\n";
    file << "    <Requirement id=\"PR-FCC-01\">20ms cycle time</Requirement>\n";
    file << "    <Requirement id=\"PR-AFDM-01\">1 second mode engagement</Requirement>\n";
    file << "    <Requirement id=\"DR-FCC-04\">Deterministic WCET analysis</Requirement>\n";
    file << "    <Requirement id=\"CR-PT-05\">WCET analysis for time critical functions</Requirement>\n";
    file << "  </Requirements>\n\n";

    file << "  <ModeBounds>\n";
    for (const auto& pair : mode_bounds_) {
        const auto& bound = pair.second;
        file << "    <ModeBound mode=\"" << bound.mode_name << "\">\n";
        file << "      <DAL>" << (bound.dal == DesignAssuranceLevel::DAL_A ? "A" : "B")
             << "</DAL>\n";
        file << "      <RequirementID>" << bound.requirement_id << "</RequirementID>\n";
        file << "      <ModeProcessingWCET_ms>"
             << std::fixed << std::setprecision(3) << (bound.mode_processing_wcet_ns / 1e6)
             << "</ModeProcessingWCET_ms>\n";
        file << "      <ControlLawWCET_ms>"
             << std::fixed << std::setprecision(3) << (bound.control_law_computation_wcet_ns / 1e6)
             << "</ControlLawWCET_ms>\n";
        file << "      <GuidanceWCET_ms>"
             << std::fixed << std::setprecision(3) << (bound.guidance_computation_wcet_ns / 1e6)
             << "</GuidanceWCET_ms>\n";
        file << "      <SafetyCheckWCET_ms>"
             << std::fixed << std::setprecision(3) << (bound.safety_check_wcet_ns / 1e6)
             << "</SafetyCheckWCET_ms>\n";
        file << "      <TotalCycleWCET_ms>"
             << std::fixed << std::setprecision(3) << (bound.total_mode_cycle_wcet_ns / 1e6)
             << "</TotalCycleWCET_ms>\n";
        file << "      <SafetyMargin>" << std::fixed << std::setprecision(2)
             << (bound.safety_margin * 100) << "%</SafetyMargin>\n";
        file << "      <Validated>" << (bound.validated ? "true" : "false") << "</Validated>\n";
        file << "      <MeasuredMax_ns>" << std::fixed << std::setprecision(3)
             << bound.measured_max_ns << "</MeasuredMax_ns>\n";
        file << "      <MeasurementSampleCount>" << bound.measurement_sample_count
             << "</MeasurementSampleCount>\n";
        file << "      <MeasurementSource>" << bound.measurement_source
             << "</MeasurementSource>\n";
        file << "      <ValidationEvidencePath>" << bound.validation_evidence_path
             << "</ValidationEvidencePath>\n";
        file << "      <TracedRequirements>\n";
        for (const auto& req : bound.traced_requirements) {
            file << "        <Requirement>" << req << "</Requirement>\n";
        }
        file << "      </TracedRequirements>\n";
        file << "    </ModeBound>\n";
    }
    file << "  </ModeBounds>\n\n";

    file << "  <TransitionBounds>\n";
    for (const auto& pair : transition_bounds_) {
        const auto& bound = pair.second;
        file << "    <TransitionBound id=\"" << bound.transition_id << "\">\n";
        file << "      <FromMode>" << getModeNameString(bound.from_mode) << "</FromMode>\n";
        file << "      <ToMode>" << getModeNameString(bound.to_mode) << "</ToMode>\n";
        file << "      <DAL>" << (bound.dal == DesignAssuranceLevel::DAL_A ? "A" : "B")
             << "</DAL>\n";
        file << "      <ValidationWCET_ms>"
             << std::fixed << std::setprecision(3) << (bound.validation_check_wcet_ns / 1e6)
             << "</ValidationWCET_ms>\n";
        file << "      <StateTransferWCET_ms>"
             << std::fixed << std::setprecision(3) << (bound.state_transfer_wcet_ns / 1e6)
             << "</StateTransferWCET_ms>\n";
        file << "      <ControlHandoverWCET_ms>"
             << std::fixed << std::setprecision(3) << (bound.control_law_handover_wcet_ns / 1e6)
             << "</ControlHandoverWCET_ms>\n";
        file << "      <TotalTransitionWCET_ms>"
             << std::fixed << std::setprecision(3) << (bound.total_transition_wcet_ns / 1e6)
             << "</TotalTransitionWCET_ms>\n";
        file << "      <Validated>" << (bound.validated ? "true" : "false") << "</Validated>\n";
        file << "      <MeasuredMax_ns>" << std::fixed << std::setprecision(3)
             << bound.measured_max_ns << "</MeasuredMax_ns>\n";
        file << "      <MeasurementSampleCount>" << bound.measurement_sample_count
             << "</MeasurementSampleCount>\n";
        file << "      <RequirementID>" << bound.requirement_id << "</RequirementID>\n";
        file << "    </TransitionBound>\n";
    }
    file << "  </TransitionBounds>\n";

    file << "</ModeWCETBoundsEvidence>\n";
    file.close();

    return StatusCode::SUCCESS;
}

StatusCode ModeWCETBoundsSpecification::generateRequirementsTraceability(
    const std::string& output_path) {
    std::lock_guard<std::mutex> lock(data_mutex_);

    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::FILE_ERROR;
    }

    file << "Mode WCET Bounds Requirements Traceability Matrix\n";
    file << "================================================\n\n";
    file << "Generated: " << __DATE__ << " " << __TIME__ << "\n\n";

    file << "| Mode | WCET (ms) | DAL | Primary Req | Traced Requirements |\n";
    file << "|------|-----------|-----|-------------|--------------------|\n";

    for (const auto& pair : mode_bounds_) {
        const auto& bound = pair.second;
        file << "| " << bound.mode_name << " | "
             << std::fixed << std::setprecision(2) << (bound.total_mode_cycle_wcet_ns / 1e6)
             << " | " << (bound.dal == DesignAssuranceLevel::DAL_A ? "A" : "B")
             << " | " << bound.requirement_id << " | ";

        for (size_t i = 0; i < bound.traced_requirements.size(); ++i) {
            if (i > 0) file << ", ";
            file << bound.traced_requirements[i];
        }
        file << " |\n";
    }

    file << "\nTransition WCET Bounds:\n";
    file << "| Transition | WCET (ms) | DAL | Requirement |\n";
    file << "|------------|-----------|-----|-------------|\n";

    for (const auto& pair : transition_bounds_) {
        const auto& bound = pair.second;
        file << "| " << bound.transition_id << " | "
             << std::fixed << std::setprecision(2) << (bound.total_transition_wcet_ns / 1e6)
             << " | " << (bound.dal == DesignAssuranceLevel::DAL_A ? "A" : "B")
             << " | " << bound.requirement_id << " |\n";
    }

    file.close();
    return StatusCode::SUCCESS;
}

std::map<AutopilotMode, uint32_t> ModeWCETBoundsSpecification::getWCETViolations() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return wcet_violations_;
}

void ModeWCETBoundsSpecification::clearViolations() {
    std::lock_guard<std::mutex> lock(data_mutex_);
    wcet_violations_.clear();
}

void ModeWCETBoundsSpecification::setViolationCallback(
    std::function<void(AutopilotMode, double, double)> callback) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    violation_callback_ = callback;
}

void ModeWCETBoundsSpecification::setRuntimeMonitoringEnabled(bool enabled) {
    runtime_monitoring_enabled_.store(enabled);
}

bool ModeWCETBoundsSpecification::isRuntimeMonitoringEnabled() const {
    return runtime_monitoring_enabled_.load();
}

ModeWCETBoundsConfig ModeWCETBoundsSpecification::getConfig() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return config_;
}

StatusCode ModeWCETBoundsSpecification::updateValidatedBound(
    AutopilotMode mode,
    double measured_max_ns,
    const std::string& evidence_path) {
    if (!std::isfinite(measured_max_ns) || measured_max_ns <= 0.0 || evidence_path.empty()) {
        return StatusCode::INVALID_PARAMETER;
    }

    std::error_code filesystem_error;
    const bool evidence_exists = std::filesystem::is_regular_file(evidence_path, filesystem_error) &&
                                  std::filesystem::file_size(evidence_path, filesystem_error) > 0;
    if (!evidence_exists || filesystem_error) {
        return StatusCode::FILE_NOT_FOUND;
    }

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = mode_bounds_.find(mode);
    if (it == mode_bounds_.end()) {
        return StatusCode::INVALID_PARAMETER;
    }

    auto samples_it = execution_samples_.find(mode);
    if (samples_it == execution_samples_.end() || samples_it->second.empty()) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    double observed_max_ns = 0.0;
    for (const auto& sample : samples_it->second) {
        observed_max_ns = std::max(observed_max_ns, sample.execution_time_ns);
    }

    if (measured_max_ns < observed_max_ns || measured_max_ns > it->second.total_mode_cycle_wcet_ns) {
        return StatusCode::ERROR_TIMING_VIOLATION;
    }

    it->second.validated = true;
    it->second.measured_max_ns = measured_max_ns;
    it->second.measurement_sample_count = samples_it->second.size();
    it->second.measurement_source = "runtime_steady_clock_with_external_evidence";
    it->second.validation_evidence_path = evidence_path;

    return StatusCode::SUCCESS;
}

std::string ModeWCETBoundsSpecification::getModeNameString(AutopilotMode mode) const {
    switch (mode) {
        case AutopilotMode::NONE: return "NONE";
        case AutopilotMode::ALTITUDE_HOLD: return "ALTITUDE_HOLD";
        case AutopilotMode::HEADING_HOLD: return "HEADING_HOLD";
        case AutopilotMode::APPROACH: return "APPROACH";
        case AutopilotMode::GO_AROUND: return "GO_AROUND";
        case AutopilotMode::CLIMB: return "CLIMB";
        case AutopilotMode::DESCENT: return "DESCENT";
        case AutopilotMode::LNAV: return "LNAV";
        case AutopilotMode::VNAV: return "VNAV";
        case AutopilotMode::LNAV_VNAV: return "LNAV_VNAV";
        case AutopilotMode::APPROACH_LNAV: return "APPROACH_LNAV";
        case AutopilotMode::APPROACH_VNAV: return "APPROACH_VNAV";
        case AutopilotMode::AUTOLAND: return "AUTOLAND";
        case AutopilotMode::LANDING: return "LANDING";
        case AutopilotMode::ROLLOUT: return "ROLLOUT";
        case AutopilotMode::EMERGENCY_DESCENT: return "EMERGENCY_DESCENT";
        case AutopilotMode::WINDSHEAR_ESCAPE: return "WINDSHEAR_ESCAPE";
        case AutopilotMode::VERTICAL_SPEED: return "VERTICAL_SPEED";
        case AutopilotMode::FLIGHT_LEVEL_CHANGE: return "FLIGHT_LEVEL_CHANGE";
        case AutopilotMode::NAVIGATION: return "NAVIGATION";
        default: return "UNKNOWN";
    }
}

DesignAssuranceLevel ModeWCETBoundsSpecification::getModeDAL(AutopilotMode mode) const {
    // DAL A for safety critical modes per SR-FEP-01, SR-AFDM-01
    switch (mode) {
        case AutopilotMode::GO_AROUND:
        case AutopilotMode::AUTOLAND:
        case AutopilotMode::LANDING:
        case AutopilotMode::EMERGENCY_DESCENT:
        case AutopilotMode::WINDSHEAR_ESCAPE:
            return DesignAssuranceLevel::DAL_A;
        default:
            return DesignAssuranceLevel::DAL_B;
    }
}

double ModeWCETBoundsSpecification::applyWCETSafetyMargin(
    double base_wcet_ns,
    DesignAssuranceLevel dal) const {
    // Apply higher safety margin for DAL A per DO-178C guidelines
    double margin = config_.default_safety_margin;
    if (dal == DesignAssuranceLevel::DAL_A) {
        margin = std::max(margin, 0.25);  // At least 25% margin for DAL A
    }
    return base_wcet_ns * (1.0 + margin);
}

// ScopedModeWCETMeasurement implementation
ScopedModeWCETMeasurement::ScopedModeWCETMeasurement(
    AutopilotMode mode,
    const std::string& execution_path)
    : execution_path_(execution_path) {
    handle_ = ModeWCETBoundsSpecification::getInstance().startModeMeasurement(mode);
}

ScopedModeWCETMeasurement::~ScopedModeWCETMeasurement() {
    ModeWCETBoundsSpecification::getInstance().stopModeMeasurement(handle_, execution_path_);
}

void ScopedModeWCETMeasurement::setExecutionPath(const std::string& path) {
    execution_path_ = path;
}

ScopedModeTransitionWCETMeasurement::ScopedModeTransitionWCETMeasurement(
    AutopilotMode from_mode,
    AutopilotMode to_mode,
    const std::string& execution_path)
    : from_mode_(from_mode)
    , to_mode_(to_mode)
    , start_time_(std::chrono::steady_clock::now())
    , execution_path_(execution_path) {
}

ScopedModeTransitionWCETMeasurement::~ScopedModeTransitionWCETMeasurement() {
    const auto elapsed = std::chrono::steady_clock::now() - start_time_;
    const double elapsed_ns = std::chrono::duration<double, std::nano>(elapsed).count();
    ModeWCETBoundsSpecification::getInstance().recordTransitionExecutionSample(
        from_mode_, to_mode_, elapsed_ns, execution_path_);
}

// ModeWCETIntegration implementation
void ModeWCETIntegration::initializeModeBounds(
    WCETAnalysisTools& wcet_tools,
    FormalWCETAnalysis& formal_wcet) {

    auto& spec = ModeWCETBoundsSpecification::getInstance();

    ModeWCETBoundsConfig config;
    config.default_safety_margin = 0.2;
    config.cycle_time_budget_ns = 20.0 * 1e6;  // 20ms per PR-FCC-01
    config.mode_processing_budget_ns = 5.0 * 1e6;
    config.transition_budget_ns = 2.0 * 1e6;
    config.enable_runtime_monitoring = true;
    config.generate_certification_evidence = true;
    config.evidence_output_directory = "./wcet_evidence";

    spec.initialize(config);
    spec.registerWithWCETTools(wcet_tools);
    spec.registerWithFormalWCET(formal_wcet);
}

void ModeWCETIntegration::registerModeWCETRequirements(WCETAnalysisTools& wcet_tools) {
    auto& spec = ModeWCETBoundsSpecification::getInstance();
    spec.registerWithWCETTools(wcet_tools);
}

void ModeWCETIntegration::registerFormalModeConstraints(FormalWCETAnalysis& formal_wcet) {
    auto& spec = ModeWCETBoundsSpecification::getInstance();
    spec.registerWithFormalWCET(formal_wcet);
}

StatusCode ModeWCETIntegration::generateCertificationPackage(const std::string& output_dir) {
    auto& spec = ModeWCETBoundsSpecification::getInstance();

    StatusCode status = spec.generateCertificationEvidence(output_dir);
    if (status != StatusCode::SUCCESS) {
        return status;
    }

    status = spec.generateRequirementsTraceability(output_dir + "/mode_wcet_traceability.md");
    return status;
}

bool ModeWCETIntegration::verifyAllModeBounds() {
    auto& spec = ModeWCETBoundsSpecification::getInstance();
    auto results = spec.assessAllModesCompliance();

    for (const auto& result : results) {
        if (!result.compliant) {
            return false;
        }
    }
    return true;
}

} // namespace ap
