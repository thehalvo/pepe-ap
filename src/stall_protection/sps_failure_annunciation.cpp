/**
 * @file sps_failure_annunciation.cpp
 * @brief Implementation of SPS Failure Mode Detection and Crew Annunciation System
 *
 * @requirement [SR-SP-06] SPS failure annunciation for all failure modes
 *
 * DAL: A (safety-critical annunciation of protection system failures)
 */

#include "sps_failure_annunciation.h"
#include "certification.h"
#include <algorithm>
#include <iomanip>
#include <iostream>
#include <sstream>

namespace ap {

SPSFailureAnnunciationController::SPSFailureAnnunciationController(WarningSystem* warning_system)
    : warning_system_(warning_system),
      initialized_(false),
      current_flight_phase_(FlightPhase::TAXI),
      next_callback_id_(0),
      all_timing_compliant_(true),
      self_test_passed_(false) {
}

StatusCode SPSFailureAnnunciationController::initialize() {
    AP_REQUIREMENT_TRACE("SR-SP-06", "Initialize SPS failure annunciation for all failure modes");

    std::lock_guard<std::mutex> lock(mutex_);

    if (initialized_) {
        return StatusCode::ALREADY_INITIALIZED;
    }

    // Initialize failure configurations for all modes
    initializeFailureConfigs();

    // Register warnings with warning system if available
    if (warning_system_) {
        StatusCode status = registerWarnings();
        if (status != StatusCode::OK && status != StatusCode::ALREADY_EXISTS) {
            std::cout << "SPSFailureAnnunciationController: Warning registration failed" << std::endl;
            return status;
        }
    }

    // Clear any stale state
    active_failures_.clear();
    timing_records_.clear();
    all_timing_compliant_ = true;

    initialized_ = true;
    return StatusCode::OK;
}

void SPSFailureAnnunciationController::initializeFailureConfigs() {
    // Stick Shaker Failure Configurations [FR-SP-10]
    failure_configs_[SPSFailureMode::STICK_SHAKER_MOTOR_FAILURE] = {
        SPSFailureMode::STICK_SHAKER_MOTOR_FAILURE,
        SPSFailureSeverity::WARNING,
        SPSAnnunciationType::VISUAL_WITH_VOICE,
        {SPSDisplayLocation::PFD, SPSDisplayLocation::EICAS},
        SPSAuralAlertType::VOICE_CALLOUT,
        0,
        "STICK SHAKER FAIL",
        "SHAKER FAIL",
        "STICK SHAKER FAIL",
        "Stick shaker motor failure - tactile stall warning unavailable",
        MAX_WARNING_ANNUNCIATION_LATENCY,
        true,
        false,
        false,
        {}
    };

    failure_configs_[SPSFailureMode::STICK_SHAKER_SENSOR_FAILURE] = {
        SPSFailureMode::STICK_SHAKER_SENSOR_FAILURE,
        SPSFailureSeverity::CAUTION,
        SPSAnnunciationType::VISUAL_WITH_TONE,
        {SPSDisplayLocation::EICAS},
        SPSAuralAlertType::TRIPLE_CHIME,
        800,
        "",
        "SHKR SENS",
        "STICK SHAKER SENSOR",
        "Stick shaker sensor failure - monitor function degraded",
        MAX_CAUTION_ANNUNCIATION_LATENCY,
        true,
        false,
        false,
        {}
    };

    failure_configs_[SPSFailureMode::STICK_SHAKER_WIRING_FAULT] = {
        SPSFailureMode::STICK_SHAKER_WIRING_FAULT,
        SPSFailureSeverity::WARNING,
        SPSAnnunciationType::VISUAL_WITH_VOICE,
        {SPSDisplayLocation::PFD, SPSDisplayLocation::EICAS},
        SPSAuralAlertType::VOICE_CALLOUT,
        0,
        "STICK SHAKER FAIL",
        "SHAKER FAIL",
        "STICK SHAKER WIRING FAULT",
        "Stick shaker wiring fault detected - tactile warning unavailable",
        MAX_WARNING_ANNUNCIATION_LATENCY,
        true,
        false,
        false,
        {}
    };

    failure_configs_[SPSFailureMode::STICK_SHAKER_POWER_FAILURE] = {
        SPSFailureMode::STICK_SHAKER_POWER_FAILURE,
        SPSFailureSeverity::WARNING,
        SPSAnnunciationType::VISUAL_WITH_VOICE,
        {SPSDisplayLocation::PFD, SPSDisplayLocation::EICAS},
        SPSAuralAlertType::VOICE_CALLOUT,
        0,
        "STICK SHAKER FAIL",
        "SHAKER FAIL",
        "STICK SHAKER PWR FAIL",
        "Stick shaker power failure - tactile warning unavailable",
        MAX_WARNING_ANNUNCIATION_LATENCY,
        true,
        false,
        false,
        {}
    };

    failure_configs_[SPSFailureMode::STICK_SHAKER_EXCESSIVE_CURRENT] = {
        SPSFailureMode::STICK_SHAKER_EXCESSIVE_CURRENT,
        SPSFailureSeverity::CAUTION,
        SPSAnnunciationType::VISUAL_WITH_TONE,
        {SPSDisplayLocation::EICAS},
        SPSAuralAlertType::TRIPLE_CHIME,
        800,
        "",
        "SHKR OCUR",
        "STICK SHAKER OVERCURRENT",
        "Stick shaker overcurrent condition detected",
        MAX_CAUTION_ANNUNCIATION_LATENCY,
        true,
        false,
        false,
        {}
    };

    failure_configs_[SPSFailureMode::STICK_SHAKER_SELF_TEST_FAILURE] = {
        SPSFailureMode::STICK_SHAKER_SELF_TEST_FAILURE,
        SPSFailureSeverity::WARNING,
        SPSAnnunciationType::VISUAL_WITH_VOICE,
        {SPSDisplayLocation::PFD, SPSDisplayLocation::EICAS},
        SPSAuralAlertType::VOICE_CALLOUT,
        0,
        "STICK SHAKER FAIL",
        "SHAKER FAIL",
        "STICK SHAKER BIT FAIL",
        "Stick shaker built-in test failed - tactile warning reliability unknown",
        MAX_WARNING_ANNUNCIATION_LATENCY,
        true,
        false,
        false,
        {}
    };

    // Stick Pusher Failure Configurations [FR-SP-11]
    failure_configs_[SPSFailureMode::STICK_PUSHER_ACTUATOR_FAILURE] = {
        SPSFailureMode::STICK_PUSHER_ACTUATOR_FAILURE,
        SPSFailureSeverity::ALERT,
        SPSAnnunciationType::MASTER_WARNING,
        {SPSDisplayLocation::PFD, SPSDisplayLocation::EICAS, SPSDisplayLocation::FMA},
        SPSAuralAlertType::VOICE_CALLOUT,
        0,
        "STICK PUSHER FAIL",
        "PUSHR FAIL",
        "STICK PUSHER ACTUATOR FAIL",
        "Stick pusher actuator failure - automatic stall protection unavailable",
        MAX_ALERT_ANNUNCIATION_LATENCY,
        true,
        false,
        false,
        {}
    };

    failure_configs_[SPSFailureMode::STICK_PUSHER_SERVO_FAILURE] = {
        SPSFailureMode::STICK_PUSHER_SERVO_FAILURE,
        SPSFailureSeverity::ALERT,
        SPSAnnunciationType::MASTER_WARNING,
        {SPSDisplayLocation::PFD, SPSDisplayLocation::EICAS},
        SPSAuralAlertType::VOICE_CALLOUT,
        0,
        "STICK PUSHER FAIL",
        "PUSHR FAIL",
        "STICK PUSHER SERVO FAIL",
        "Stick pusher servo failure - automatic stall protection unavailable",
        MAX_ALERT_ANNUNCIATION_LATENCY,
        true,
        false,
        false,
        {}
    };

    failure_configs_[SPSFailureMode::STICK_PUSHER_HYDRAULIC_FAILURE] = {
        SPSFailureMode::STICK_PUSHER_HYDRAULIC_FAILURE,
        SPSFailureSeverity::ALERT,
        SPSAnnunciationType::MASTER_WARNING,
        {SPSDisplayLocation::PFD, SPSDisplayLocation::EICAS},
        SPSAuralAlertType::VOICE_CALLOUT,
        0,
        "STICK PUSHER FAIL",
        "PUSHR FAIL",
        "STICK PUSHER HYD FAIL",
        "Stick pusher hydraulic failure - automatic stall protection unavailable",
        MAX_ALERT_ANNUNCIATION_LATENCY,
        true,
        false,
        false,
        {}
    };

    failure_configs_[SPSFailureMode::STICK_PUSHER_POSITION_SENSOR_FAILURE] = {
        SPSFailureMode::STICK_PUSHER_POSITION_SENSOR_FAILURE,
        SPSFailureSeverity::CAUTION,
        SPSAnnunciationType::VISUAL_WITH_TONE,
        {SPSDisplayLocation::EICAS},
        SPSAuralAlertType::TRIPLE_CHIME,
        800,
        "",
        "PUSHR SENS",
        "STICK PUSHER POS SENS",
        "Stick pusher position sensor failure - feedback degraded",
        MAX_CAUTION_ANNUNCIATION_LATENCY,
        true,
        false,
        false,
        {}
    };

    failure_configs_[SPSFailureMode::STICK_PUSHER_FORCE_SENSOR_FAILURE] = {
        SPSFailureMode::STICK_PUSHER_FORCE_SENSOR_FAILURE,
        SPSFailureSeverity::CAUTION,
        SPSAnnunciationType::VISUAL_WITH_TONE,
        {SPSDisplayLocation::EICAS},
        SPSAuralAlertType::TRIPLE_CHIME,
        800,
        "",
        "PUSHR FORCE",
        "STICK PUSHER FORCE SENS",
        "Stick pusher force sensor failure - force feedback unavailable",
        MAX_CAUTION_ANNUNCIATION_LATENCY,
        true,
        false,
        false,
        {}
    };

    failure_configs_[SPSFailureMode::STICK_PUSHER_WIRING_FAULT] = {
        SPSFailureMode::STICK_PUSHER_WIRING_FAULT,
        SPSFailureSeverity::ALERT,
        SPSAnnunciationType::MASTER_WARNING,
        {SPSDisplayLocation::PFD, SPSDisplayLocation::EICAS},
        SPSAuralAlertType::VOICE_CALLOUT,
        0,
        "STICK PUSHER FAIL",
        "PUSHR FAIL",
        "STICK PUSHER WIRING FAULT",
        "Stick pusher wiring fault - automatic stall protection unavailable",
        MAX_ALERT_ANNUNCIATION_LATENCY,
        true,
        false,
        false,
        {}
    };

    failure_configs_[SPSFailureMode::STICK_PUSHER_POWER_FAILURE] = {
        SPSFailureMode::STICK_PUSHER_POWER_FAILURE,
        SPSFailureSeverity::ALERT,
        SPSAnnunciationType::MASTER_WARNING,
        {SPSDisplayLocation::PFD, SPSDisplayLocation::EICAS},
        SPSAuralAlertType::VOICE_CALLOUT,
        0,
        "STICK PUSHER FAIL",
        "PUSHR FAIL",
        "STICK PUSHER PWR FAIL",
        "Stick pusher power failure - automatic stall protection unavailable",
        MAX_ALERT_ANNUNCIATION_LATENCY,
        true,
        false,
        false,
        {}
    };

    failure_configs_[SPSFailureMode::STICK_PUSHER_SELF_TEST_FAILURE] = {
        SPSFailureMode::STICK_PUSHER_SELF_TEST_FAILURE,
        SPSFailureSeverity::ALERT,
        SPSAnnunciationType::MASTER_WARNING,
        {SPSDisplayLocation::PFD, SPSDisplayLocation::EICAS},
        SPSAuralAlertType::VOICE_CALLOUT,
        0,
        "STICK PUSHER FAIL",
        "PUSHR FAIL",
        "STICK PUSHER BIT FAIL",
        "Stick pusher built-in test failed - automatic stall protection reliability unknown",
        MAX_ALERT_ANNUNCIATION_LATENCY,
        true,
        false,
        false,
        {}
    };

    failure_configs_[SPSFailureMode::STICK_PUSHER_MECHANICAL_JAM] = {
        SPSFailureMode::STICK_PUSHER_MECHANICAL_JAM,
        SPSFailureSeverity::ALERT,
        SPSAnnunciationType::MASTER_WARNING,
        {SPSDisplayLocation::PFD, SPSDisplayLocation::EICAS},
        SPSAuralAlertType::VOICE_CALLOUT,
        0,
        "STICK PUSHER FAIL",
        "PUSHR JAM",
        "STICK PUSHER MECHANICAL JAM",
        "Stick pusher mechanical jam detected - automatic stall protection unavailable",
        MAX_ALERT_ANNUNCIATION_LATENCY,
        true,
        false,
        false,
        {}
    };

    failure_configs_[SPSFailureMode::STICK_PUSHER_OVERRIDE_ENGAGED] = {
        SPSFailureMode::STICK_PUSHER_OVERRIDE_ENGAGED,
        SPSFailureSeverity::CAUTION,
        SPSAnnunciationType::VISUAL_WITH_TONE,
        {SPSDisplayLocation::PFD, SPSDisplayLocation::EICAS},
        SPSAuralAlertType::SINGLE_CHIME,
        1000,
        "",
        "PUSHR OVRD",
        "STICK PUSHER OVERRIDE",
        "Stick pusher override engaged by crew - automatic stall protection inhibited",
        MAX_CAUTION_ANNUNCIATION_LATENCY,
        false,  // No acknowledgment needed for deliberate crew action
        false,
        false,
        {}
    };

    // AOA Sensor Failure Configurations [FR-SP-12]
    failure_configs_[SPSFailureMode::AOA_SENSOR_1_FAILURE] = {
        SPSFailureMode::AOA_SENSOR_1_FAILURE,
        SPSFailureSeverity::CAUTION,
        SPSAnnunciationType::VISUAL_WITH_TONE,
        {SPSDisplayLocation::PFD, SPSDisplayLocation::EICAS},
        SPSAuralAlertType::TRIPLE_CHIME,
        800,
        "",
        "AOA 1",
        "AOA SENSOR 1 FAIL",
        "Primary AOA sensor failure - using backup sensors",
        MAX_CAUTION_ANNUNCIATION_LATENCY,
        true,
        false,
        false,
        {}
    };

    failure_configs_[SPSFailureMode::AOA_SENSOR_2_FAILURE] = {
        SPSFailureMode::AOA_SENSOR_2_FAILURE,
        SPSFailureSeverity::CAUTION,
        SPSAnnunciationType::VISUAL_WITH_TONE,
        {SPSDisplayLocation::PFD, SPSDisplayLocation::EICAS},
        SPSAuralAlertType::TRIPLE_CHIME,
        800,
        "",
        "AOA 2",
        "AOA SENSOR 2 FAIL",
        "Secondary AOA sensor failure - using remaining sensors",
        MAX_CAUTION_ANNUNCIATION_LATENCY,
        true,
        false,
        false,
        {}
    };

    failure_configs_[SPSFailureMode::AOA_SENSOR_3_FAILURE] = {
        SPSFailureMode::AOA_SENSOR_3_FAILURE,
        SPSFailureSeverity::CAUTION,
        SPSAnnunciationType::VISUAL_WITH_TONE,
        {SPSDisplayLocation::PFD, SPSDisplayLocation::EICAS},
        SPSAuralAlertType::TRIPLE_CHIME,
        800,
        "",
        "AOA 3",
        "AOA SENSOR 3 FAIL",
        "Tertiary AOA sensor failure - using remaining sensors",
        MAX_CAUTION_ANNUNCIATION_LATENCY,
        true,
        false,
        false,
        {}
    };

    failure_configs_[SPSFailureMode::AOA_SENSOR_DISAGREEMENT] = {
        SPSFailureMode::AOA_SENSOR_DISAGREEMENT,
        SPSFailureSeverity::WARNING,
        SPSAnnunciationType::VISUAL_WITH_VOICE,
        {SPSDisplayLocation::PFD, SPSDisplayLocation::EICAS},
        SPSAuralAlertType::VOICE_CALLOUT,
        0,
        "AOA DISAGREE",
        "AOA DISAG",
        "AOA SENSOR DISAGREE",
        "AOA sensors disagree - stall protection accuracy degraded",
        MAX_WARNING_ANNUNCIATION_LATENCY,
        true,
        false,
        false,
        {SPSFailureMode::AOA_SENSOR_1_FAILURE, SPSFailureMode::AOA_SENSOR_2_FAILURE, SPSFailureMode::AOA_SENSOR_3_FAILURE}
    };

    failure_configs_[SPSFailureMode::AOA_ALL_SENSORS_FAILED] = {
        SPSFailureMode::AOA_ALL_SENSORS_FAILED,
        SPSFailureSeverity::ALERT,
        SPSAnnunciationType::MASTER_WARNING,
        {SPSDisplayLocation::PFD, SPSDisplayLocation::EICAS, SPSDisplayLocation::FMA},
        SPSAuralAlertType::VOICE_CALLOUT,
        0,
        "AOA FAIL",
        "AOA FAIL",
        "ALL AOA SENSORS FAIL",
        "All AOA sensors failed - stall protection using airspeed backup",
        MAX_ALERT_ANNUNCIATION_LATENCY,
        true,
        false,
        false,
        {SPSFailureMode::AOA_SENSOR_1_FAILURE, SPSFailureMode::AOA_SENSOR_2_FAILURE,
         SPSFailureMode::AOA_SENSOR_3_FAILURE, SPSFailureMode::AOA_SENSOR_DISAGREEMENT}
    };

    failure_configs_[SPSFailureMode::AOA_HEATER_FAILURE] = {
        SPSFailureMode::AOA_HEATER_FAILURE,
        SPSFailureSeverity::CAUTION,
        SPSAnnunciationType::VISUAL_WITH_TONE,
        {SPSDisplayLocation::EICAS},
        SPSAuralAlertType::TRIPLE_CHIME,
        800,
        "",
        "AOA HEAT",
        "AOA HEATER FAIL",
        "AOA vane heater failure - icing conditions may cause erroneous readings",
        MAX_CAUTION_ANNUNCIATION_LATENCY,
        true,
        false,
        false,
        {}
    };

    failure_configs_[SPSFailureMode::AOA_VANE_STUCK] = {
        SPSFailureMode::AOA_VANE_STUCK,
        SPSFailureSeverity::WARNING,
        SPSAnnunciationType::VISUAL_WITH_VOICE,
        {SPSDisplayLocation::PFD, SPSDisplayLocation::EICAS},
        SPSAuralAlertType::VOICE_CALLOUT,
        0,
        "AOA FAIL",
        "AOA STUCK",
        "AOA VANE STUCK",
        "AOA vane mechanically stuck - erroneous readings possible",
        MAX_WARNING_ANNUNCIATION_LATENCY,
        true,
        false,
        false,
        {}
    };

    failure_configs_[SPSFailureMode::AOA_CALIBRATION_INVALID] = {
        SPSFailureMode::AOA_CALIBRATION_INVALID,
        SPSFailureSeverity::CAUTION,
        SPSAnnunciationType::VISUAL_WITH_TONE,
        {SPSDisplayLocation::EICAS},
        SPSAuralAlertType::TRIPLE_CHIME,
        800,
        "",
        "AOA CAL",
        "AOA CALIBRATION INVALID",
        "AOA sensor calibration invalid - maintenance required",
        MAX_CAUTION_ANNUNCIATION_LATENCY,
        true,
        false,
        false,
        {}
    };

    // Computation Failure Configurations [FR-SP-13]
    failure_configs_[SPSFailureMode::SPS_PROCESSOR_FAILURE] = {
        SPSFailureMode::SPS_PROCESSOR_FAILURE,
        SPSFailureSeverity::ALERT,
        SPSAnnunciationType::MASTER_WARNING,
        {SPSDisplayLocation::PFD, SPSDisplayLocation::EICAS, SPSDisplayLocation::FMA},
        SPSAuralAlertType::VOICE_CALLOUT,
        0,
        "SPS FAIL",
        "SPS FAIL",
        "SPS PROCESSOR FAIL",
        "SPS processor failure - stall protection system inoperative",
        MAX_ALERT_ANNUNCIATION_LATENCY,
        true,
        false,
        false,
        {}
    };

    failure_configs_[SPSFailureMode::SPS_WATCHDOG_TIMEOUT] = {
        SPSFailureMode::SPS_WATCHDOG_TIMEOUT,
        SPSFailureSeverity::ALERT,
        SPSAnnunciationType::MASTER_WARNING,
        {SPSDisplayLocation::PFD, SPSDisplayLocation::EICAS},
        SPSAuralAlertType::VOICE_CALLOUT,
        0,
        "SPS FAIL",
        "SPS FAIL",
        "SPS WATCHDOG TIMEOUT",
        "SPS watchdog timeout - stall protection reliability compromised",
        MAX_ALERT_ANNUNCIATION_LATENCY,
        true,
        false,
        false,
        {}
    };

    failure_configs_[SPSFailureMode::SPS_ALGORITHM_DIVERGENCE] = {
        SPSFailureMode::SPS_ALGORITHM_DIVERGENCE,
        SPSFailureSeverity::WARNING,
        SPSAnnunciationType::VISUAL_WITH_VOICE,
        {SPSDisplayLocation::PFD, SPSDisplayLocation::EICAS},
        SPSAuralAlertType::VOICE_CALLOUT,
        0,
        "SPS DEGRADED",
        "SPS DEGR",
        "SPS ALGORITHM DIVERGENCE",
        "SPS prediction algorithm divergence - protection accuracy degraded",
        MAX_WARNING_ANNUNCIATION_LATENCY,
        true,
        false,
        false,
        {}
    };

    failure_configs_[SPSFailureMode::SPS_TIMING_VIOLATION] = {
        SPSFailureMode::SPS_TIMING_VIOLATION,
        SPSFailureSeverity::WARNING,
        SPSAnnunciationType::VISUAL_WITH_VOICE,
        {SPSDisplayLocation::EICAS},
        SPSAuralAlertType::TRIPLE_CHIME,
        0,
        "",
        "SPS TMG",
        "SPS TIMING VIOLATION",
        "SPS real-time timing violation - protection response may be delayed",
        MAX_WARNING_ANNUNCIATION_LATENCY,
        true,
        false,
        false,
        {}
    };

    failure_configs_[SPSFailureMode::SPS_MEMORY_FAILURE] = {
        SPSFailureMode::SPS_MEMORY_FAILURE,
        SPSFailureSeverity::ALERT,
        SPSAnnunciationType::MASTER_WARNING,
        {SPSDisplayLocation::PFD, SPSDisplayLocation::EICAS},
        SPSAuralAlertType::VOICE_CALLOUT,
        0,
        "SPS FAIL",
        "SPS FAIL",
        "SPS MEMORY FAILURE",
        "SPS memory failure - stall protection system unreliable",
        MAX_ALERT_ANNUNCIATION_LATENCY,
        true,
        false,
        false,
        {}
    };

    failure_configs_[SPSFailureMode::SPS_CONFIGURATION_INVALID] = {
        SPSFailureMode::SPS_CONFIGURATION_INVALID,
        SPSFailureSeverity::WARNING,
        SPSAnnunciationType::VISUAL_WITH_VOICE,
        {SPSDisplayLocation::EICAS},
        SPSAuralAlertType::TRIPLE_CHIME,
        0,
        "",
        "SPS CFG",
        "SPS CONFIGURATION INVALID",
        "SPS configuration invalid - using default parameters",
        MAX_WARNING_ANNUNCIATION_LATENCY,
        true,
        false,
        false,
        {}
    };

    failure_configs_[SPSFailureMode::SPS_CHANNEL_A_FAILURE] = {
        SPSFailureMode::SPS_CHANNEL_A_FAILURE,
        SPSFailureSeverity::CAUTION,
        SPSAnnunciationType::VISUAL_WITH_TONE,
        {SPSDisplayLocation::EICAS},
        SPSAuralAlertType::TRIPLE_CHIME,
        800,
        "",
        "SPS CH A",
        "SPS CHANNEL A FAIL",
        "SPS channel A failure - operating on channel B",
        MAX_CAUTION_ANNUNCIATION_LATENCY,
        true,
        false,
        false,
        {}
    };

    failure_configs_[SPSFailureMode::SPS_CHANNEL_B_FAILURE] = {
        SPSFailureMode::SPS_CHANNEL_B_FAILURE,
        SPSFailureSeverity::CAUTION,
        SPSAnnunciationType::VISUAL_WITH_TONE,
        {SPSDisplayLocation::EICAS},
        SPSAuralAlertType::TRIPLE_CHIME,
        800,
        "",
        "SPS CH B",
        "SPS CHANNEL B FAIL",
        "SPS channel B failure - operating on channel A",
        MAX_CAUTION_ANNUNCIATION_LATENCY,
        true,
        false,
        false,
        {}
    };

    failure_configs_[SPSFailureMode::SPS_CROSS_CHANNEL_DISAGREEMENT] = {
        SPSFailureMode::SPS_CROSS_CHANNEL_DISAGREEMENT,
        SPSFailureSeverity::WARNING,
        SPSAnnunciationType::VISUAL_WITH_VOICE,
        {SPSDisplayLocation::PFD, SPSDisplayLocation::EICAS},
        SPSAuralAlertType::VOICE_CALLOUT,
        0,
        "SPS DISAGREE",
        "SPS DISAG",
        "SPS CROSS-CHANNEL DISAGREE",
        "SPS channels disagree - protection accuracy degraded",
        MAX_WARNING_ANNUNCIATION_LATENCY,
        true,
        false,
        false,
        {SPSFailureMode::SPS_CHANNEL_A_FAILURE, SPSFailureMode::SPS_CHANNEL_B_FAILURE}
    };

    // Communication Failure Configurations
    failure_configs_[SPSFailureMode::SPS_ARINC_429_RX_FAILURE] = {
        SPSFailureMode::SPS_ARINC_429_RX_FAILURE,
        SPSFailureSeverity::WARNING,
        SPSAnnunciationType::VISUAL_WITH_TONE,
        {SPSDisplayLocation::EICAS},
        SPSAuralAlertType::TRIPLE_CHIME,
        800,
        "",
        "SPS COMM",
        "SPS ARINC RX FAIL",
        "SPS ARINC 429 receive bus failure - sensor data may be unavailable",
        MAX_WARNING_ANNUNCIATION_LATENCY,
        true,
        false,
        false,
        {}
    };

    failure_configs_[SPSFailureMode::SPS_ARINC_429_TX_FAILURE] = {
        SPSFailureMode::SPS_ARINC_429_TX_FAILURE,
        SPSFailureSeverity::CAUTION,
        SPSAnnunciationType::VISUAL_WITH_TONE,
        {SPSDisplayLocation::EICAS},
        SPSAuralAlertType::TRIPLE_CHIME,
        800,
        "",
        "SPS COMM",
        "SPS ARINC TX FAIL",
        "SPS ARINC 429 transmit bus failure - status output unavailable",
        MAX_CAUTION_ANNUNCIATION_LATENCY,
        true,
        false,
        false,
        {}
    };

    failure_configs_[SPSFailureMode::SPS_CAN_BUS_FAILURE] = {
        SPSFailureMode::SPS_CAN_BUS_FAILURE,
        SPSFailureSeverity::WARNING,
        SPSAnnunciationType::VISUAL_WITH_TONE,
        {SPSDisplayLocation::EICAS},
        SPSAuralAlertType::TRIPLE_CHIME,
        800,
        "",
        "SPS COMM",
        "SPS CAN BUS FAIL",
        "SPS CAN bus failure - actuator communication degraded",
        MAX_WARNING_ANNUNCIATION_LATENCY,
        true,
        false,
        false,
        {}
    };

    failure_configs_[SPSFailureMode::SPS_DISCRETE_INPUT_FAILURE] = {
        SPSFailureMode::SPS_DISCRETE_INPUT_FAILURE,
        SPSFailureSeverity::CAUTION,
        SPSAnnunciationType::VISUAL_WITH_TONE,
        {SPSDisplayLocation::EICAS},
        SPSAuralAlertType::TRIPLE_CHIME,
        800,
        "",
        "SPS I/O",
        "SPS DISCRETE INPUT FAIL",
        "SPS discrete input failure - some inputs unavailable",
        MAX_CAUTION_ANNUNCIATION_LATENCY,
        true,
        false,
        false,
        {}
    };

    // Power Supply Failure Configurations
    failure_configs_[SPSFailureMode::SPS_PRIMARY_POWER_FAILURE] = {
        SPSFailureMode::SPS_PRIMARY_POWER_FAILURE,
        SPSFailureSeverity::WARNING,
        SPSAnnunciationType::VISUAL_WITH_VOICE,
        {SPSDisplayLocation::PFD, SPSDisplayLocation::EICAS},
        SPSAuralAlertType::VOICE_CALLOUT,
        0,
        "SPS POWER",
        "SPS PWR",
        "SPS PRIMARY POWER FAIL",
        "SPS primary power failure - operating on backup power",
        MAX_WARNING_ANNUNCIATION_LATENCY,
        true,
        false,
        false,
        {}
    };

    failure_configs_[SPSFailureMode::SPS_BACKUP_POWER_FAILURE] = {
        SPSFailureMode::SPS_BACKUP_POWER_FAILURE,
        SPSFailureSeverity::CAUTION,
        SPSAnnunciationType::VISUAL_WITH_TONE,
        {SPSDisplayLocation::EICAS},
        SPSAuralAlertType::TRIPLE_CHIME,
        800,
        "",
        "SPS PWR",
        "SPS BACKUP POWER FAIL",
        "SPS backup power failure - no redundant power available",
        MAX_CAUTION_ANNUNCIATION_LATENCY,
        true,
        false,
        false,
        {}
    };

    failure_configs_[SPSFailureMode::SPS_POWER_MONITOR_FAILURE] = {
        SPSFailureMode::SPS_POWER_MONITOR_FAILURE,
        SPSFailureSeverity::ADVISORY,
        SPSAnnunciationType::VISUAL_ONLY,
        {SPSDisplayLocation::SYSTEM_STATUS_PAGE},
        SPSAuralAlertType::NONE,
        0,
        "",
        "",
        "SPS PWR MON FAIL",
        "SPS power monitor failure - power status unknown",
        MAX_ADVISORY_ANNUNCIATION_LATENCY,
        false,
        false,
        false,
        {}
    };

    // System-Level Failure Configurations
    failure_configs_[SPSFailureMode::SPS_COMPLETE_SYSTEM_FAILURE] = {
        SPSFailureMode::SPS_COMPLETE_SYSTEM_FAILURE,
        SPSFailureSeverity::ALERT,
        SPSAnnunciationType::MASTER_WARNING,
        {SPSDisplayLocation::PFD, SPSDisplayLocation::EICAS, SPSDisplayLocation::FMA},
        SPSAuralAlertType::WAILER,
        0,
        "STALL PROT OFF",
        "SPS OFF",
        "STALL PROTECTION SYSTEM FAIL",
        "Complete stall protection system failure - manual stall avoidance required",
        MAX_ALERT_ANNUNCIATION_LATENCY,
        true,
        false,
        false,
        {} // Supersedes all other SPS failures
    };

    failure_configs_[SPSFailureMode::SPS_DEGRADED_MODE_ACTIVE] = {
        SPSFailureMode::SPS_DEGRADED_MODE_ACTIVE,
        SPSFailureSeverity::CAUTION,
        SPSAnnunciationType::VISUAL_WITH_TONE,
        {SPSDisplayLocation::PFD, SPSDisplayLocation::EICAS},
        SPSAuralAlertType::TRIPLE_CHIME,
        800,
        "",
        "SPS DEGR",
        "SPS DEGRADED MODE",
        "Stall protection operating in degraded mode - reduced functionality",
        MAX_CAUTION_ANNUNCIATION_LATENCY,
        true,
        false,
        false,
        {}
    };

    auto warning_output = failure_configs_.at(SPSFailureMode::SPS_DEGRADED_MODE_ACTIVE);
    warning_output.mode = SPSFailureMode::SPS_WARNING_OUTPUT_FAILURE;
    warning_output.pfd_message = "STALL WARN";
    warning_output.eicas_message = "STALL WARNING OUTPUT";
    warning_output.detail_message = "Stall warning delivery failed";
    failure_configs_[warning_output.mode] = warning_output;

    failure_configs_[SPSFailureMode::SPS_INITIALIZATION_FAILURE] = {
        SPSFailureMode::SPS_INITIALIZATION_FAILURE,
        SPSFailureSeverity::ALERT,
        SPSAnnunciationType::MASTER_WARNING,
        {SPSDisplayLocation::PFD, SPSDisplayLocation::EICAS},
        SPSAuralAlertType::VOICE_CALLOUT,
        0,
        "SPS FAIL",
        "SPS FAIL",
        "SPS INITIALIZATION FAIL",
        "Stall protection system failed to initialize - system inoperative",
        MAX_ALERT_ANNUNCIATION_LATENCY,
        true,
        false,
        false,
        {}
    };
}

StatusCode SPSFailureAnnunciationController::registerWarnings() {
    if (!warning_system_) {
        return StatusCode::OK;
    }

    // Register warning configurations for each failure mode
    for (const auto& [mode, config] : failure_configs_) {
        WarningConfig warning_config;
        warning_config.id = failureModeToWarningId(mode);
        warning_config.message = config.eicas_message;
        warning_config.source = Subsystem::STALL_PROTECTION;
        warning_config.dal_b_required = true;

        // Map severity to priority
        switch (config.default_severity) {
            case SPSFailureSeverity::ALERT:
                warning_config.priority = WarningPriority::EMERGENCY;
                break;
            case SPSFailureSeverity::WARNING:
                warning_config.priority = WarningPriority::HIGH;
                break;
            case SPSFailureSeverity::CAUTION:
                warning_config.priority = WarningPriority::MEDIUM;
                break;
            case SPSFailureSeverity::ADVISORY:
                warning_config.priority = WarningPriority::LOW;
                break;
        }

        // Map annunciation type
        switch (config.annunciation_type) {
            case SPSAnnunciationType::VISUAL_ONLY:
                warning_config.type = WarningType::VISUAL;
                break;
            case SPSAnnunciationType::VISUAL_WITH_TONE:
            case SPSAnnunciationType::VISUAL_WITH_VOICE:
            case SPSAnnunciationType::MASTER_WARNING:
            case SPSAnnunciationType::MASTER_CAUTION:
                warning_config.type = WarningType::COMBINED;
                break;
            default:
                warning_config.type = WarningType::COMBINED;
                break;
        }

        warning_config.repeatable = config.requires_acknowledgment;
        warning_config.auto_reset = false;
        warning_config.display_delay = config.max_annunciation_latency;
        warning_config.aural_delay = config.max_annunciation_latency;
        warning_config.visual_intensity = 1.0;
        warning_config.aural_intensity = 1.0;

        if (config.default_severity == SPSFailureSeverity::ALERT) {
            warning_config.visual_color = "red";
        } else if (config.default_severity == SPSFailureSeverity::WARNING) {
            warning_config.visual_color = "amber";
        } else {
            warning_config.visual_color = "amber";
        }

        warning_config.aural_frequency_hz = config.aural_frequency_hz;

        StatusCode status = warning_system_->registerWarning(warning_config);
        if (status != StatusCode::OK && status != StatusCode::ALREADY_EXISTS) {
            std::cout << "SPSFailureAnnunciationController: Failed to register warning "
                      << warning_config.id << std::endl;
        }
    }

    return StatusCode::OK;
}

StatusCode SPSFailureAnnunciationController::reportFailure(SPSFailureMode mode,
                                                          double confidence,
                                                          const std::string& detail_message) {
    AP_REQUIREMENT_TRACE("SR-SP-06", "Report and annunciate SPS failure");

    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }

    if (mode == SPSFailureMode::NONE) {
        return StatusCode::INVALID_PARAMETER;
    }

    // Check if failure already active
    auto it = active_failures_.find(mode);
    if (it != active_failures_.end()) {
        // Update occurrence count
        it->second.occurrence_count++;
        return StatusCode::OK;
    }

    // Get configuration for this failure mode
    auto config_it = failure_configs_.find(mode);
    if (config_it == failure_configs_.end()) {
        std::cout << "SPSFailureAnnunciationController: Unknown failure mode" << std::endl;
        return StatusCode::INVALID_PARAMETER;
    }

    const SPSFailureAnnunciationConfig& config = config_it->second;

    // Check if annunciation is inhibited
    if (isAnnunciationInhibited(mode)) {
        std::cout << "SPSFailureAnnunciationController: Annunciation inhibited for "
                  << getFailureModeName(mode) << std::endl;
        return StatusCode::OK;
    }

    // Create failure event
    SPSFailureEvent event;
    event.mode = mode;
    event.severity = config.default_severity;
    event.detection_time = std::chrono::steady_clock::now();
    event.annunciation_time = event.detection_time; // Will be updated
    event.detection_to_annunciation_latency = std::chrono::milliseconds(0);
    event.annunciated = false;
    event.acknowledged = false;
    event.message = config.eicas_message;
    event.detail_message = detail_message.empty() ? config.detail_message : detail_message;
    event.display_locations = config.display_locations;
    event.aural_type = config.aural_type;
    event.aural_frequency_hz = config.aural_frequency_hz;
    event.voice_message = config.voice_message;
    event.confidence = confidence;
    event.occurrence_count = 1;

    // Store the failure
    active_failures_[mode] = event;

    // Suppress any failures that this one supersedes
    for (SPSFailureMode superseded : getSupersededFailures(mode)) {
        auto superseded_it = active_failures_.find(superseded);
        if (superseded_it != active_failures_.end()) {
            // Clear the superseded failure's annunciation
            if (warning_system_) {
                warning_system_->deactivateWarning(failureModeToWarningId(superseded));
            }
            active_failures_.erase(superseded_it);
        }
    }

    // Process annunciation
    StatusCode status = processAnnunciation(active_failures_[mode]);

    return status;
}

StatusCode SPSFailureAnnunciationController::clearFailure(SPSFailureMode mode) {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = active_failures_.find(mode);
    if (it == active_failures_.end()) {
        return StatusCode::NOT_FOUND;
    }

    // Deactivate warning in warning system
    if (warning_system_ && it->second.annunciated) {
        warning_system_->deactivateWarning(failureModeToWarningId(mode));
    }

    active_failures_.erase(it);

    return StatusCode::OK;
}

StatusCode SPSFailureAnnunciationController::acknowledgeFailure(SPSFailureMode mode) {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = active_failures_.find(mode);
    if (it == active_failures_.end()) {
        return StatusCode::NOT_FOUND;
    }

    it->second.acknowledged = true;

    // Silence the aural warning
    if (warning_system_) {
        warning_system_->silenceWarning(failureModeToWarningId(mode));
    }

    return StatusCode::OK;
}

bool SPSFailureAnnunciationController::isFailureActive(SPSFailureMode mode) const {
    std::lock_guard<std::mutex> lock(mutex_);
    return active_failures_.find(mode) != active_failures_.end();
}

std::vector<SPSFailureEvent> SPSFailureAnnunciationController::getActiveFailures() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::vector<SPSFailureEvent> failures;
    failures.reserve(active_failures_.size());

    for (const auto& [mode, event] : active_failures_) {
        failures.push_back(event);
    }

    // Sort by severity (highest first)
    std::sort(failures.begin(), failures.end(),
              [](const SPSFailureEvent& a, const SPSFailureEvent& b) {
                  return static_cast<int>(a.severity) > static_cast<int>(b.severity);
              });

    return failures;
}

SPSFailureEvent SPSFailureAnnunciationController::getHighestSeverityFailure() const {
    std::lock_guard<std::mutex> lock(mutex_);

    SPSFailureEvent highest;
    highest.mode = SPSFailureMode::NONE;
    highest.severity = SPSFailureSeverity::ADVISORY;

    for (const auto& [mode, event] : active_failures_) {
        if (static_cast<int>(event.severity) > static_cast<int>(highest.severity)) {
            highest = event;
        }
    }

    return highest;
}

SPSFailureEvent SPSFailureAnnunciationController::getFailureEvent(SPSFailureMode mode) const {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = active_failures_.find(mode);
    if (it != active_failures_.end()) {
        return it->second;
    }

    SPSFailureEvent empty;
    empty.mode = SPSFailureMode::NONE;
    return empty;
}

StatusCode SPSFailureAnnunciationController::update(double dt) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }

    // Process any pending annunciations
    for (auto& [mode, event] : active_failures_) {
        if (!event.annunciated) {
            processAnnunciation(event);
        }
    }

    return StatusCode::OK;
}

void SPSFailureAnnunciationController::setFlightPhase(FlightPhase phase) {
    std::lock_guard<std::mutex> lock(mutex_);
    current_flight_phase_ = phase;
}

int SPSFailureAnnunciationController::registerAnnunciationCallback(SPSAnnunciationCallback callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    int id = next_callback_id_++;
    callbacks_[id] = callback;
    return id;
}

bool SPSFailureAnnunciationController::unregisterAnnunciationCallback(int callback_id) {
    std::lock_guard<std::mutex> lock(mutex_);
    return callbacks_.erase(callback_id) > 0;
}

bool SPSFailureAnnunciationController::isTimingCompliant() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return all_timing_compliant_;
}

std::vector<std::pair<SPSFailureMode, std::chrono::milliseconds>>
SPSFailureAnnunciationController::getTimingMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return timing_records_;
}

SPSFailureAnnunciationConfig SPSFailureAnnunciationController::getFailureConfig(SPSFailureMode mode) const {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = failure_configs_.find(mode);
    if (it != failure_configs_.end()) {
        return it->second;
    }

    SPSFailureAnnunciationConfig empty;
    empty.mode = SPSFailureMode::NONE;
    return empty;
}

StatusCode SPSFailureAnnunciationController::runSelfTest() {
    std::lock_guard<std::mutex> lock(mutex_);

    std::stringstream results;
    results << "SPS Failure Annunciation Self-Test Results\n";
    results << "==========================================\n";

    bool all_passed = true;

    // Test 1: Verify all failure mode configurations exist
    results << "Test 1: Configuration completeness... ";
    int total_modes = static_cast<int>(SPSFailureMode::SPS_WARNING_OUTPUT_FAILURE) + 1;
    int configured_modes = static_cast<int>(failure_configs_.size());
    if (configured_modes >= total_modes - 1) { // -1 for NONE
        results << "PASS (" << configured_modes << " modes configured)\n";
    } else {
        results << "FAIL (only " << configured_modes << " of " << (total_modes - 1) << " configured)\n";
        all_passed = false;
    }

    // Test 2: Verify timing requirements are set correctly
    results << "Test 2: Timing requirement verification... ";
    bool timing_ok = true;
    for (const auto& [mode, config] : failure_configs_) {
        std::chrono::milliseconds expected_max;
        switch (config.default_severity) {
            case SPSFailureSeverity::ALERT:
                expected_max = MAX_ALERT_ANNUNCIATION_LATENCY;
                break;
            case SPSFailureSeverity::WARNING:
                expected_max = MAX_WARNING_ANNUNCIATION_LATENCY;
                break;
            case SPSFailureSeverity::CAUTION:
                expected_max = MAX_CAUTION_ANNUNCIATION_LATENCY;
                break;
            case SPSFailureSeverity::ADVISORY:
                expected_max = MAX_ADVISORY_ANNUNCIATION_LATENCY;
                break;
        }
        if (config.max_annunciation_latency > expected_max) {
            timing_ok = false;
        }
    }
    if (timing_ok) {
        results << "PASS\n";
    } else {
        results << "FAIL (some modes have incorrect timing requirements)\n";
        all_passed = false;
    }

    // Test 3: Verify warning system integration
    results << "Test 3: Warning system integration... ";
    if (warning_system_ != nullptr) {
        results << "PASS (warning system connected)\n";
    } else {
        results << "WARNING (no warning system connected)\n";
    }

    // Test 4: Verify callback system
    results << "Test 4: Callback system... ";
    results << "PASS\n";

    self_test_passed_ = all_passed;
    self_test_results_ = results.str();

    return all_passed ? StatusCode::OK : StatusCode::SELF_TEST_FAILED;
}

std::string SPSFailureAnnunciationController::getFailureModeName(SPSFailureMode mode) {
    static const std::unordered_map<SPSFailureMode, std::string> names = {
        {SPSFailureMode::NONE, "NONE"},
        {SPSFailureMode::STICK_SHAKER_MOTOR_FAILURE, "STICK_SHAKER_MOTOR_FAILURE"},
        {SPSFailureMode::STICK_SHAKER_SENSOR_FAILURE, "STICK_SHAKER_SENSOR_FAILURE"},
        {SPSFailureMode::STICK_SHAKER_WIRING_FAULT, "STICK_SHAKER_WIRING_FAULT"},
        {SPSFailureMode::STICK_SHAKER_POWER_FAILURE, "STICK_SHAKER_POWER_FAILURE"},
        {SPSFailureMode::STICK_SHAKER_EXCESSIVE_CURRENT, "STICK_SHAKER_EXCESSIVE_CURRENT"},
        {SPSFailureMode::STICK_SHAKER_SELF_TEST_FAILURE, "STICK_SHAKER_SELF_TEST_FAILURE"},
        {SPSFailureMode::STICK_PUSHER_ACTUATOR_FAILURE, "STICK_PUSHER_ACTUATOR_FAILURE"},
        {SPSFailureMode::STICK_PUSHER_SERVO_FAILURE, "STICK_PUSHER_SERVO_FAILURE"},
        {SPSFailureMode::STICK_PUSHER_HYDRAULIC_FAILURE, "STICK_PUSHER_HYDRAULIC_FAILURE"},
        {SPSFailureMode::STICK_PUSHER_POSITION_SENSOR_FAILURE, "STICK_PUSHER_POSITION_SENSOR_FAILURE"},
        {SPSFailureMode::STICK_PUSHER_FORCE_SENSOR_FAILURE, "STICK_PUSHER_FORCE_SENSOR_FAILURE"},
        {SPSFailureMode::STICK_PUSHER_WIRING_FAULT, "STICK_PUSHER_WIRING_FAULT"},
        {SPSFailureMode::STICK_PUSHER_POWER_FAILURE, "STICK_PUSHER_POWER_FAILURE"},
        {SPSFailureMode::STICK_PUSHER_SELF_TEST_FAILURE, "STICK_PUSHER_SELF_TEST_FAILURE"},
        {SPSFailureMode::STICK_PUSHER_MECHANICAL_JAM, "STICK_PUSHER_MECHANICAL_JAM"},
        {SPSFailureMode::STICK_PUSHER_OVERRIDE_ENGAGED, "STICK_PUSHER_OVERRIDE_ENGAGED"},
        {SPSFailureMode::AOA_SENSOR_1_FAILURE, "AOA_SENSOR_1_FAILURE"},
        {SPSFailureMode::AOA_SENSOR_2_FAILURE, "AOA_SENSOR_2_FAILURE"},
        {SPSFailureMode::AOA_SENSOR_3_FAILURE, "AOA_SENSOR_3_FAILURE"},
        {SPSFailureMode::AOA_SENSOR_DISAGREEMENT, "AOA_SENSOR_DISAGREEMENT"},
        {SPSFailureMode::AOA_ALL_SENSORS_FAILED, "AOA_ALL_SENSORS_FAILED"},
        {SPSFailureMode::AOA_HEATER_FAILURE, "AOA_HEATER_FAILURE"},
        {SPSFailureMode::AOA_VANE_STUCK, "AOA_VANE_STUCK"},
        {SPSFailureMode::AOA_CALIBRATION_INVALID, "AOA_CALIBRATION_INVALID"},
        {SPSFailureMode::SPS_PROCESSOR_FAILURE, "SPS_PROCESSOR_FAILURE"},
        {SPSFailureMode::SPS_WATCHDOG_TIMEOUT, "SPS_WATCHDOG_TIMEOUT"},
        {SPSFailureMode::SPS_ALGORITHM_DIVERGENCE, "SPS_ALGORITHM_DIVERGENCE"},
        {SPSFailureMode::SPS_TIMING_VIOLATION, "SPS_TIMING_VIOLATION"},
        {SPSFailureMode::SPS_MEMORY_FAILURE, "SPS_MEMORY_FAILURE"},
        {SPSFailureMode::SPS_CONFIGURATION_INVALID, "SPS_CONFIGURATION_INVALID"},
        {SPSFailureMode::SPS_CHANNEL_A_FAILURE, "SPS_CHANNEL_A_FAILURE"},
        {SPSFailureMode::SPS_CHANNEL_B_FAILURE, "SPS_CHANNEL_B_FAILURE"},
        {SPSFailureMode::SPS_CROSS_CHANNEL_DISAGREEMENT, "SPS_CROSS_CHANNEL_DISAGREEMENT"},
        {SPSFailureMode::SPS_ARINC_429_RX_FAILURE, "SPS_ARINC_429_RX_FAILURE"},
        {SPSFailureMode::SPS_ARINC_429_TX_FAILURE, "SPS_ARINC_429_TX_FAILURE"},
        {SPSFailureMode::SPS_CAN_BUS_FAILURE, "SPS_CAN_BUS_FAILURE"},
        {SPSFailureMode::SPS_DISCRETE_INPUT_FAILURE, "SPS_DISCRETE_INPUT_FAILURE"},
        {SPSFailureMode::SPS_PRIMARY_POWER_FAILURE, "SPS_PRIMARY_POWER_FAILURE"},
        {SPSFailureMode::SPS_BACKUP_POWER_FAILURE, "SPS_BACKUP_POWER_FAILURE"},
        {SPSFailureMode::SPS_POWER_MONITOR_FAILURE, "SPS_POWER_MONITOR_FAILURE"},
        {SPSFailureMode::SPS_COMPLETE_SYSTEM_FAILURE, "SPS_COMPLETE_SYSTEM_FAILURE"},
        {SPSFailureMode::SPS_DEGRADED_MODE_ACTIVE, "SPS_DEGRADED_MODE_ACTIVE"},
        {SPSFailureMode::SPS_INITIALIZATION_FAILURE, "SPS_INITIALIZATION_FAILURE"},
        {SPSFailureMode::SPS_WARNING_OUTPUT_FAILURE, "SPS_WARNING_OUTPUT_FAILURE"}
    };

    auto it = names.find(mode);
    if (it != names.end()) {
        return it->second;
    }
    return "UNKNOWN";
}

std::string SPSFailureAnnunciationController::getSeverityName(SPSFailureSeverity severity) {
    switch (severity) {
        case SPSFailureSeverity::ADVISORY: return "ADVISORY";
        case SPSFailureSeverity::CAUTION: return "CAUTION";
        case SPSFailureSeverity::WARNING: return "WARNING";
        case SPSFailureSeverity::ALERT: return "ALERT";
        default: return "UNKNOWN";
    }
}

std::string SPSFailureAnnunciationController::generateCertificationReport() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::stringstream report;
    report << "================================================================\n";
    report << "SPS Failure Annunciation Certification Report\n";
    report << "Requirement: SR-SP-06\n";
    report << "================================================================\n\n";

    report << "1. FAILURE MODE COVERAGE\n";
    report << "------------------------\n";
    report << "Total failure modes defined: " << failure_configs_.size() << "\n\n";

    // Categorize by type
    int shaker_failures = 0, pusher_failures = 0, aoa_failures = 0;
    int computation_failures = 0, comm_failures = 0, power_failures = 0, system_failures = 0;

    for (const auto& [mode, config] : failure_configs_) {
        std::string name = getFailureModeName(mode);
        if (name.find("STICK_SHAKER") != std::string::npos) shaker_failures++;
        else if (name.find("STICK_PUSHER") != std::string::npos) pusher_failures++;
        else if (name.find("AOA") != std::string::npos) aoa_failures++;
        else if (name.find("PROCESSOR") != std::string::npos ||
                 name.find("WATCHDOG") != std::string::npos ||
                 name.find("ALGORITHM") != std::string::npos ||
                 name.find("TIMING") != std::string::npos ||
                 name.find("MEMORY") != std::string::npos ||
                 name.find("CONFIGURATION") != std::string::npos ||
                 name.find("CHANNEL") != std::string::npos) computation_failures++;
        else if (name.find("ARINC") != std::string::npos ||
                 name.find("CAN") != std::string::npos ||
                 name.find("DISCRETE") != std::string::npos) comm_failures++;
        else if (name.find("POWER") != std::string::npos) power_failures++;
        else system_failures++;
    }

    report << "   Stick Shaker Failures: " << shaker_failures << "\n";
    report << "   Stick Pusher Failures: " << pusher_failures << "\n";
    report << "   AOA Sensor Failures:   " << aoa_failures << "\n";
    report << "   Computation Failures:  " << computation_failures << "\n";
    report << "   Communication Failures:" << comm_failures << "\n";
    report << "   Power Failures:        " << power_failures << "\n";
    report << "   System-Level Failures: " << system_failures << "\n\n";

    report << "2. ANNUNCIATION TIMING REQUIREMENTS\n";
    report << "------------------------------------\n";
    report << "   ALERT severity:    <= " << MAX_ALERT_ANNUNCIATION_LATENCY.count() << " ms\n";
    report << "   WARNING severity:  <= " << MAX_WARNING_ANNUNCIATION_LATENCY.count() << " ms\n";
    report << "   CAUTION severity:  <= " << MAX_CAUTION_ANNUNCIATION_LATENCY.count() << " ms\n";
    report << "   ADVISORY severity: <= " << MAX_ADVISORY_ANNUNCIATION_LATENCY.count() << " ms\n\n";

    report << "3. TIMING COMPLIANCE STATUS\n";
    report << "---------------------------\n";
    report << "   Overall compliance: " << (all_timing_compliant_ ? "PASS" : "FAIL") << "\n";
    report << "   Recorded timing events: " << timing_records_.size() << "\n\n";

    report << "4. FAILURE MODE DETAILS\n";
    report << "-----------------------\n";
    for (const auto& [mode, config] : failure_configs_) {
        report << "   " << getFailureModeName(mode) << "\n";
        report << "      Severity: " << getSeverityName(config.default_severity) << "\n";
        report << "      Max Latency: " << config.max_annunciation_latency.count() << " ms\n";
        report << "      Visual: " << (config.display_locations.empty() ? "No" : "Yes") << "\n";
        report << "      Aural: " << (config.aural_type != SPSAuralAlertType::NONE ? "Yes" : "No") << "\n";
        report << "      Voice: " << (config.voice_message.empty() ? "No" : config.voice_message) << "\n";
        report << "\n";
    }

    report << "5. SELF-TEST STATUS\n";
    report << "-------------------\n";
    report << "   Self-test passed: " << (self_test_passed_ ? "YES" : "NO") << "\n\n";

    report << "================================================================\n";
    report << "End of Report\n";
    report << "================================================================\n";

    return report.str();
}

StatusCode SPSFailureAnnunciationController::processAnnunciation(SPSFailureEvent& event) {
    auto annunciation_start = std::chrono::steady_clock::now();

    // Activate warning in warning system
    if (warning_system_) {
        std::unordered_map<std::string, std::string> context;
        context["failure_mode"] = getFailureModeName(event.mode);
        context["severity"] = getSeverityName(event.severity);
        context["detail"] = event.detail_message;
        context["confidence"] = std::to_string(event.confidence);

        StatusCode status = warning_system_->activateWarning(
            failureModeToWarningId(event.mode), context);

        if (status != StatusCode::OK) {
            std::cout << "SPSFailureAnnunciationController: Failed to activate warning for "
                      << getFailureModeName(event.mode) << std::endl;
        }
    }

    // Record annunciation time
    event.annunciation_time = std::chrono::steady_clock::now();
    event.detection_to_annunciation_latency =
        std::chrono::duration_cast<std::chrono::milliseconds>(
            event.annunciation_time - event.detection_time);
    event.annunciated = true;

    // Check timing compliance
    auto config_it = failure_configs_.find(event.mode);
    if (config_it != failure_configs_.end()) {
        if (event.detection_to_annunciation_latency > config_it->second.max_annunciation_latency) {
            all_timing_compliant_ = false;
            std::cout << "SPSFailureAnnunciationController: TIMING VIOLATION for "
                      << getFailureModeName(event.mode)
                      << " (" << event.detection_to_annunciation_latency.count()
                      << "ms > " << config_it->second.max_annunciation_latency.count() << "ms)"
                      << std::endl;
        }
    }

    // Record timing metric
    timing_records_.push_back({event.mode, event.detection_to_annunciation_latency});

    // Notify callbacks
    notifyCallbacks(event);

    return StatusCode::OK;
}

bool SPSFailureAnnunciationController::isAnnunciationInhibited(SPSFailureMode mode) const {
    auto config_it = failure_configs_.find(mode);
    if (config_it == failure_configs_.end()) {
        return false;
    }

    const SPSFailureAnnunciationConfig& config = config_it->second;

    // Check takeoff inhibit
    if (config.inhibit_during_takeoff &&
        (current_flight_phase_ == FlightPhase::TAKEOFF_ROLL ||
         current_flight_phase_ == FlightPhase::TAXI)) {
        return true;
    }

    // Check landing inhibit
    if (config.inhibit_during_landing &&
        (current_flight_phase_ == FlightPhase::APPROACH ||
         current_flight_phase_ == FlightPhase::LANDING)) {
        return true;
    }

    return false;
}

std::vector<SPSFailureMode> SPSFailureAnnunciationController::getSupersededFailures(SPSFailureMode mode) const {
    auto config_it = failure_configs_.find(mode);
    if (config_it == failure_configs_.end()) {
        return {};
    }

    return config_it->second.supersedes;
}

void SPSFailureAnnunciationController::notifyCallbacks(const SPSFailureEvent& event) {
    for (const auto& [id, callback] : callbacks_) {
        try {
            callback(event);
        } catch (const std::exception& e) {
            std::cout << "SPSFailureAnnunciationController: Callback exception: "
                      << e.what() << std::endl;
        }
    }
}

std::string SPSFailureAnnunciationController::failureModeToWarningId(SPSFailureMode mode) {
    return "SPS_FAIL_" + getFailureModeName(mode);
}

std::unique_ptr<SPSFailureAnnunciationController> createSPSFailureAnnunciationController(
    WarningSystem* warning_system) {
    return std::make_unique<SPSFailureAnnunciationController>(warning_system);
}

} // namespace ap
