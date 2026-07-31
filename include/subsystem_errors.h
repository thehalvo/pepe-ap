#ifndef SUBSYSTEM_ERRORS_H
#define SUBSYSTEM_ERRORS_H

#include "error_management.h"

namespace ap {

/**
 * @brief Sensor interface specific error codes
 */
namespace SensorErrors {
    constexpr ErrorCode AIR_DATA_SENSOR_FAILURE = static_cast<ErrorCode>(1000);
    constexpr ErrorCode INERTIAL_SENSOR_FAILURE = static_cast<ErrorCode>(1001);
    constexpr ErrorCode SENSOR_INTERFACE_INIT_FAILED = static_cast<ErrorCode>(1002);
    constexpr ErrorCode SENSOR_VALIDATION_FAILED = static_cast<ErrorCode>(1003);
    constexpr ErrorCode SENSOR_DATA_RANGE_EXCEEDED = static_cast<ErrorCode>(1004);
    constexpr ErrorCode SENSOR_TIMEOUT = static_cast<ErrorCode>(1005);
    constexpr ErrorCode SENSOR_DATA_STALE = static_cast<ErrorCode>(1006);
    constexpr ErrorCode SENSOR_CALIBRATION_ERROR = static_cast<ErrorCode>(1007);
    constexpr ErrorCode AOA_SENSOR_DISAGREEMENT = static_cast<ErrorCode>(1008);
    constexpr ErrorCode PITOT_STATIC_ERROR = static_cast<ErrorCode>(1009);
    constexpr ErrorCode ALTITUDE_SENSOR_ERROR = static_cast<ErrorCode>(1010);
    constexpr ErrorCode GPS_POSITIONING_ERROR = static_cast<ErrorCode>(1011);
    constexpr ErrorCode SENSOR_COMMUNICATION_LOST = static_cast<ErrorCode>(1012);
}

/**
 * @brief Data fusion specific error codes
 */
namespace DataFusionErrors {
    constexpr ErrorCode FUSION_ALGORITHM_FAILURE = static_cast<ErrorCode>(2000);
    constexpr ErrorCode ATTITUDE_ESTIMATION_DIVERGENCE = static_cast<ErrorCode>(2001);
    constexpr ErrorCode POSITION_ESTIMATION_DIVERGENCE = static_cast<ErrorCode>(2002);
    constexpr ErrorCode KALMAN_FILTER_INSTABILITY = static_cast<ErrorCode>(2003);
    constexpr ErrorCode FUSION_INITIALIZATION_FAILED = static_cast<ErrorCode>(2004);
    constexpr ErrorCode COMPLEMENTARY_FILTER_ERROR = static_cast<ErrorCode>(2005);
    constexpr ErrorCode SENSOR_WEIGHTING_ERROR = static_cast<ErrorCode>(2006);
    constexpr ErrorCode DATA_INCONSISTENCY_DETECTED = static_cast<ErrorCode>(2007);
    constexpr ErrorCode FUSION_TIMING_CONSTRAINT_VIOLATED = static_cast<ErrorCode>(2008);
    constexpr ErrorCode NOISE_VARIANCE_ESTIMATION_ERROR = static_cast<ErrorCode>(2009);
}

/**
 * @brief Flight Control Computer specific error codes
 */
namespace FCCErrors {
    constexpr ErrorCode CONTROL_LAW_EXECUTION_ERROR = static_cast<ErrorCode>(3000);
    constexpr ErrorCode ACTUATOR_COMMAND_REJECTED = static_cast<ErrorCode>(3001);
    constexpr ErrorCode FCC_INITIALIZATION_FAILED = static_cast<ErrorCode>(3002);
    constexpr ErrorCode CONTROL_CYCLE_TIME_EXCEEDED = static_cast<ErrorCode>(3003);
    constexpr ErrorCode CPU_UTILIZATION_LIMIT_EXCEEDED = static_cast<ErrorCode>(3004);
    constexpr ErrorCode CONTROL_COMMAND_OUT_OF_RANGE = static_cast<ErrorCode>(3005);
    constexpr ErrorCode CONTROL_SURFACE_FAULT = static_cast<ErrorCode>(3006);
    constexpr ErrorCode CONTROL_LAW_INCONSISTENCY = static_cast<ErrorCode>(3007);
    constexpr ErrorCode CONTROL_MODE_TRANSITION_FAILED = static_cast<ErrorCode>(3008);
    constexpr ErrorCode CHANNEL_SYNCHRONIZATION_ERROR = static_cast<ErrorCode>(3009);
    constexpr ErrorCode CONTROL_AUTHORITY_LIMIT_REACHED = static_cast<ErrorCode>(3010);
    constexpr ErrorCode FLIGHT_PATH_TRACKING_ERROR = static_cast<ErrorCode>(3011);
    constexpr ErrorCode CYCLE_TIME_BUDGET_EXCEEDED = static_cast<ErrorCode>(3012);
    constexpr ErrorCode CPU_UTILIZATION_THRESHOLD_EXCEEDED = static_cast<ErrorCode>(3013);
    constexpr ErrorCode REDUNDANCY_SYSTEM_DEGRADED = static_cast<ErrorCode>(3014);
    constexpr ErrorCode INVALID_SENSOR_DATA = static_cast<ErrorCode>(3015);
    constexpr ErrorCode PERFORMANCE_THRESHOLD_BREACHED = static_cast<ErrorCode>(3016);
    constexpr ErrorCode TRACKING_ACCURACY_ERROR = static_cast<ErrorCode>(3017);
    constexpr ErrorCode LATENCY_THRESHOLD_EXCEEDED = static_cast<ErrorCode>(3018);
    constexpr ErrorCode REDUNDANCY_MANAGER_INITIALIZATION_FAILED = static_cast<ErrorCode>(3019);
    constexpr ErrorCode FAULT_DETECTOR_INITIALIZATION_FAILED = static_cast<ErrorCode>(3020);
    constexpr ErrorCode FCC_CRITICAL_FAULT = static_cast<ErrorCode>(3021);
    constexpr ErrorCode FCC_MAJOR_FAULT = static_cast<ErrorCode>(3022);
    constexpr ErrorCode FAULT_DETECTOR_TIMEOUT = static_cast<ErrorCode>(3023);
    constexpr ErrorCode ALTITUDE_ACCURACY_VIOLATED = static_cast<ErrorCode>(3024);
    constexpr ErrorCode HEADING_ACCURACY_VIOLATED = static_cast<ErrorCode>(3025);
    constexpr ErrorCode INPUT_OUTPUT_LATENCY_EXCEEDED = static_cast<ErrorCode>(3026);
    constexpr ErrorCode PERFORMANCE_DEGRADATION_REQUIRED = static_cast<ErrorCode>(3027);
    constexpr ErrorCode TIMING_REQUIREMENT_VIOLATION = static_cast<ErrorCode>(3028);
    constexpr ErrorCode CONTROL_LAW_DEGRADATION = static_cast<ErrorCode>(3029);
    constexpr ErrorCode REDUNDANCY_MANAGER_CONFIGURATION_ERROR = static_cast<ErrorCode>(3030);
    constexpr ErrorCode CHANNEL_INITIALIZATION_FAILED = static_cast<ErrorCode>(3031);
    constexpr ErrorCode REDUNDANCY_MANAGER_NOT_INITIALIZED = static_cast<ErrorCode>(3032);
    constexpr ErrorCode NO_ACTIVE_CHANNELS_REMAINING = static_cast<ErrorCode>(3033);
    constexpr ErrorCode CHANNEL_CROSS_CHECK_FAILED = static_cast<ErrorCode>(3034);
    constexpr ErrorCode CHANNEL_PRODUCING_OUTLIER_VALUES = static_cast<ErrorCode>(3035);
    constexpr ErrorCode REDUNDANCY_REDUCED_TO_SINGLE_CHANNEL = static_cast<ErrorCode>(3036);
    constexpr ErrorCode FAULT_DETECTION_TIMING_VIOLATION = static_cast<ErrorCode>(3037);
    constexpr ErrorCode CHANNEL_ID_OUT_OF_RANGE = static_cast<ErrorCode>(3038);
    constexpr ErrorCode CHANNEL_NOT_AVAILABLE_FOR_FAILOVER = static_cast<ErrorCode>(3039);
    constexpr ErrorCode CHANNEL_FAILOVER_FAILED = static_cast<ErrorCode>(3040);
    constexpr ErrorCode FAILOVER_TIMING_VIOLATION = static_cast<ErrorCode>(3041);
    constexpr ErrorCode CHANNEL_SENSOR_VALIDATION_FAILED = static_cast<ErrorCode>(3042);
    constexpr ErrorCode CHANNEL_COMMAND_VALIDATION_FAILED = static_cast<ErrorCode>(3043);
    constexpr ErrorCode CHANNEL_PROCESSING_FAILED = static_cast<ErrorCode>(3044);
    // Watchdog monitoring error codes [SR-FCC-08]
    constexpr ErrorCode WATCHDOG_DEADLINE_MISSED = static_cast<ErrorCode>(3045);
    constexpr ErrorCode WATCHDOG_ENABLE_FAILED = static_cast<ErrorCode>(3046);
    constexpr ErrorCode WATCHDOG_KICK_FAILED = static_cast<ErrorCode>(3047);
    // Additional timing and health monitoring error codes
    constexpr ErrorCode JITTER_THRESHOLD_EXCEEDED = static_cast<ErrorCode>(3048);
    constexpr ErrorCode CRITICAL_TIMING_VIOLATION = static_cast<ErrorCode>(3049);
    constexpr ErrorCode SENSOR_UPDATE_RATE_VIOLATION = static_cast<ErrorCode>(3050);
    constexpr ErrorCode HARDWARE_FAILURE = static_cast<ErrorCode>(3051);
    constexpr ErrorCode BUILT_IN_TEST_FAILURE = static_cast<ErrorCode>(3052);
    constexpr ErrorCode SUBCOMPONENT_FAILURE = static_cast<ErrorCode>(3053);
    constexpr ErrorCode FCC_HEALTH_CHECK_FAILED = static_cast<ErrorCode>(3054);
    // Additional redundancy/configuration error codes
    constexpr ErrorCode INVALID_CONFIGURATION = static_cast<ErrorCode>(3055);
    constexpr ErrorCode INVALID_VOTING_INPUT = static_cast<ErrorCode>(3056);
    constexpr ErrorCode INPUT_DATA_VALIDATION_FAILED = static_cast<ErrorCode>(3057);
    constexpr ErrorCode SYSTEM_NOT_INITIALIZED = static_cast<ErrorCode>(3058);
    constexpr ErrorCode REDUNDANCY_DEGRADED = static_cast<ErrorCode>(3059);
    constexpr ErrorCode TRANSIENT_REQUIREMENTS_VIOLATED = static_cast<ErrorCode>(3060);
    constexpr ErrorCode NO_ACTIVE_CHANNELS = static_cast<ErrorCode>(3061);
    constexpr ErrorCode CHANNEL_SYNC_INITIALIZATION_FAILED = static_cast<ErrorCode>(3062);
    constexpr ErrorCode AUTO_SWITCHING_INITIALIZATION_FAILED = static_cast<ErrorCode>(3063);
    constexpr ErrorCode CHANNEL_SYNC_START_FAILED = static_cast<ErrorCode>(3064);
    constexpr ErrorCode CHANNEL_SYNC_LOST = static_cast<ErrorCode>(3065);
    constexpr ErrorCode CROSS_CHANNEL_MONITOR_INITIALIZATION_FAILED = static_cast<ErrorCode>(3066);
    constexpr ErrorCode MONITORING_INITIALIZATION_FAILED = static_cast<ErrorCode>(3067);
    // Safe state error codes [SR-FCC-09]
    constexpr ErrorCode SAFE_STATE_ENTRY_TRIGGERED = static_cast<ErrorCode>(3068);
    constexpr ErrorCode SAFE_STATE_MULTIPLE_CHANNEL_FAILURE = static_cast<ErrorCode>(3069);
    constexpr ErrorCode SAFE_STATE_ALL_CHANNELS_DEGRADED = static_cast<ErrorCode>(3070);
    constexpr ErrorCode SAFE_STATE_PERSISTENT_DISAGREEMENT = static_cast<ErrorCode>(3071);
    constexpr ErrorCode SAFE_STATE_SENSOR_FAILURE = static_cast<ErrorCode>(3072);
    constexpr ErrorCode SAFE_STATE_WATCHDOG_TIMEOUT = static_cast<ErrorCode>(3073);
    constexpr ErrorCode SAFE_STATE_ACTUATOR_FAILURE = static_cast<ErrorCode>(3074);
    constexpr ErrorCode SAFE_STATE_POWER_FAILURE = static_cast<ErrorCode>(3075);
    constexpr ErrorCode SAFE_STATE_RECOVERY_FAILED = static_cast<ErrorCode>(3076);
    constexpr ErrorCode SAFE_STATE_RECOVERY_SUCCESS = static_cast<ErrorCode>(3077);
    constexpr ErrorCode SAFE_STATE_UNRECOVERABLE = static_cast<ErrorCode>(3078);
    constexpr ErrorCode SAFE_STATE_CREW_NOTIFICATION_FAILED = static_cast<ErrorCode>(3079);
    // CR-SYS-05 Common cause failure detection error codes
    constexpr ErrorCode COMMON_CAUSE_FAILURE_DETECTED = static_cast<ErrorCode>(3080);
    constexpr ErrorCode COMMON_CAUSE_ANALYSIS_FAILED = static_cast<ErrorCode>(3081);
    constexpr ErrorCode ENVIRONMENTAL_CORRELATION_DETECTED = static_cast<ErrorCode>(3082);
}

/**
 * @brief Autopilot and Flight Director specific error codes
 */
namespace AutopilotErrors {
    constexpr ErrorCode MODE_ACTIVATION_FAILED = static_cast<ErrorCode>(4000);
    constexpr ErrorCode INVALID_MODE_TRANSITION = static_cast<ErrorCode>(4001);
    constexpr ErrorCode MODE_LOGIC_ERROR = static_cast<ErrorCode>(4002);
    constexpr ErrorCode MODE_ENGAGEMENT_CRITERIA_NOT_MET = static_cast<ErrorCode>(4003);
    constexpr ErrorCode FLIGHT_DIRECTOR_INITIALIZATION_FAILED = static_cast<ErrorCode>(4004);
    constexpr ErrorCode AUTOPILOT_DISENGAGED_BY_PILOT = static_cast<ErrorCode>(4005);
    constexpr ErrorCode MODE_ANNUNCIATION_FAILURE = static_cast<ErrorCode>(4006);
    constexpr ErrorCode TARGET_ACQUISITION_FAILURE = static_cast<ErrorCode>(4007);
    constexpr ErrorCode ALTITUDE_CAPTURE_MISSED = static_cast<ErrorCode>(4008);
    constexpr ErrorCode APPROACH_MODE_SEQUENCING_ERROR = static_cast<ErrorCode>(4009);
    constexpr ErrorCode GO_AROUND_ACTIVATION_FAILED = static_cast<ErrorCode>(4010);
    constexpr ErrorCode MODE_REVERSION = static_cast<ErrorCode>(4011);
}

/**
 * @brief Flight Envelope Protection specific error codes
 */
namespace FEPErrors {
    constexpr ErrorCode ENVELOPE_LIMIT_EXCEEDED = static_cast<ErrorCode>(5000);
    constexpr ErrorCode OVERSPEED_PROTECTION_ACTIVE = static_cast<ErrorCode>(5001);
    constexpr ErrorCode UNDERSPEED_PROTECTION_ACTIVE = static_cast<ErrorCode>(5002);
    constexpr ErrorCode BANK_ANGLE_PROTECTION_ACTIVE = static_cast<ErrorCode>(5003);
    constexpr ErrorCode PITCH_PROTECTION_ACTIVE = static_cast<ErrorCode>(5004);
    constexpr ErrorCode LOAD_FACTOR_PROTECTION_ACTIVE = static_cast<ErrorCode>(5005);
    constexpr ErrorCode FEP_INITIALIZATION_FAILED = static_cast<ErrorCode>(5006);
    constexpr ErrorCode FEP_OVERRIDE_LOGIC_ERROR = static_cast<ErrorCode>(5007);
    constexpr ErrorCode LIMIT_DETECTION_ERROR = static_cast<ErrorCode>(5008);
    constexpr ErrorCode FEP_CALCULATION_ERROR = static_cast<ErrorCode>(5009);
    constexpr ErrorCode FEP_DISENGAGED_ABNORMALLY = static_cast<ErrorCode>(5010);
}

/**
 * @brief Stall Protection System specific error codes
 */
namespace SPSErrors {
    constexpr ErrorCode STALL_WARNING_ACTIVE = static_cast<ErrorCode>(6000);
    constexpr ErrorCode STALL_PROTECTION_ACTIVE = static_cast<ErrorCode>(6001);
    constexpr ErrorCode STICK_SHAKER_ACTIVATED = static_cast<ErrorCode>(6002);
    constexpr ErrorCode STICK_PUSHER_ACTIVATED = static_cast<ErrorCode>(6003);
    constexpr ErrorCode SPS_INITIALIZATION_FAILED = static_cast<ErrorCode>(6004);
    constexpr ErrorCode AOA_CALCULATION_ERROR = static_cast<ErrorCode>(6005);
    constexpr ErrorCode STALL_DETECTION_ERROR = static_cast<ErrorCode>(6006);
    constexpr ErrorCode SPS_CONTROL_COMMAND_REJECTED = static_cast<ErrorCode>(6007);
    constexpr ErrorCode SHAKER_HARDWARE_FAILURE = static_cast<ErrorCode>(6008);
    constexpr ErrorCode PUSHER_HARDWARE_FAILURE = static_cast<ErrorCode>(6009);
    constexpr ErrorCode SPS_STATE_TRANSITION_ERROR = static_cast<ErrorCode>(6010);
}

/**
 * @brief Redundancy Management specific error codes
 */
namespace RedundancyErrors {
    constexpr ErrorCode CHANNEL_FAILOVER_OCCURRED = static_cast<ErrorCode>(7000);
    constexpr ErrorCode CHANNEL_DISAGREEMENT_DETECTED = static_cast<ErrorCode>(7001);
    constexpr ErrorCode CHANNEL_FAILED = static_cast<ErrorCode>(7002);
    constexpr ErrorCode CHANNEL_DEGRADED = static_cast<ErrorCode>(7003);
    constexpr ErrorCode NO_ACTIVE_CHANNELS_REMAINING = static_cast<ErrorCode>(7004);
    constexpr ErrorCode COMMAND_SELECTION_ERROR = static_cast<ErrorCode>(7005);
    constexpr ErrorCode CROSS_CHANNEL_DATA_LINK_FAILURE = static_cast<ErrorCode>(7006);
    constexpr ErrorCode REDUNDANCY_INITIALIZATION_FAILED = static_cast<ErrorCode>(7007);
    constexpr ErrorCode VOTER_LOGIC_ERROR = static_cast<ErrorCode>(7008);
    constexpr ErrorCode FALLBACK_MODE_ACTIVATED = static_cast<ErrorCode>(7009);
}

/**
 * @brief Hardware Interface specific error codes
 */
namespace HardwareErrors {
    constexpr ErrorCode ACTUATOR_FAILURE = static_cast<ErrorCode>(8000);
    constexpr ErrorCode COMMUNICATION_BUS_ERROR = static_cast<ErrorCode>(8001);
    constexpr ErrorCode POWER_SUPPLY_FAILURE = static_cast<ErrorCode>(8002);
    constexpr ErrorCode HARDWARE_INITIALIZATION_FAILED = static_cast<ErrorCode>(8003);
    constexpr ErrorCode HARDWARE_TIMEOUT = static_cast<ErrorCode>(8004);
    constexpr ErrorCode MEMORY_ERROR = static_cast<ErrorCode>(8005);
    constexpr ErrorCode IO_ERROR = static_cast<ErrorCode>(8006);
    constexpr ErrorCode PROCESSOR_EXCEPTION = static_cast<ErrorCode>(8007);
    constexpr ErrorCode HARDWARE_SELF_TEST_FAILED = static_cast<ErrorCode>(8008);
    constexpr ErrorCode TEMPERATURE_OUT_OF_RANGE = static_cast<ErrorCode>(8009);
    constexpr ErrorCode VOLTAGE_OUT_OF_RANGE = static_cast<ErrorCode>(8010);
}

/**
 * @brief Configuration system specific error codes
 */
/**
 * @brief RTOS specific error codes
 */
namespace RTOSErrors {
    constexpr ErrorCode RTOS_DEADLINE_MISS = static_cast<ErrorCode>(10000);
    constexpr ErrorCode RTOS_TASK_BLOCKED = static_cast<ErrorCode>(10001);
    constexpr ErrorCode RTOS_STACK_OVERFLOW = static_cast<ErrorCode>(10002);
    constexpr ErrorCode RTOS_SCHEDULING_ERROR = static_cast<ErrorCode>(10003);
    constexpr ErrorCode RTOS_MEMORY_ALLOCATION_FAILED = static_cast<ErrorCode>(10004);
    constexpr ErrorCode RTOS_TASK_CREATION_FAILED = static_cast<ErrorCode>(10005);
    constexpr ErrorCode RTOS_INITIALIZATION_FAILED = static_cast<ErrorCode>(10006);
    constexpr ErrorCode RTOS_QUEUE_FULL = static_cast<ErrorCode>(10007);
    constexpr ErrorCode RTOS_SEMAPHORE_TIMEOUT = static_cast<ErrorCode>(10008);
    constexpr ErrorCode RTOS_MUTEX_DEADLOCK = static_cast<ErrorCode>(10009);
}

namespace ConfigErrors {
    constexpr ErrorCode CONFIG_LOAD_FAILED = static_cast<ErrorCode>(9000);
    constexpr ErrorCode PARAMETER_OUT_OF_RANGE = static_cast<ErrorCode>(9001);
    constexpr ErrorCode AIRCRAFT_TYPE_NOT_SUPPORTED = static_cast<ErrorCode>(9002);
    constexpr ErrorCode CONFIG_VALIDATION_FAILED = static_cast<ErrorCode>(9003);
    constexpr ErrorCode INCONSISTENT_CONFIGURATION = static_cast<ErrorCode>(9004);
    constexpr ErrorCode CONFIGURATION_STORAGE_ERROR = static_cast<ErrorCode>(9005);
    constexpr ErrorCode CONFIG_VERSION_MISMATCH = static_cast<ErrorCode>(9006);
    constexpr ErrorCode REQUIRED_CONFIG_MISSING = static_cast<ErrorCode>(9007);
    constexpr ErrorCode CONFIG_CHECKSUM_ERROR = static_cast<ErrorCode>(9008);
}

/**
 * @brief Subsystem error adapter functions
 * 
 * These functions help map subsystem-specific error codes to common error reporting
 */

/**
 * @brief Report a sensor interface error
 * 
 * @param code Sensor-specific error code
 * @param severity Error severity
 * @param message Detailed error message
 * @param file Source file (use __FILE__)
 * @param line Line number (use __LINE__)
 * @param function Function name (use __func__)
 * @return ErrorInfo object representing the recorded error
 */
inline ErrorInfo reportSensorError(
    ErrorCode code,
    ErrorSeverity severity,
    const std::string& message,
    const std::string& file = "",
    int line = 0,
    const std::string& function = ""
) {
    return ErrorManager::getInstance().reportError(
        code, severity, Subsystem::SENSOR_INTERFACE, ErrorCategory::SENSOR,
        message, file, line, function
    );
}

/**
 * @brief Report a data fusion error
 * 
 * @param code Data fusion-specific error code
 * @param severity Error severity
 * @param message Detailed error message
 * @param file Source file (use __FILE__)
 * @param line Line number (use __LINE__)
 * @param function Function name (use __func__)
 * @return ErrorInfo object representing the recorded error
 */
inline ErrorInfo reportDataFusionError(
    ErrorCode code,
    ErrorSeverity severity,
    const std::string& message,
    const std::string& file = "",
    int line = 0,
    const std::string& function = ""
) {
    return ErrorManager::getInstance().reportError(
        code, severity, Subsystem::DATA_FUSION, ErrorCategory::COMPUTATION,
        message, file, line, function
    );
}

/**
 * @brief Report a flight control computer error
 * 
 * @param code FCC-specific error code
 * @param severity Error severity
 * @param message Detailed error message
 * @param file Source file (use __FILE__)
 * @param line Line number (use __LINE__)
 * @param function Function name (use __func__)
 * @return ErrorInfo object representing the recorded error
 */
inline ErrorInfo reportFCCError(
    ErrorCode code,
    ErrorSeverity severity,
    const std::string& message,
    const std::string& file = "",
    int line = 0,
    const std::string& function = ""
) {
    return ErrorManager::getInstance().reportError(
        code, severity, Subsystem::FLIGHT_CONTROL, ErrorCategory::GENERAL,
        message, file, line, function
    );
}

/**
 * @brief Report an autopilot/flight director error
 * 
 * @param code Autopilot-specific error code
 * @param severity Error severity
 * @param message Detailed error message
 * @param file Source file (use __FILE__)
 * @param line Line number (use __LINE__)
 * @param function Function name (use __func__)
 * @return ErrorInfo object representing the recorded error
 */
inline ErrorInfo reportAutopilotError(
    ErrorCode code,
    ErrorSeverity severity,
    const std::string& message,
    const std::string& file = "",
    int line = 0,
    const std::string& function = ""
) {
    return ErrorManager::getInstance().reportError(
        code, severity, Subsystem::AUTOPILOT_DIRECTOR, ErrorCategory::STATE_MACHINE,
        message, file, line, function
    );
}

/**
 * @brief Report a flight envelope protection error
 * 
 * @param code FEP-specific error code
 * @param severity Error severity
 * @param message Detailed error message
 * @param file Source file (use __FILE__)
 * @param line Line number (use __LINE__)
 * @param function Function name (use __func__)
 * @return ErrorInfo object representing the recorded error
 */
inline ErrorInfo reportFEPError(
    ErrorCode code,
    ErrorSeverity severity,
    const std::string& message,
    const std::string& file = "",
    int line = 0,
    const std::string& function = ""
) {
    return ErrorManager::getInstance().reportError(
        code, severity, Subsystem::ENVELOPE_PROTECTION, ErrorCategory::GENERAL,
        message, file, line, function
    );
}

/**
 * @brief Report a stall protection system error
 * 
 * @param code SPS-specific error code
 * @param severity Error severity
 * @param message Detailed error message
 * @param file Source file (use __FILE__)
 * @param line Line number (use __LINE__)
 * @param function Function name (use __func__)
 * @return ErrorInfo object representing the recorded error
 */
inline ErrorInfo reportSPSError(
    ErrorCode code,
    ErrorSeverity severity,
    const std::string& message,
    const std::string& file = "",
    int line = 0,
    const std::string& function = ""
) {
    return ErrorManager::getInstance().reportError(
        code, severity, Subsystem::STALL_PROTECTION, ErrorCategory::GENERAL,
        message, file, line, function
    );
}

/**
 * @brief Report a redundancy management error
 * 
 * @param code Redundancy-specific error code
 * @param severity Error severity
 * @param message Detailed error message
 * @param file Source file (use __FILE__)
 * @param line Line number (use __LINE__)
 * @param function Function name (use __func__)
 * @return ErrorInfo object representing the recorded error
 */
inline ErrorInfo reportRedundancyError(
    ErrorCode code,
    ErrorSeverity severity,
    const std::string& message,
    const std::string& file = "",
    int line = 0,
    const std::string& function = ""
) {
    return ErrorManager::getInstance().reportError(
        code, severity, Subsystem::REDUNDANCY_MANAGEMENT, ErrorCategory::GENERAL,
        message, file, line, function
    );
}

/**
 * @brief Report a hardware interface error
 * 
 * @param code Hardware-specific error code
 * @param severity Error severity
 * @param message Detailed error message
 * @param file Source file (use __FILE__)
 * @param line Line number (use __LINE__)
 * @param function Function name (use __func__)
 * @return ErrorInfo object representing the recorded error
 */
inline ErrorInfo reportHardwareError(
    ErrorCode code,
    ErrorSeverity severity,
    const std::string& message,
    const std::string& file = "",
    int line = 0,
    const std::string& function = ""
) {
    return ErrorManager::getInstance().reportError(
        code, severity, Subsystem::HARDWARE_INTERFACE, ErrorCategory::HARDWARE,
        message, file, line, function
    );
}

/**
 * @brief Report a configuration error
 * 
 * @param code Config-specific error code
 * @param severity Error severity
 * @param message Detailed error message
 * @param file Source file (use __FILE__)
 * @param line Line number (use __LINE__)
 * @param function Function name (use __func__)
 * @return ErrorInfo object representing the recorded error
 */
inline ErrorInfo reportConfigError(
    ErrorCode code,
    ErrorSeverity severity,
    const std::string& message,
    const std::string& file = "",
    int line = 0,
    const std::string& function = ""
) {
    return ErrorManager::getInstance().reportError(
        code, severity, Subsystem::GENERAL, ErrorCategory::CONFIGURATION,
        message, file, line, function
    );
}

// Convenience macros for subsystem error reporting with appropriate severity levels
#define AP_SENSOR_WARNING(code, message) \
    ap::reportSensorError(code, ap::ErrorSeverity::WARNING, message, __FILE__, __LINE__, __func__)

#define AP_SENSOR_ERROR(code, message) \
    ap::reportSensorError(code, ap::ErrorSeverity::ERROR, message, __FILE__, __LINE__, __func__)

#define AP_SENSOR_CRITICAL(code, message) \
    ap::reportSensorError(code, ap::ErrorSeverity::CRITICAL, message, __FILE__, __LINE__, __func__)

#define AP_FCC_WARNING(code, message) \
    ap::reportFCCError(code, ap::ErrorSeverity::WARNING, message, __FILE__, __LINE__, __func__)

#define AP_FCC_ERROR(code, message) \
    ap::reportFCCError(code, ap::ErrorSeverity::ERROR, message, __FILE__, __LINE__, __func__)

#define AP_FCC_CRITICAL(code, message) \
    ap::reportFCCError(code, ap::ErrorSeverity::CRITICAL, message, __FILE__, __LINE__, __func__)

#define AP_AUTOPILOT_WARNING(code, message) \
    ap::reportAutopilotError(code, ap::ErrorSeverity::WARNING, message, __FILE__, __LINE__, __func__)

#define AP_AUTOPILOT_ERROR(code, message) \
    ap::reportAutopilotError(code, ap::ErrorSeverity::ERROR, message, __FILE__, __LINE__, __func__)

#define AP_AUTOPILOT_CRITICAL(code, message) \
    ap::reportAutopilotError(code, ap::ErrorSeverity::CRITICAL, message, __FILE__, __LINE__, __func__)

#define AP_FEP_WARNING(code, message) \
    ap::reportFEPError(code, ap::ErrorSeverity::WARNING, message, __FILE__, __LINE__, __func__)

#define AP_FEP_ERROR(code, message) \
    ap::reportFEPError(code, ap::ErrorSeverity::ERROR, message, __FILE__, __LINE__, __func__)

#define AP_FEP_CRITICAL(code, message) \
    ap::reportFEPError(code, ap::ErrorSeverity::CRITICAL, message, __FILE__, __LINE__, __func__)

#define AP_SPS_WARNING(code, message) \
    ap::reportSPSError(code, ap::ErrorSeverity::WARNING, message, __FILE__, __LINE__, __func__)

#define AP_SPS_ERROR(code, message) \
    ap::reportSPSError(code, ap::ErrorSeverity::ERROR, message, __FILE__, __LINE__, __func__)

#define AP_SPS_CRITICAL(code, message) \
    ap::reportSPSError(code, ap::ErrorSeverity::CRITICAL, message, __FILE__, __LINE__, __func__)

} // namespace ap

#endif // SUBSYSTEM_ERRORS_H