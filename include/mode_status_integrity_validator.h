#ifndef MODE_STATUS_INTEGRITY_VALIDATOR_H
#define MODE_STATUS_INTEGRITY_VALIDATOR_H

#include "ap_types.h"
#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace ap {

/**
 * @brief CRC polynomial for mode status integrity validation
 *
 * Uses CRC-16-CCITT polynomial (0x1021) which provides strong error detection
 * for mode status messages crossing system boundaries. This polynomial is
 * widely used in avionics and provides excellent detection of burst errors
 * and single bit errors common in avionic data buses.
 */
constexpr uint16_t MODE_STATUS_CRC_POLYNOMIAL = 0x1021;

/**
 * @brief Initial CRC value for mode status calculations
 */
constexpr uint16_t MODE_STATUS_CRC_INITIAL = 0xFFFF;

/**
 * @brief Magic number for mode status message validation
 *
 * This magic number is XORed with the CRC to create the final integrity
 * code, providing an additional layer of protection against random data
 * being misinterpreted as valid mode status.
 */
constexpr uint16_t MODE_STATUS_MAGIC = 0xAFDC;

/**
 * @brief Mode status message structure with integrity validation
 *
 * This structure encapsulates all mode status information that must maintain
 * integrity across system boundaries per SR-AFDM-05. The integrity code
 * ensures that the displayed mode always matches the active mode.
 *
 * DAL: B (hazardous failure condition if mode status corruption leads to
 *         incorrect crew action)
 *
 * @requirement SR-AFDM-05 Mode status integrity
 */
struct ModeStatusMessage {
    // Header fields
    uint32_t message_id;                    // Unique message identifier
    uint32_t source_system_id;              // Originating system identifier
    uint32_t destination_system_id;         // Target system identifier
    uint8_t message_version;                // Protocol version (current: 1)

    // Mode status fields
    AutopilotMode active_vertical_mode;     // Currently active vertical mode
    AutopilotMode active_lateral_mode;      // Currently active lateral mode
    AutopilotMode armed_vertical_mode;      // Armed vertical mode
    AutopilotMode armed_lateral_mode;       // Armed lateral mode

    // Engagement status
    bool autopilot_engaged;                 // True if autopilot is engaged
    bool flight_director_active;            // True if FD is providing guidance
    bool autothrottle_engaged;              // True if AT is engaged
    bool mode_transition_in_progress;       // True during mode transitions

    // Flight phase context
    FlightPhase current_flight_phase;       // Current flight phase

    // Timing and sequencing
    uint64_t timestamp_ms;                  // Message timestamp in milliseconds
    uint32_t sequence_number;               // Sequential message counter

    // Integrity fields
    uint16_t integrity_code;                // CRC-16 of all preceding fields
    uint8_t integrity_version;              // Integrity algorithm version (current: 1)
    bool integrity_valid;                   // Set by receiver after validation

    // Constructor with defaults
    ModeStatusMessage();

    // Reset to default values
    void reset();
};

/**
 * @brief Source system identifiers for mode status messages
 */
enum class ModeStatusSourceSystem : uint32_t {
    AUTOPILOT_FLIGHT_DIRECTOR = 0x00010001,
    FLIGHT_CONTROL_COMPUTER_1 = 0x00020001,
    FLIGHT_CONTROL_COMPUTER_2 = 0x00020002,
    MODE_CONTROL_PANEL = 0x00030001,
    PRIMARY_FLIGHT_DISPLAY_1 = 0x00040001,
    PRIMARY_FLIGHT_DISPLAY_2 = 0x00040002,
    NAVIGATION_DISPLAY_1 = 0x00050001,
    NAVIGATION_DISPLAY_2 = 0x00050002,
    FLIGHT_MANAGEMENT_SYSTEM = 0x00060001,
    FLIGHT_DATA_RECORDER = 0x00070001
};

/**
 * @brief Integrity violation types for diagnostic reporting
 */
enum class ModeStatusIntegrityViolationType : uint8_t {
    NONE = 0,
    CRC_MISMATCH = 1,                       // Calculated CRC does not match received
    SEQUENCE_GAP = 2,                       // Missing messages detected
    SEQUENCE_DUPLICATE = 3,                 // Duplicate sequence number received
    TIMESTAMP_REGRESSION = 4,               // Timestamp went backwards
    TIMESTAMP_STALE = 5,                    // Message too old
    VERSION_MISMATCH = 6,                   // Unsupported message version
    SOURCE_INVALID = 7,                     // Unknown source system
    MODE_VALUE_INVALID = 8,                 // Mode value out of valid range
    MAGIC_NUMBER_INVALID = 9                // Magic number check failed
};

/**
 * @brief Integrity violation record for audit trail
 */
struct ModeStatusIntegrityViolation {
    ModeStatusIntegrityViolationType type;
    uint32_t source_system_id;
    uint32_t sequence_number;
    uint64_t timestamp_ms;
    uint16_t expected_crc;
    uint16_t received_crc;
    std::chrono::steady_clock::time_point detection_time;
    std::string description;
};

/**
 * @brief Statistics for mode status integrity validation
 */
struct ModeStatusIntegrityStatistics {
    std::atomic<uint64_t> messages_transmitted{0};
    std::atomic<uint64_t> messages_received{0};
    std::atomic<uint64_t> messages_validated{0};
    std::atomic<uint64_t> crc_failures{0};
    std::atomic<uint64_t> sequence_errors{0};
    std::atomic<uint64_t> timestamp_errors{0};
    std::atomic<uint64_t> version_errors{0};
    std::atomic<uint64_t> mode_value_errors{0};
    std::atomic<uint64_t> total_violations{0};
    std::chrono::steady_clock::time_point last_reset_time;

    // Calculate integrity success rate
    double getIntegritySuccessRate() const;

    // Calculate violation rate per hour
    double getViolationRatePerHour() const;

    // Reset all statistics
    void reset();
};

/**
 * @brief Configuration for mode status integrity validator
 */
struct ModeStatusIntegrityConfig {
    // Timing constraints
    std::chrono::milliseconds max_message_age{500};          // Maximum message staleness
    std::chrono::milliseconds integrity_check_interval{100}; // Validation check rate

    // Sequence checking
    bool enable_sequence_checking{true};
    uint32_t max_sequence_gap{5};                            // Maximum allowed gap

    // Violation handling
    uint32_t max_violations_before_alert{3};                 // Alert threshold
    std::chrono::milliseconds violation_window{1000};        // Window for threshold

    // Audit trail
    bool enable_violation_logging{true};
    size_t max_violation_history{100};                       // Maximum stored violations

    // Source validation
    std::vector<uint32_t> allowed_source_systems;            // Allowed sources

    // CRC configuration
    bool enable_crc_validation{true};
    bool enable_magic_number_validation{true};
};

enum class ModeStatusComparisonState : uint8_t {
    UNAVAILABLE,
    MATCH,
    PENDING_DISCREPANCY,
    DISCREPANCY_LATCHED,
    RECOVERED
};

struct ModeStatusComparisonResult {
    ModeStatusComparisonState state{ModeStatusComparisonState::UNAVAILABLE};
    bool fault_latched{false};
    bool fault_started{false};
    bool fault_recovered{false};
    std::chrono::milliseconds disagreement_duration{0};
};

inline constexpr std::chrono::milliseconds MODE_STATUS_DISCREPANCY_DWELL{300};

/**
 * @brief Mode Status Integrity Validator for SR-AFDM-05 Compliance
 *
 * This class implements a dedicated integrity validation scheme for mode status
 * messages that ensures the displayed mode always matches the active mode across
 * system boundaries. It addresses the gap identified where ARINC 429 has bit level
 * parity and ARINC 629 has CRC for general messages, but no mode status specific
 * integrity scheme existed.
 *
 * Key Features:
 * - CRC-16-CCITT calculation for mode status data
 * - Sequence number tracking for message ordering
 * - Timestamp validation for message freshness
 * - Source system authentication
 * - Violation detection and logging
 * - Cross-system integrity verification
 *
 * Integration Points:
 * - Autopilot Flight Director: Source of active mode status
 * - Cockpit Display Interface: Receives and validates mode status
 * - Flight Control Computer: Cross-checks mode commands
 * - Flight Data Recorder: Records all mode transitions with integrity
 *
 * DAL: B (incorrect mode display could lead to hazardous crew response)
 *
 * @requirement SR-AFDM-05 Mode status integrity (displayed = active)
 * @requirement SR-AFDM-04 Mode change annunciation within 0.5s
 * @requirement IR-FCC-04 Status to cockpit at 10 Hz minimum
 */
class ModeStatusIntegrityValidator {
public:
    /**
     * @brief Construct a new Mode Status Integrity Validator
     */
    ModeStatusIntegrityValidator();

    /**
     * @brief Destroy the Mode Status Integrity Validator
     */
    ~ModeStatusIntegrityValidator();

    /**
     * @brief Initialize the validator with configuration
     * @param config Configuration parameters
     * @return StatusCode indicating success or failure
     */
    StatusCode initialize(const ModeStatusIntegrityConfig& config);

    /**
     * @brief Shutdown the validator
     * @return StatusCode indicating success or failure
     */
    StatusCode shutdown();

    /**
     * @brief Check if validator is initialized
     * @return true if initialized, false otherwise
     */
    bool isInitialized() const { return initialized_.load(); }

    // Message transmission methods (source side)

    /**
     * @brief Calculate and set integrity code for a mode status message
     * @param message Message to prepare for transmission
     * @return StatusCode indicating success or failure
     *
     * This method calculates the CRC-16 over all relevant fields and sets
     * the integrity_code field. Call this before transmitting a message.
     */
    StatusCode prepareMessageForTransmission(ModeStatusMessage& message);

    /**
     * @brief Create a mode status message from current autopilot state
     * @param vertical_mode Active vertical mode
     * @param lateral_mode Active lateral mode
     * @param armed_vertical Armed vertical mode
     * @param armed_lateral Armed lateral mode
     * @param ap_engaged Autopilot engaged flag
     * @param fd_active Flight director active flag
     * @param flight_phase Current flight phase
     * @param source_system Source system identifier
     * @return Prepared message with integrity code
     */
    ModeStatusMessage createModeStatusMessage(
        AutopilotMode vertical_mode,
        AutopilotMode lateral_mode,
        AutopilotMode armed_vertical,
        AutopilotMode armed_lateral,
        bool ap_engaged,
        bool fd_active,
        FlightPhase flight_phase,
        ModeStatusSourceSystem source_system,
        bool autothrottle_engaged = false,
        bool mode_transition_in_progress = false);

    // Message reception methods (destination side)

    /**
     * @brief Validate integrity of a received mode status message
     * @param message Message to validate
     * @return StatusCode indicating validation result
     *
     * This method performs full integrity validation including:
     * - CRC verification
     * - Sequence number checking
     * - Timestamp freshness validation
     * - Source system authentication
     * - Mode value range checking
     */
    StatusCode validateReceivedMessage(
        ModeStatusMessage& message,
        std::optional<AutopilotMode> active_mode = std::nullopt);

    /**
     * @brief Compare two mode status messages for consistency
     * @param source_message Message from source system
     * @param display_message Message at display system
     * @return StatusCode indicating if modes match
     *
     * This is the core SR-AFDM-05 compliance check that ensures the
     * displayed mode matches the active mode.
     */
    StatusCode verifyModeConsistency(
        const ModeStatusMessage& source_message,
        const ModeStatusMessage& display_message);

    ModeStatusComparisonResult compareDirectorAndFccStatus(
        const ModeStatusMessage& director_status,
        const std::optional<ModeStatusMessage>& fcc_status,
        std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now());
    bool isModeDiscrepancyLatched() const;
    void resetModeStatusComparison();

    // Statistics and monitoring

    /**
     * @brief Get current integrity statistics
     * @return Const reference to statistics structure
     */
    const ModeStatusIntegrityStatistics& getStatistics() const;

    /**
     * @brief Reset integrity statistics
     */
    void resetStatistics();

    /**
     * @brief Get list of recent integrity violations
     * @return Vector of violation records
     */
    std::vector<ModeStatusIntegrityViolation> getViolationHistory() const;

    /**
     * @brief Clear violation history
     */
    void clearViolationHistory();

    /**
     * @brief Check if integrity is within acceptable limits
     * @return true if integrity checks are passing
     */
    bool isIntegrityHealthy() const;

    /**
     * @brief Get count of recent violations within threshold window
     * @return Number of violations in current window
     */
    uint32_t getRecentViolationCount() const;

    // Callback registration

    /**
     * @brief Register callback for integrity violations
     * @param callback Function to call on violation
     * @return Callback ID for later removal
     */
    int registerViolationCallback(
        std::function<void(const ModeStatusIntegrityViolation&)> callback);

    /**
     * @brief Unregister a violation callback
     * @param callback_id ID returned from registerViolationCallback
     * @return true if callback was removed
     */
    bool unregisterViolationCallback(int callback_id);

    // Utility methods

    /**
     * @brief Convert mode status message to serialized byte array
     * @param message Message to serialize
     * @return Serialized bytes
     */
    std::vector<uint8_t> serializeMessage(const ModeStatusMessage& message) const;

    /**
     * @brief Deserialize byte array to mode status message
     * @param data Serialized data
     * @param message Output message
     * @return StatusCode indicating success or failure
     */
    StatusCode deserializeMessage(
        const std::vector<uint8_t>& data,
        ModeStatusMessage& message) const;

    /**
     * @brief Generate certification compliance report for SR-AFDM-05
     * @return Compliance report string
     */
    std::string generateComplianceReport() const;

    /**
     * @brief Perform built-in test of integrity validation
     * @return StatusCode indicating test result
     */
    StatusCode performBuiltInTest();

    // CRC utility methods (public for testing)

    /**
     * @brief Calculate CRC-16-CCITT for data buffer
     * @param data Data buffer
     * @param length Data length
     * @return Calculated CRC value
     */
    static uint16_t calculateCRC16(const uint8_t* data, size_t length);

    /**
     * @brief Calculate integrity code for mode status message
     * @param message Message to calculate code for
     * @return Integrity code (CRC XORed with magic number)
     */
    uint16_t calculateIntegrityCode(const ModeStatusMessage& message) const;

private:
    // Configuration
    ModeStatusIntegrityConfig config_;

    // State
    std::atomic<bool> initialized_{false};

    // Sequence tracking per source system
    mutable std::mutex sequence_mutex_;
    std::unordered_map<uint32_t, uint32_t> expected_sequence_;
    std::unordered_map<uint32_t, uint64_t> last_timestamp_;

    mutable std::mutex comparison_mutex_;
    std::optional<std::chrono::steady_clock::time_point> discrepancy_started_at_;
    std::atomic<bool> mode_discrepancy_latched_{false};

    // Statistics
    mutable ModeStatusIntegrityStatistics statistics_;

    // Violation history
    mutable std::mutex violation_mutex_;
    std::vector<ModeStatusIntegrityViolation> violation_history_;

    // Callbacks
    mutable std::mutex callback_mutex_;
    std::unordered_map<int, std::function<void(const ModeStatusIntegrityViolation&)>> callbacks_;
    int next_callback_id_ = 1;

    // Message counter for transmitted messages
    std::atomic<uint32_t> message_counter_{0};

    // CRC lookup table
    static std::array<uint16_t, 256> crc_table_;
    static bool crc_table_initialized_;

    // Internal methods
    void initializeCRCTable();
    void recordViolation(const ModeStatusIntegrityViolation& violation);
    void notifyViolationCallbacks(const ModeStatusIntegrityViolation& violation);
    bool validateModeValue(AutopilotMode mode) const;
    bool validateSourceSystem(uint32_t source_id) const;
    StatusCode validateSequence(const ModeStatusMessage& message);
    StatusCode validateTimestamp(const ModeStatusMessage& message);
    uint64_t getCurrentTimestampMs() const;

    // Serialization helpers
    void serializeUint32(std::vector<uint8_t>& buffer, uint32_t value) const;
    void serializeUint64(std::vector<uint8_t>& buffer, uint64_t value) const;
    void serializeUint16(std::vector<uint8_t>& buffer, uint16_t value) const;
    uint32_t deserializeUint32(const uint8_t* data) const;
    uint64_t deserializeUint64(const uint8_t* data) const;
    uint16_t deserializeUint16(const uint8_t* data) const;
};

/**
 * @brief Factory function to create mode status integrity validator
 * @return Unique pointer to validator instance
 */
std::unique_ptr<ModeStatusIntegrityValidator> createModeStatusIntegrityValidator();

/**
 * @brief Utility namespace for mode status integrity helpers
 */
namespace mode_status_integrity_utils {

/**
 * @brief Convert violation type to string description
 * @param type Violation type
 * @return String description
 */
std::string violationTypeToString(ModeStatusIntegrityViolationType type);

/**
 * @brief Convert source system ID to string name
 * @param source_id Source system identifier
 * @return String name
 */
std::string sourceSystemToString(uint32_t source_id);

/**
 * @brief Get recommended configuration for DAL B operation
 * @return Configuration with DAL B appropriate settings
 */
ModeStatusIntegrityConfig getDALBConfiguration();

/**
 * @brief Get recommended configuration for DAL A operation
 * @return Configuration with stricter DAL A settings
 */
ModeStatusIntegrityConfig getDALAConfiguration();

} // namespace mode_status_integrity_utils

} // namespace ap

#endif // MODE_STATUS_INTEGRITY_VALIDATOR_H
