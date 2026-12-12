#ifndef EXTERNAL_WARNING_INTERFACE_H
#define EXTERNAL_WARNING_INTERFACE_H

#include "ap_types.h"
#include "error_management.h"
#include "warning_system.h"
#include "arinc_429_interface.h"
#include <chrono>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>
#include <mutex>
#include <functional>
#include <queue>

namespace ap {

/**
 * @brief Master caution/warning system priority levels
 * 
 * Follows standard aircraft warning hierarchy per AC 25.1322-1
 */
enum class MasterCautionPriority {
    ADVISORY,    // Information only (green/white)
    CAUTION,     // Crew awareness required (amber)
    WARNING      // Immediate crew action required (red)
};

/**
 * @brief Master warning event structure
 */
struct MasterWarningEvent {
    std::string system_id;           // Source system identifier
    std::string event_id;            // Unique event identifier
    MasterCautionPriority priority;  // Warning priority level
    std::string message;             // Warning message text
    TimePoint timestamp;             // Event timestamp
    bool acknowledged = false;       // Acknowledgment status
    bool active = true;              // Current active status
    std::chrono::milliseconds response_time{0}; // Time to acknowledge
    
    // Additional metadata for DO-178C traceability
    Subsystem source_subsystem;
    std::string fault_code;
    std::vector<std::string> affected_systems;
};

/**
 * @brief External warning system configuration
 */
struct ExternalWarningConfig {
    // ARINC 429 interface settings
    avionics::ARINC429Label master_caution_label{static_cast<avionics::ARINC429Label>(276)};
    avionics::ARINC429Label master_warning_label{static_cast<avionics::ARINC429Label>(277)};
    avionics::ARINC429Label system_status_label{static_cast<avionics::ARINC429Label>(278)};
    
    // Timing requirements per DO-178C
    std::chrono::milliseconds max_propagation_delay{100};  // Max delay to external system
    std::chrono::milliseconds max_acknowledgment_time{500}; // Max time for crew acknowledgment
    std::chrono::milliseconds status_update_rate{50};      // Status broadcast rate
    
    // Integration settings
    bool enable_automatic_clearing = true;  // Auto-clear when condition resolves
    bool enable_redundant_transmission = true; // Dual-channel transmission
    bool enable_crew_alerting_system = true;  // CAS integration
    
    // Performance monitoring
    bool enable_performance_monitoring = true;
    double max_latency_ms = 100.0;
    double max_missed_update_rate = 0.001; // 0.1%
};

/**
 * @brief Master caution/warning discrete bits per ARINC 429
 */
struct MasterCautionDiscrete {
    union {
        struct {
            uint32_t master_caution : 1;    // Bit 0: Master caution active
            uint32_t master_warning : 1;    // Bit 1: Master warning active
            uint32_t autopilot_caution : 1; // Bit 2: AP-specific caution
            uint32_t autopilot_warning : 1; // Bit 3: AP-specific warning
            uint32_t fcc_fault : 1;         // Bit 4: FCC fault
            uint32_t sensor_fault : 1;      // Bit 5: Sensor fault
            uint32_t envelope_alert : 1;    // Bit 6: Envelope protection alert
            uint32_t stall_warning : 1;     // Bit 7: Stall warning active
            uint32_t overspeed_warning : 1; // Bit 8: Overspeed warning
            uint32_t altitude_alert : 1;    // Bit 9: Altitude deviation
            uint32_t tcas_alert : 1;        // Bit 10: TCAS RA active
            uint32_t gpws_alert : 1;        // Bit 11: GPWS warning
            uint32_t windshear : 1;         // Bit 12: Windshear warning
            uint32_t system_test : 1;       // Bit 13: System test active
            uint32_t data_invalid : 1;      // Bit 14: Invalid data flag
            uint32_t spare : 17;            // Bits 15-31: Reserved
        } bits;
        uint32_t raw;
    } discrete;
    
    MasterCautionDiscrete() { discrete.raw = 0; }
};

/**
 * @brief Interface for external warning system integration
 * 
 * Provides integration with aircraft master caution/warning system
 * and crew alerting system (CAS) per ARP4754A guidelines.
 * 
 * DAL: B (hazardous failure condition)
 */
class ExternalWarningInterface {
public:
    virtual ~ExternalWarningInterface() = default;
    
    /**
     * @brief Initialize the external warning interface
     * @param config Configuration parameters
     * @return Status code indicating success or failure
     */
    virtual StatusCode initialize(const ExternalWarningConfig& config) = 0;
    
    /**
     * @brief Shutdown the interface
     * @return Status code indicating success or failure
     */
    virtual StatusCode shutdown() = 0;
    
    /**
     * @brief Register a warning from the autopilot system
     * @param warning_id Unique warning identifier
     * @param priority Warning priority level
     * @param message Warning message text
     * @return Status code indicating success or failure
     */
    virtual StatusCode registerWarning(const std::string& warning_id,
                                     MasterCautionPriority priority,
                                     const std::string& message) = 0;
    
    /**
     * @brief Activate a warning in the external system
     * @param warning_id Warning to activate
     * @param context Additional context information
     * @return Status code indicating success or failure
     */
    virtual StatusCode activateWarning(const std::string& warning_id,
                                     const std::unordered_map<std::string, std::string>& context = {}) = 0;
    
    /**
     * @brief Deactivate a warning in the external system
     * @param warning_id Warning to deactivate
     * @return Status code indicating success or failure
     */
    virtual StatusCode deactivateWarning(const std::string& warning_id) = 0;
    
    /**
     * @brief Acknowledge a warning (crew action)
     * @param warning_id Warning to acknowledge
     * @return Status code indicating success or failure
     */
    virtual StatusCode acknowledgeWarning(const std::string& warning_id) = 0;
    
    /**
     * @brief Get all active warnings
     * @return Vector of active warning events
     */
    virtual std::vector<MasterWarningEvent> getActiveWarnings() const = 0;
    
    /**
     * @brief Update discrete word for ARINC 429 transmission
     * @param discrete Discrete word to transmit
     * @return Status code indicating success or failure
     */
    virtual StatusCode updateDiscreteWord(const MasterCautionDiscrete& discrete) = 0;
    
    /**
     * @brief Process incoming crew alerting system commands
     * @return Status code indicating success or failure
     */
    virtual StatusCode processCASCommands() = 0;
    
    /**
     * @brief Register callback for warning state changes
     * @param callback Function to call on state change
     * @return Callback ID for later removal
     */
    virtual int registerStateChangeCallback(
        std::function<void(const MasterWarningEvent&)> callback) = 0;
    
    /**
     * @brief Unregister a state change callback
     * @param callback_id ID returned from registerStateChangeCallback
     * @return true if callback was removed, false otherwise
     */
    virtual bool unregisterStateChangeCallback(int callback_id) = 0;
    
    /**
     * @brief Perform built-in test
     * @return Status code indicating success or failure
     */
    virtual StatusCode performBuiltInTest() = 0;
    
    /**
     * @brief Check if interface is healthy
     * @return true if operating normally, false if faults detected
     */
    virtual bool isHealthy() const = 0;
    
    /**
     * @brief Get performance metrics
     * @return Performance metrics structure
     */
    struct PerformanceMetrics {
        uint64_t warnings_transmitted = 0;
        uint64_t warnings_acknowledged = 0;
        uint64_t transmission_errors = 0;
        double average_latency_ms = 0.0;
        double max_latency_ms = 0.0;
        bool timing_compliant = true;
    };
    virtual PerformanceMetrics getPerformanceMetrics() const = 0;
};

/**
 * @brief Standard implementation of external warning interface
 * 
 * Integrates with aircraft master caution/warning system via ARINC 429
 * 
 * DAL: B (hazardous failure condition)
 */
class StandardExternalWarningInterface : public ExternalWarningInterface {
public:
    StandardExternalWarningInterface();
    ~StandardExternalWarningInterface() override;
    
    StatusCode initialize(const ExternalWarningConfig& config) override;
    StatusCode shutdown() override;
    
    StatusCode registerWarning(const std::string& warning_id,
                             MasterCautionPriority priority,
                             const std::string& message) override;
    
    StatusCode activateWarning(const std::string& warning_id,
                             const std::unordered_map<std::string, std::string>& context = {}) override;
    
    StatusCode deactivateWarning(const std::string& warning_id) override;
    StatusCode acknowledgeWarning(const std::string& warning_id) override;
    
    std::vector<MasterWarningEvent> getActiveWarnings() const override;
    StatusCode updateDiscreteWord(const MasterCautionDiscrete& discrete) override;
    StatusCode processCASCommands() override;
    
    int registerStateChangeCallback(
        std::function<void(const MasterWarningEvent&)> callback) override;
    bool unregisterStateChangeCallback(int callback_id) override;
    
    StatusCode performBuiltInTest() override;
    bool isHealthy() const override;
    PerformanceMetrics getPerformanceMetrics() const override;

private:
    friend class ExternalWarningAcknowledgmentTest;

    std::shared_ptr<avionics::ARINC429Interface> activeBus() const;
    StatusCode updateDiscreteWordLocked(const MasterCautionDiscrete& discrete);
    void acknowledgeWarningLocked(MasterWarningEvent& warning);

    /**
     * @brief Transmit warning status via ARINC 429
     * @param event Warning event to transmit
     * @return Status code indicating success or failure
     */
    StatusCode transmitWarningStatus(const MasterWarningEvent& event);
    
    /**
     * @brief Update master caution/warning lights
     * @return Status code indicating success or failure
     */
    StatusCode updateMasterLights();
    
    /**
     * @brief Process acknowledgment from crew
     * @param word ARINC word data
     */
    void processAcknowledgment(const avionics::ARINC429Word& word);
    
    /**
     * @brief Monitor interface performance
     */
    void monitorPerformance();
    
    /**
     * @brief Validate timing constraints
     * @param event Event to validate
     * @return true if timing is compliant
     */
    bool validateTiming(const MasterWarningEvent& event) const;
    
    ExternalWarningConfig config_;
    std::shared_ptr<avionics::ARINC429Interface> arinc429_;
    
    // Warning storage
    mutable std::mutex warnings_mutex_;
    std::unordered_map<std::string, MasterWarningEvent> registered_warnings_;
    std::unordered_map<std::string, MasterWarningEvent> active_warnings_;
    
    // Discrete state
    mutable std::mutex discrete_mutex_;
    MasterCautionDiscrete current_discrete_;
    
    // Callbacks
    mutable std::mutex callback_mutex_;
    std::unordered_map<int, std::function<void(const MasterWarningEvent&)>> callbacks_;
    int next_callback_id_ = 1;
    
    // Performance tracking
    mutable std::mutex metrics_mutex_;
    PerformanceMetrics metrics_;
    std::chrono::steady_clock::time_point last_performance_check_;
    
    // State
    std::atomic<bool> initialized_{false};
    std::atomic<bool> healthy_{true};
    std::atomic<bool> test_mode_{false};
};

/**
 * @brief Factory function to create external warning interface
 * @return Unique pointer to interface instance
 */
std::unique_ptr<ExternalWarningInterface> createExternalWarningInterface();

} // namespace ap

#endif // EXTERNAL_WARNING_INTERFACE_H
