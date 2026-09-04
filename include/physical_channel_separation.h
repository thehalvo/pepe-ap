#ifndef PHYSICAL_CHANNEL_SEPARATION_H
#define PHYSICAL_CHANNEL_SEPARATION_H

#include "ap_types.h"
#include "certification.h"
#include <memory>
#include <vector>
#include <string>
#include <map>
#include <mutex>

namespace ap {

/**
 * @brief Power supply configuration for channel separation
 */
struct PowerSupplyConfig {
    std::string supply_id;
    std::string supply_type;  // "PRIMARY", "BACKUP", "BATTERY"
    double voltage_nominal = 0.0;
    double current_max_amps = 0.0;
    std::string power_source;  // "ENGINE_1", "ENGINE_2", "APU", "BATTERY"
    bool has_ups_backup = false;
    double holdover_time_ms = 0.0;
};

/**
 * @brief Processor configuration for channel separation
 */
struct ProcessorConfig {
    std::string processor_id;
    std::string processor_type;
    std::string manufacturer;
    std::string architecture;  // "ARM", "PowerPC", "x86"
    int core_count = 0;
    double clock_speed_mhz = 0.0;
    std::string memory_type;
    size_t memory_size_mb = 0;
    bool has_ecc_memory = false;
    bool has_watchdog = false;
};

/**
 * @brief Physical location configuration
 */
struct PhysicalLocationConfig {
    std::string location_id;
    std::string avionics_bay;  // "FORWARD", "AFT", "CENTER"
    double x_position_m = 0.0;
    double y_position_m = 0.0;
    double z_position_m = 0.0;
    double min_separation_m = 0.0;
    std::string cooling_zone;
    bool fire_suppression = false;
};

/**
 * @brief I/O board configuration for channel separation
 */
struct IOBoardConfig {
    std::string board_id;
    std::string board_type;
    std::vector<std::string> supported_protocols;  // "ARINC429", "AFDX", "CAN", "MIL-STD-1553"
    int input_channels = 0;
    int output_channels = 0;
    bool galvanic_isolation = false;
    double isolation_voltage = 0.0;
};

struct FCCPhysicalChannelConfiguration {
    int channel_id = -1;
    PowerSupplyConfig power_supply;
    ProcessorConfig processor;
    PhysicalLocationConfig physical_location;
    IOBoardConfig io_board;
};

/**
 * @brief Channel separation requirements
 */
struct ChannelSeparationRequirements {
    double min_physical_separation_m = 1.0;
    bool independent_power_required = true;
    bool diverse_processors_required = true;
    bool separate_cooling_zones = true;
    bool independent_io_boards = true;
    double max_common_mode_failure_prob = 1e-9;
};

/**
 * @brief Channel isolation status
 */
struct ChannelIsolationStatus {
    bool power_isolated;
    bool processor_isolated;
    bool io_isolated;
    bool physically_separated;
    bool thermally_isolated;
    double isolation_quality;  // 0.0 to 1.0
    std::vector<std::string> isolation_violations;
};

/**
 * @brief Physical Channel Separation Manager
 * 
 * Ensures proper physical and electrical separation between
 * redundant FCC channels to prevent common-mode failures.
 * 
 * DAL: A (catastrophic failure condition)
 */
class PhysicalChannelSeparation {
public:
    /**
     * @brief Constructor
     * @param num_channels Number of channels to separate
     * @param requirements Separation requirements
     */
    PhysicalChannelSeparation(int num_channels, 
                            const ChannelSeparationRequirements& requirements);
    
    ~PhysicalChannelSeparation() = default;
    
    /**
     * @brief Configure power supply for a channel
     * @param channel_id Channel ID
     * @param config Power supply configuration
     * @return Status code
     */
    StatusCode configurePowerSupply(int channel_id, const PowerSupplyConfig& config);
    
    /**
     * @brief Configure processor for a channel
     * @param channel_id Channel ID
     * @param config Processor configuration
     * @return Status code
     */
    StatusCode configureProcessor(int channel_id, const ProcessorConfig& config);
    
    /**
     * @brief Configure physical location for a channel
     * @param channel_id Channel ID
     * @param config Physical location configuration
     * @return Status code
     */
    StatusCode configurePhysicalLocation(int channel_id, 
                                       const PhysicalLocationConfig& config);
    
    /**
     * @brief Configure I/O board for a channel
     * @param channel_id Channel ID
     * @param config I/O board configuration
     * @return Status code
     */
    StatusCode configureIOBoard(int channel_id, const IOBoardConfig& config);
    
    /**
     * @brief Validate channel separation meets requirements
     * @return true if all separation requirements are met
     */
    bool validateSeparation() const;
    
    /**
     * @brief Get isolation status between two channels
     * @param channel_a First channel ID
     * @param channel_b Second channel ID
     * @return Channel isolation status
     */
    ChannelIsolationStatus getIsolationStatus(int channel_a, int channel_b) const;
    
    /**
     * @brief Check if channels have independent power supplies
     * @param channel_a First channel ID
     * @param channel_b Second channel ID
     * @return true if power supplies are independent
     */
    bool hasIndependentPower(int channel_a, int channel_b) const;
    
    /**
     * @brief Check if channels have diverse processors
     * @param channel_a First channel ID
     * @param channel_b Second channel ID
     * @return true if processors are diverse
     */
    bool hasDiverseProcessors(int channel_a, int channel_b) const;
    
    /**
     * @brief Calculate physical separation distance
     * @param channel_a First channel ID
     * @param channel_b Second channel ID
     * @return Separation distance in meters
     */
    double getPhysicalSeparation(int channel_a, int channel_b) const;
    
    /**
     * @brief Check if channels are thermally isolated
     * @param channel_a First channel ID
     * @param channel_b Second channel ID
     * @return true if thermally isolated
     */
    bool areThermallyIsolated(int channel_a, int channel_b) const;
    
    /**
     * @brief Get common-mode failure probability
     * @return Estimated common-mode failure probability
     */
    double getCommonModeFailureProbability() const;
    
    /**
     * @brief Generate separation compliance report
     * @return Separation compliance report as string
     */
    std::string generateComplianceReport() const;
    
    /**
     * @brief Get power supply configuration for a channel
     * @param channel_id Channel ID
     * @return Power supply configuration
     */
    PowerSupplyConfig getPowerSupplyConfig(int channel_id) const;
    
    /**
     * @brief Get processor configuration for a channel
     * @param channel_id Channel ID
     * @return Processor configuration
     */
    ProcessorConfig getProcessorConfig(int channel_id) const;
    
    /**
     * @brief Monitor separation integrity
     * @return true if separation integrity is maintained
     */
    bool monitorSeparationIntegrity();
    
    /**
     * @brief Run separation validation tests
     * @return true if all tests pass
     */
    bool runValidationTests();

private:
    bool validateSeparationUnlocked() const;
    bool hasIndependentPowerUnlocked(int channel_a, int channel_b) const;
    bool hasDiverseProcessorsUnlocked(int channel_a, int channel_b) const;
    double getPhysicalSeparationUnlocked(int channel_a, int channel_b) const;
    bool areThermallyIsolatedUnlocked(int channel_a, int channel_b) const;
    double getCommonModeFailureProbabilityUnlocked() const;

    /**
     * @brief Validate power independence
     * @return true if power supplies are properly separated
     */
    bool validatePowerIndependence() const;
    
    /**
     * @brief Validate processor diversity
     * @return true if processors are sufficiently diverse
     */
    bool validateProcessorDiversity() const;
    
    /**
     * @brief Validate physical separation distances
     * @return true if physical separation is adequate
     */
    bool validatePhysicalDistances() const;
    
    /**
     * @brief Validate I/O isolation
     * @return true if I/O is properly isolated
     */
    bool validateIOIsolation() const;
    
    /**
     * @brief Calculate EMI coupling between channels
     * @param channel_a First channel ID
     * @param channel_b Second channel ID
     * @return EMI coupling factor (0.0 to 1.0)
     */
    double calculateEMICoupling(int channel_a, int channel_b) const;
    
    /**
     * @brief Check for shared failure modes
     * @return Vector of identified shared failure modes
     */
    std::vector<std::string> identifySharedFailureModes() const;

    // Number of channels
    int num_channels_;
    
    // Separation requirements
    ChannelSeparationRequirements requirements_;
    
    // Channel configurations
    std::map<int, PowerSupplyConfig> power_configs_;
    std::map<int, ProcessorConfig> processor_configs_;
    std::map<int, PhysicalLocationConfig> location_configs_;
    std::map<int, IOBoardConfig> io_configs_;
    
    // Validation results cache
    mutable bool validation_cached_;
    mutable bool last_validation_result_;
    mutable std::vector<std::string> validation_issues_;
    
    // Synchronization
    mutable std::mutex mutex_;
};

} // namespace ap

// Requirement traceability for DO-178C compliance
AP_REQUIREMENT_TRACE("FCC-1.3.11", "Physical Channel Separation Implementation");
AP_REQUIREMENT_TRACE("FCC-1.3.12", "Independent Power Supplies");
AP_REQUIREMENT_TRACE("FCC-1.3.13", "Diverse Processors");
AP_REQUIREMENT_TRACE("FCC-1.3.14", "Physical Location Separation");
AP_REQUIREMENT_TRACE("FCC-1.3.15", "Common-Mode Failure Prevention");

#endif // PHYSICAL_CHANNEL_SEPARATION_H
