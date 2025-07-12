#include "rtos_integration_specification.h"
#include "logger.h"
#include "error_management.h"
#include "subsystem_errors.h"
#include <memory>
#include <vector>
#include <unordered_map>

namespace ap {

/**
 * @brief RTOS Factory implementation
 * 
 * This class provides a factory for creating RTOS instances.
 */
class RTOSFactory : public RTOSFactoryInterface {
public:
    /**
     * @brief Get the RTOSFactory instance
     * 
     * @return RTOSFactory& The RTOSFactory instance
     */
    static RTOSFactory& getInstance() {
        static RTOSFactory instance;
        return instance;
    }

    /**
     * @brief Create an RTOS instance
     * 
     * @param config RTOS configuration
     * @return RTOSSystemInterface* RTOS system interface
     */
    RTOSSystemInterface* createRTOS(const AutopilotRTOSConfig& config) override {
        AP_LOG_INFO(Subsystem::RTOS, "Creating RTOS instance");

        // Select the appropriate RTOS implementation based on configuration
        // For this example, we'll create a SafeRTOS instance which is commonly used in avionics
        if (config.use_static_allocation) {
            AP_LOG_INFO(Subsystem::RTOS, "Using static allocation for RTOS");
            return createSafeRTOS(config);
        } else {
            // Fall back to a generic RTOS implementation
            AP_LOG_INFO(Subsystem::RTOS, "Using dynamic allocation for RTOS");
            return createGenericRTOS(config);
        }
    }

    /**
     * @brief Get available RTOS information
     * 
     * @return std::vector<RTOSInfo> Available RTOS information
     */
    std::vector<RTOSInfo> getAvailableRTOSInfo() const override {
        std::vector<RTOSInfo> info;

        // Add SafeRTOS information
        RTOSInfo safe_rtos_info;
        safe_rtos_info.name = "SafeRTOS";
        safe_rtos_info.version = "1.5.0";
        safe_rtos_info.vendor = "WITTENSTEIN high integrity systems";
        safe_rtos_info.certification = RTOSCertificationLevel::DO_178C_LEVEL_A;
        safe_rtos_info.supports_smp = false;
        safe_rtos_info.supports_time_partitioning = true;
        safe_rtos_info.supports_space_partitioning = true;
        safe_rtos_info.supports_mode_changes = true;
        safe_rtos_info.supports_resource_monitoring = true;
        safe_rtos_info.supports_deadline_monitoring = true;
        safe_rtos_info.supports_mixed_criticality = true;
        info.push_back(safe_rtos_info);

        // Add FreeRTOS information
        RTOSInfo free_rtos_info;
        free_rtos_info.name = "FreeRTOS";
        free_rtos_info.version = "10.5.1";
        free_rtos_info.vendor = "Amazon Web Services";
        free_rtos_info.certification = RTOSCertificationLevel::DO_178C_LEVEL_D;  // Base FreeRTOS certification
        free_rtos_info.supports_smp = true;
        free_rtos_info.supports_time_partitioning = false;
        free_rtos_info.supports_space_partitioning = false;
        free_rtos_info.supports_mode_changes = false;
        free_rtos_info.supports_resource_monitoring = true;
        free_rtos_info.supports_deadline_monitoring = false;
        free_rtos_info.supports_mixed_criticality = false;
        info.push_back(free_rtos_info);

        // Add VxWorks information
        RTOSInfo vxworks_info;
        vxworks_info.name = "VxWorks";
        vxworks_info.version = "7.0";
        vxworks_info.vendor = "Wind River Systems";
        vxworks_info.certification = RTOSCertificationLevel::DO_178C_LEVEL_A;
        vxworks_info.supports_smp = true;
        vxworks_info.supports_time_partitioning = true;
        vxworks_info.supports_space_partitioning = true;
        vxworks_info.supports_mode_changes = true;
        vxworks_info.supports_resource_monitoring = true;
        vxworks_info.supports_deadline_monitoring = true;
        vxworks_info.supports_mixed_criticality = true;
        info.push_back(vxworks_info);

        // Add QNX information
        RTOSInfo qnx_info;
        qnx_info.name = "QNX Neutrino";
        qnx_info.version = "7.1";
        qnx_info.vendor = "BlackBerry QNX";
        qnx_info.certification = RTOSCertificationLevel::DO_178C_LEVEL_A;
        qnx_info.supports_smp = true;
        qnx_info.supports_time_partitioning = true;
        qnx_info.supports_space_partitioning = true;
        qnx_info.supports_mode_changes = true;
        qnx_info.supports_resource_monitoring = true;
        qnx_info.supports_deadline_monitoring = true;
        qnx_info.supports_mixed_criticality = true;
        info.push_back(qnx_info);

        return info;
    }

    /**
     * @brief Check if an RTOS is available
     * 
     * @param name RTOS name
     * @return bool True if RTOS is available
     */
    bool isRTOSAvailable(const std::string& name) const override {
        auto info = getAvailableRTOSInfo();
        for (const auto& rtos : info) {
            if (rtos.name == name) {
                return true;
            }
        }
        return false;
    }

private:
    /**
     * @brief Private constructor for singleton pattern
     */
    RTOSFactory() {
        AP_LOG_INFO(Subsystem::RTOS, "RTOS Factory initialized");
    }

    /**
     * @brief Create a SafeRTOS instance
     * 
     * @param config RTOS configuration
     * @return RTOSSystemInterface* RTOS system interface
     */
    RTOSSystemInterface* createSafeRTOS(const AutopilotRTOSConfig& config);

    /**
     * @brief Create a generic RTOS instance
     * 
     * @param config RTOS configuration
     * @return RTOSSystemInterface* RTOS system interface
     */
    RTOSSystemInterface* createGenericRTOS(const AutopilotRTOSConfig& config);
};

// Forward declarations for RTOS implementations
class SafeRTOSSystem;
class GenericRTOSSystem;

/**
 * @brief Create a SafeRTOS instance
 * 
 * @param config RTOS configuration
 * @return RTOSSystemInterface* RTOS system interface
 */
RTOSSystemInterface* RTOSFactory::createSafeRTOS(const AutopilotRTOSConfig& config) {
    AP_LOG_INFO(Subsystem::RTOS, "Creating SafeRTOS instance");
    
    // SafeRTOS implementation would be created here
    // For now, return nullptr as the actual implementation would be vendor-specific
    AP_LOG_ERROR(Subsystem::RTOS, "SafeRTOS implementation not available");
    return nullptr;
}

/**
 * @brief Create a generic RTOS instance
 * 
 * @param config RTOS configuration
 * @return RTOSSystemInterface* RTOS system interface
 */
RTOSSystemInterface* RTOSFactory::createGenericRTOS(const AutopilotRTOSConfig& config) {
    AP_LOG_INFO(Subsystem::RTOS, "Creating generic RTOS instance");
    
    // Generic RTOS implementation would be created here
    // For now, return nullptr as the actual implementation would be vendor-specific
    AP_LOG_ERROR(Subsystem::RTOS, "Generic RTOS implementation not available");
    return nullptr;
}

/**
 * @brief Get the RTOSFactory instance
 * 
 * @return RTOSFactoryInterface& The RTOSFactory instance
 */
RTOSFactoryInterface& getRTOSFactory() {
    return RTOSFactory::getInstance();
}

} // namespace ap