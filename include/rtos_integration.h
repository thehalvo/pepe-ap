#ifndef AP_RTOS_INTEGRATION_H
#define AP_RTOS_INTEGRATION_H

#include "rtos_integration_specification.h"
#include "autopilot_rtos_scheduler.h"

namespace ap {

// Forward declarations
class RTOSIntegrationManager;
class AutopilotRTOSScheduler;
class RTOSFactoryInterface;

/**
 * @brief Get the RTOSIntegrationManager instance
 * 
 * @return RTOSIntegrationManager& The RTOSIntegrationManager instance
 */
RTOSIntegrationManager& getRTOSIntegrationManager();

/**
 * @brief Get the AutopilotRTOSScheduler instance
 * 
 * @return AutopilotRTOSScheduler& The AutopilotRTOSScheduler instance
 */
AutopilotRTOSScheduler& getAutopilotRTOSScheduler();

/**
 * @brief Get the RTOSFactory instance
 * 
 * @return RTOSFactoryInterface& The RTOSFactory instance
 */
RTOSFactoryInterface& getRTOSFactory();

/**
 * @brief Initialize the RTOS integration
 * 
 * This function initializes the RTOS integration with the default configuration.
 * 
 * @return bool True if RTOS integration was initialized successfully
 */
inline bool initializeRTOS() {
    return getRTOSIntegrationManager().initialize(
        RTOSIntegrationManager::getDefaultConfig()
    );
}

/**
 * @brief Initialize the RTOS integration with a custom configuration
 * 
 * @param config RTOS configuration
 * @return bool True if RTOS integration was initialized successfully
 */
inline bool initializeRTOS(const AutopilotRTOSConfig& config) {
    return getRTOSIntegrationManager().initialize(config);
}

/**
 * @brief Start the RTOS
 * 
 * @return bool True if RTOS was started successfully
 */
inline bool startRTOS() {
    return getRTOSIntegrationManager().start();
}

/**
 * @brief Stop the RTOS
 * 
 * @return bool True if RTOS was stopped successfully
 */
inline bool stopRTOS() {
    return getRTOSIntegrationManager().stop();
}

/**
 * @brief Get the RTOS system interface
 * 
 * @return RTOSSystemInterface* RTOS system interface
 */
inline RTOSSystemInterface* getRTOSInterface() {
    return getRTOSIntegrationManager().getRTOSInterface();
}

/**
 * @brief Get RTOS status information
 * 
 * @return std::string RTOS status information
 */
inline std::string getRTOSStatusInfo() {
    return getRTOSIntegrationManager().getStatusInfo();
}

} // namespace ap

#endif // AP_RTOS_INTEGRATION_H