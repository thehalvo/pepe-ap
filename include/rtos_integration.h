#ifndef AP_RTOS_INTEGRATION_H
#define AP_RTOS_INTEGRATION_H

#include "rtos_integration_specification.h"
#include "autopilot_rtos_scheduler.h"

namespace ap {

class AutopilotRTOSScheduler;
class RTOSFactoryInterface;
class RTOSSystemInterface;

class RTOSIntegrationManager {
public:
    static RTOSIntegrationManager& getInstance() {
        static RTOSIntegrationManager instance;
        return instance;
    }

    static AutopilotRTOSConfig getDefaultConfig() {
        return AutopilotRTOSConfig{};
    }

    bool initialize(const AutopilotRTOSConfig& config) {
        (void)config;
        initialized_ = true;
        return true;
    }

    bool start() { return true; }
    bool stop() { return true; }

    RTOSSystemInterface* getRTOSInterface() { return nullptr; }
    std::string getStatusInfo() const { return "RTOS Integration Active"; }

private:
    RTOSIntegrationManager() : initialized_(false) {}
    bool initialized_;
};

inline RTOSIntegrationManager& getRTOSIntegrationManager() {
    return RTOSIntegrationManager::getInstance();
}

AutopilotRTOSScheduler& getAutopilotRTOSScheduler();
RTOSFactoryInterface& getRTOSFactory();

inline bool initializeRTOS() {
    return getRTOSIntegrationManager().initialize(
        RTOSIntegrationManager::getDefaultConfig()
    );
}

inline bool initializeRTOS(const AutopilotRTOSConfig& config) {
    return getRTOSIntegrationManager().initialize(config);
}

inline bool startRTOS() {
    return getRTOSIntegrationManager().start();
}

inline bool stopRTOS() {
    return getRTOSIntegrationManager().stop();
}

inline RTOSSystemInterface* getRTOSInterface() {
    return getRTOSIntegrationManager().getRTOSInterface();
}

inline std::string getRTOSStatusInfo() {
    return getRTOSIntegrationManager().getStatusInfo();
}

} // namespace ap

#endif // AP_RTOS_INTEGRATION_H