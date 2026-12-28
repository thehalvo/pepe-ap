#ifndef AP_RTOS_INTEGRATION_H
#define AP_RTOS_INTEGRATION_H

#include "rtos_integration_specification.h"
#include <memory>
#include <mutex>
#include <string>

namespace ap {

class AutopilotRTOSScheduler;
class RTOSFactoryInterface;

class RTOSIntegrationManager {
public:
    static RTOSIntegrationManager& getInstance();
    static AutopilotRTOSConfig getDefaultConfig();

    bool initialize(const AutopilotRTOSConfig& config);
    bool initialize(const AutopilotRTOSConfig& config, RTOSFactoryInterface& factory);
    bool start();
    bool stop();
    bool isInitialized() const;
    bool isRunning() const;
    RTOSSystemInterface* getRTOSInterface() const;
    std::string getStatusInfo() const;

    RTOSIntegrationManager(const RTOSIntegrationManager&) = delete;
    RTOSIntegrationManager& operator=(const RTOSIntegrationManager&) = delete;

private:
    RTOSIntegrationManager() = default;
    ~RTOSIntegrationManager();

    bool initializeInterTaskCommunication();
    bool initializeTimePartitioning();
    bool initializePerformanceMonitoring();

    mutable std::mutex lifecycle_mutex_;
    std::unique_ptr<RTOSSystemInterface> rtos_;
    bool require_partitioning_{false};
    enum class State { STOPPED, PREPARING, RUNNING, STOPPING, STOP_FAILED };
    State state_{State::STOPPED};
    // A native start call can outlive a concurrent stop and must retire before restart.
    bool in_scheduler_start_{false};
};

RTOSIntegrationManager& getRTOSIntegrationManager();
AutopilotRTOSScheduler& getAutopilotRTOSScheduler();
RTOSFactoryInterface& getRTOSFactory();

inline bool initializeRTOS() {
    return getRTOSIntegrationManager().initialize(
        RTOSIntegrationManager::getDefaultConfig());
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

#endif
