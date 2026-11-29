#ifndef FCC_HARDWARE_CONFIGURATION_PROVIDER_H
#define FCC_HARDWARE_CONFIGURATION_PROVIDER_H

#include "multi_fcc_hardware_architecture.h"

namespace ap {

class FCCHardwareConfigurationProvider {
public:
    virtual ~FCCHardwareConfigurationProvider() = default;

    /* Hardware integrations provide a remote processor handle and verified identities per source. */
    virtual StatusCode createChannels(
        const AircraftConfiguration& aircraft_configuration,
        Hertz update_rate_hz,
        const std::vector<std::string>& sensor_source_ids,
        std::vector<FCCHardwareConfig>& channels) = 0;
};

class FCCHardwareConfigurationProviderRegistry {
public:
    /* A platform module installs its provider before FCC startup. */
    static StatusCode install(
        std::shared_ptr<FCCHardwareConfigurationProvider> provider);
    static std::shared_ptr<FCCHardwareConfigurationProvider> get();
};

std::shared_ptr<FCCHardwareConfigurationProvider>
createSimulationFCCHardwareConfigurationProvider();

}

#endif
