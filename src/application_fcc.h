#ifndef AP_APPLICATION_FCC_H
#define AP_APPLICATION_FCC_H

#include "application_runtime_configuration.h"
#include "data_fusion.h"
#include "multi_fcc_hardware_architecture.h"

#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace ap {

class FlightControlComputer;

struct ApplicationFCC {
    std::shared_ptr<FlightControlComputer> computer;
    std::shared_ptr<MultiFCCHardwareArchitecture> architecture;
    std::vector<std::string> sensor_sources;
    std::vector<FCCHardwareConfig> channels;
};

// Configure the same channel identities and memory protection for either
// process layout. The caller retains responsibility for starting control.
std::optional<ApplicationFCC> createApplicationFCC(
    const ApplicationRuntimeConfiguration& runtime_config);

std::vector<DataFusionManager::SensorChannelInput> collectIndependentFusionInputs(
    const ApplicationRuntimeConfiguration& config,
    const std::shared_ptr<const std::vector<SensorData>>& acquisition);

}

#endif
