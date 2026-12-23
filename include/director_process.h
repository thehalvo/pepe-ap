#ifndef AP_DIRECTOR_PROCESS_H
#define AP_DIRECTOR_PROCESS_H

#include "afdm_fcc_command_interface.h"
#include "arinc_429_interface.h"
#include "pilot_input_sample.h"
#include "pilot_interfaces/mode_control_panel.h"

#include <csignal>
#include <memory>
#include <optional>
#include <vector>

namespace ap {

class FlightDataRecorderInterface;

// The supervisor supplies one accepted fusion publication per datagram.
// Pilot and panel events are optional. An absent event never renews an input.
struct DirectorProcessInput {
    uint64_t sequence = 0;
    AircraftState state{};
    std::optional<pilot_interfaces::MCPModeRequest> selection;
    std::optional<PilotInputSample> pilot;
};

StatusCode sendDirectorInput(int descriptor, const DirectorProcessInput& input);

// FMS words use a separate typed datagram so measurements and pilot events do
// not renew navigation authority. Each batch keeps the original word times.
StatusCode sendDirectorFMSWords(
    int descriptor,
    uint64_t sequence,
    const std::vector<avionics::ARINC429Word>& words);

int runDirectorProcess(const AircraftConfiguration& config,
                       bool enable_arinc653_partitioning,
                       std::shared_ptr<AFDMFCCCommandInterface> publisher,
                       std::shared_ptr<FlightDataRecorderInterface> fdr_interface,
                       int input_descriptor,
                       const volatile std::sig_atomic_t& shutdown_requested);

}

#endif
