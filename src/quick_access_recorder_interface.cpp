/**
 * @file quick_access_recorder_interface.cpp
 * @brief Implementation of Quick Access Recorder interface factory
 */

#include "quick_access_recorder_interface.h"
#include "drivers/quick_access_recorder_sim_driver.h"
#include <stdexcept>

namespace avionics {
namespace interfaces {

/**
 * @brief Factory function implementation
 */
std::unique_ptr<QuickAccessRecorderInterface> createQuickAccessRecorder(
    const std::string& implementation_type) {
    
    if (implementation_type == "simulation" || implementation_type == "sim") {
        return std::make_unique<drivers::QuickAccessRecorderSimDriver>();
    }
    
    // Future implementations can be added here:
    // - "hardware" for actual QAR hardware interface
    // - "arinc767" for ARINC 767A compliant implementation
    // - "enhanced" for advanced features
    
    throw std::runtime_error("QAR implementation type '" + implementation_type + "' not supported");
}

} // namespace interfaces
} // namespace avionics