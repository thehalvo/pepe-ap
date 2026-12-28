#pragma once

#include "fcc_hil_test_framework_integration.h"
#include "hal/adc_driver.h"
#include "hal/afdx_hal_interface.h"
#include "hal/arinc_hal_interface.h"
#include "hal/canfd_hal_interface.h"
#include "hal/gpio_controller.h"

#include <functional>
#include <memory>
#include <optional>

namespace ap::fcc::test {

// The bench configures dedicated loopback links before starting a run.
// Stimulus callbacks must settle the input by the supplied steady clock deadline.
struct FCCHILHardwareBindings {
    std::shared_ptr<autopilot::hal::ARINC429HAL> arinc429;
    std::shared_ptr<autopilot::hal::AFDXHAL> afdx;
    std::optional<uint16_t> virtual_link;
    std::shared_ptr<autopilot::hal::CANFDHAL> can;

    std::shared_ptr<autopilot::hal::GPIOController> gpio;
    autopilot::hal::GPIOPort discrete_port = autopilot::hal::GPIOPort::PORT_A;
    uint8_t discrete_pin = 0;
    std::function<bool(bool, TimePoint)> drive_discrete;

    std::shared_ptr<autopilot::hal::ADCDriver> adc;
    uint8_t analog_channel = 0;
    std::function<bool(double, TimePoint)> drive_voltage;

    // Only a bench that verifies the physical devices and wiring can attest a run.
    std::function<bool()> verify_physical_fixture;
};

std::shared_ptr<FCCHILHardwareInterfaceTestDevice> makeFCCHILHardwareDevice(
    FCCHILHardwareBindings bindings);

}
