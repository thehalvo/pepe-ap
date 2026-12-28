#include "fcc_hil_hardware_device.h"
#include "fcc_hil_probe_codec.h"

#include <bitset>
#include <chrono>
#include <cmath>
#include <mutex>
#include <thread>
#include <utility>

namespace ap::fcc::test {
namespace {

namespace hal = autopilot::hal;
using Clock = std::chrono::steady_clock;
using std::chrono::microseconds;
using Bytes = std::vector<uint8_t>;

microseconds remaining(TimePoint deadline) {
    const auto now = Clock::now();
    return now < deadline ? std::chrono::duration_cast<microseconds>(deadline - now)
                          : microseconds::zero();
}

uint32_t frameChecksum(const Bytes& payload) {
    uint32_t crc = 0xffffffffU;
    for (uint8_t byte : payload) {
        crc ^= byte;
        for (unsigned bit = 0; bit < 8; ++bit) {
            crc = (crc >> 1) ^ ((crc & 1U) ? 0xedb88320U : 0U);
        }
    }
    return ~crc;
}

class HardwareDevice final : public FCCHILHardwareInterfaceTestDevice {
public:
    explicit HardwareDevice(FCCHILHardwareBindings bindings)
        : io_(std::move(bindings)) {}

    bool isPhysical() const noexcept override {
        try {
            const auto* adc = dynamic_cast<const hal::ADCDriverImpl*>(io_.adc.get());
            return io_.verify_physical_fixture &&
                   (!adc || !adc->isSimulationMode()) &&
                   (!io_.afdx || !io_.afdx->is_simulated()) &&
                   (!io_.can || (io_.can->get_platform() != hal::HardwarePlatform::SIMULATION &&
                                 io_.can->get_operating_mode() != hal::CANFDOperatingMode::LOOPBACK_INTERNAL)) &&
                   io_.verify_physical_fixture();
        } catch (...) {
            return false;
        }
    }

    bool isInterfaceAvailable(const std::string& name) const override {
        if (name == "arinc429") {
            return io_.arinc429 && io_.arinc429->get_transceiver_status().tx_ready;
        }
        if (name == "arinc664") {
            return io_.afdx && io_.virtual_link && io_.afdx->is_network_active() &&
                   io_.afdx->get_virtual_link_config(*io_.virtual_link).has_value();
        }
        if (name == "can_bus") {
            return io_.can && io_.can->is_bus_active() &&
                   io_.can->get_error_state() == hal::CANFDErrorState::ERROR_ACTIVE;
        }
        if (name == "discrete_io") {
            if (!io_.gpio || !io_.drive_discrete || io_.discrete_pin >= 16) return false;
            const auto pin = io_.gpio->get_pin_state(io_.discrete_port, io_.discrete_pin);
            return pin.configured && !pin.fault_detected;
        }
        return name == "analog_io" && io_.adc && io_.drive_voltage && io_.adc->isInitialized();
    }

    bool exchange(const std::string& name, const Bytes& request, Bytes& response,
                  microseconds timeout, std::string& reason) override {
        response.clear();
        reason.clear();
        const auto fail = [&](const char* message) {
            reason = message;
            return false;
        };
        if (timeout <= microseconds::zero() || timeout > std::chrono::milliseconds(20)) {
            return fail("Invalid interface deadline");
        }
        const auto deadline = Clock::now() + timeout;
        std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
        if (!lock) return fail("Hardware probe is busy");
        if (!isInterfaceAvailable(name)) return fail("Interface is unavailable");
        if (Clock::now() >= deadline) return fail("Interface readiness timed out");

        if (name == "arinc429") {
            if (request.size() != 4) return fail("Invalid ARINC word length");
            const auto word = probe::readBigEndian32(request.data());
            if (std::bitset<32>(word).count() % 2 == 0) return fail("Invalid transmit parity");
            if (io_.arinc429->is_data_available()) return fail("Unread ARINC word before stimulus");
            if (io_.arinc429->write_word(word) != hal::HALResult::SUCCESS) {
                return fail("ARINC transmission failed");
            }
            while (!io_.arinc429->is_data_available()) {
                if (Clock::now() >= deadline) return fail("ARINC receive timed out");
                std::this_thread::sleep_for(microseconds(25));
            }
            uint32_t received{};
            if (io_.arinc429->read_word(received) != hal::HALResult::SUCCESS ||
                std::bitset<32>(received).count() % 2 == 0) {
                return fail("Invalid ARINC receive word");
            }
            const auto status = io_.arinc429->get_transceiver_status();
            if (status.parity_error || status.framing_error || status.overflow_error) {
                return fail("ARINC transceiver reported a fault");
            }
            response = probe::encodeBigEndian32(received);
        } else if (name == "arinc664") {
            if (request.size() != 12) return fail("Invalid AFDX probe length");
            hal::AFDXFrame frame;
            frame.vl_id = *io_.virtual_link;
            frame.sequence_number = static_cast<uint16_t>(probe::readBigEndian32(request.data() + 4));
            frame.payload = request;
            frame.integrity_check = frameChecksum(request);
            frame.timestamp = std::chrono::duration_cast<microseconds>(Clock::now().time_since_epoch());
            if (!io_.afdx->send_frame(frame)) return fail("AFDX transmission failed");
            const auto received = io_.afdx->receive_frame(frame.vl_id, remaining(deadline));
            if (!received) return fail("AFDX receive timed out");
            if (received->vl_id != frame.vl_id || received->sequence_number != frame.sequence_number ||
                received->network_a != frame.network_a ||
                received->integrity_check != frameChecksum(received->payload)) {
                return fail("AFDX frame integrity or identity mismatch");
            }
            response = received->payload;
        } else if (name == "can_bus") {
            if (request.size() != 13 || request[4] != 8) return fail("Invalid CAN data length");
            const auto id = probe::readLittleEndian32(request.data());
            if (id > 0x1fffffffU) return fail("Invalid extended CAN identifier");
            if (io_.can->send_classic_frame(id, request.data() + 5, request[4], true) !=
                hal::HALResult::SUCCESS) return fail("CAN transmission failed");
            const auto frame = io_.can->receive_classic_frame(remaining(deadline));
            if (!frame) return fail("CAN receive timed out");
            if (frame->format != hal::CANFDFrameFormat::CLASSIC_CAN ||
                frame->type != hal::CANFDFrameType::DATA || !frame->is_extended ||
                frame->bit_rate_switch || frame->error_state_indicator || frame->dlc != 8 ||
                frame->id != id) return fail("Invalid CAN response frame");
            response = probe::encodeLittleEndian32(frame->id);
            response.push_back(frame->dlc);
            response.insert(response.end(), frame->data.begin(), frame->data.begin() + frame->dlc);
        } else if (name == "discrete_io") {
            if (request.size() != 1 || request.front() > 1) return fail("Invalid discrete level");
            bool level{};
            if (!io_.drive_discrete(request.front() != 0, deadline) || Clock::now() >= deadline ||
                io_.gpio->get_pin(io_.discrete_port, io_.discrete_pin, level) != hal::HALResult::SUCCESS) {
                return fail("Discrete stimulus or input read failed");
            }
            response = {static_cast<uint8_t>(level)};
        } else if (name == "analog_io") {
            uint32_t millivolts{};
            if (!probe::decodeLittleEndian32(request, millivolts)) return fail("Invalid analog reference");
            const double voltage = millivolts / 1000.0;
            float low{}, high{};
            if (io_.adc->getVoltageRange(io_.analog_channel, low, high) != hal::HALResult::SUCCESS ||
                !std::isfinite(low) || !std::isfinite(high) || low >= high ||
                voltage < low || voltage > high) return fail("Reference outside ADC range");
            if (!io_.drive_voltage(voltage, deadline)) return fail("Analog stimulus failed");
            const auto settled = Clock::now();
            hal::ADCConversionResult sample{};
            if (settled >= deadline ||
                io_.adc->readChannel(io_.analog_channel, sample) != hal::HALResult::SUCCESS ||
                !sample.valid || sample.overrange || sample.underrange ||
                sample.channel_id != io_.analog_channel || sample.timestamp < settled ||
                sample.timestamp > Clock::now() || !std::isfinite(sample.voltage_v) ||
                sample.voltage_v < 0.0 || sample.voltage_v < low || sample.voltage_v > high ||
                sample.voltage_v > 5.0) {
                return fail("Invalid or stale ADC conversion");
            }
            response = probe::encodeLittleEndian32(
                static_cast<uint32_t>(std::llround(sample.voltage_v * 1000.0)));
        } else {
            return fail("Unknown hardware interface");
        }
        if (Clock::now() > deadline) {
            response.clear();
            return fail("Interface response missed the deadline");
        }
        return true;
    }

private:
    FCCHILHardwareBindings io_;
    std::mutex mutex_;
};

}

std::shared_ptr<FCCHILHardwareInterfaceTestDevice> makeFCCHILHardwareDevice(
    FCCHILHardwareBindings bindings) {
    return std::make_shared<HardwareDevice>(std::move(bindings));
}

}
