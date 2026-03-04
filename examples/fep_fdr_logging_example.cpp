/**
 * @file fep_fdr_logging_example.cpp
 * @brief Example demonstrating FEP Flight Data Recorder logging per DR-FEP-03
 *
 * This example shows how to integrate the FEPFlightDataLogger with the
 * Flight Envelope Protection system to enable persistent logging of
 * all protection activations to the Flight Data Recorder.
 *
 * Requirements traced:
 *   DR-FEP-03: Log all protection activations with timestamps and aircraft state
 *   SR-FEP-01: DAL A compliance for envelope protection software
 */

#include "fep_flight_data_logger.h"
#include "flight_data_recorder_interface.h"
#include "flight_envelope_protection.h"
#include "fep_performance_metrics.h"
#include "aircraft_configuration.h"
#include <iostream>
#include <memory>

namespace ap {
namespace examples {

/**
 * @brief Demonstrates FEP FDR logging integration
 */
class FEPFDRLoggingDemo {
public:
    /**
     * @brief Initialize the demo system
     * @return StatusCode indicating success or failure
     */
    StatusCode initialize() {
        std::cout << "Initializing FEP FDR Logging Demo\n";
        std::cout << "=================================\n\n";

        // Create Flight Data Recorder interface
        fdr_interface_ = createFlightDataRecorderInterface();
        if (!fdr_interface_) {
            std::cerr << "Failed to create FDR interface\n";
            return StatusCode::INITIALIZATION_FAILED;
        }

        // Initialize FDR with configuration
        FDRInterfaceConfig fdr_config;
        fdr_config.enable_mandatory_params = true;
        fdr_config.enable_supplemental_params = true;
        fdr_config.enable_certification_data = true;
        fdr_config.enable_do178c_compliance = true;

        StatusCode status = fdr_interface_->initialize(fdr_config);
        if (status != StatusCode::SUCCESS) {
            std::cerr << "Failed to initialize FDR interface\n";
            return status;
        }

        // Create FEP Flight Data Logger
        // This implements DR-FEP-03: Persistent flight data logging for FEP activations
        fdr_logger_ = createFEPFlightDataLogger(fdr_interface_);
        if (!fdr_logger_) {
            std::cerr << "Failed to create FEP FDR logger\n";
            return StatusCode::INITIALIZATION_FAILED;
        }

        // Configure FEP FDR logging options
        FEPFlightDataLoggerConfig logger_config;
        logger_config.enable_activation_logging = true;
        logger_config.enable_parameter_logging = true;
        logger_config.enable_aircraft_state_logging = true;
        logger_config.enable_certification_logging = true;
        logger_config.enable_timing_logging = true;
        logger_config.min_event_interval_ms = 50;
        logger_config.activation_severity = 4;
        logger_config.violation_severity = 5;

        status = fdr_logger_->initialize(logger_config);
        if (status != StatusCode::OK) {
            std::cerr << "Failed to initialize FEP FDR logger\n";
            return status;
        }

        // Create aircraft configuration for FEP
        aircraft_config_ = createDefaultAircraftConfiguration();

        // Create Flight Envelope Protection system
        fep_ = createFEP(aircraft_config_);
        if (!fep_) {
            std::cerr << "Failed to create FEP\n";
            return StatusCode::INITIALIZATION_FAILED;
        }

        status = fep_->initialize();
        if (status != StatusCode::OK) {
            std::cerr << "Failed to initialize FEP\n";
            return status;
        }

        std::cout << "FEP FDR Logging system initialized successfully\n\n";
        return StatusCode::OK;
    }

    /**
     * @brief Run the demo simulation
     */
    void runDemo() {
        std::cout << "Running FEP FDR Logging Demo\n";
        std::cout << "============================\n\n";

        // Simulate normal flight conditions
        simulateNormalFlight();

        // Simulate envelope exceedance with protection activation
        simulateEnvelopeExceedance();

        // Simulate recovery
        simulateRecovery();

        // Generate compliance report
        generateComplianceReport();
    }

    /**
     * @brief Shutdown the demo system
     */
    void shutdown() {
        std::cout << "\nShutting down FEP FDR Logging Demo\n";

        if (fdr_logger_) {
            std::cout << "Total events recorded: " << fdr_logger_->getRecordedEventCount() << "\n";
            std::cout << "Recording errors: " << fdr_logger_->getRecordingErrorCount() << "\n";
            fdr_logger_->shutdown();
        }

        if (fdr_interface_) {
            fdr_interface_->shutdown();
        }
    }

private:
    void simulateNormalFlight() {
        std::cout << "Phase 1: Normal cruise flight\n";

        AircraftState state;
        state.airspeed = 250.0;
        state.altitude = 35000.0;
        state.angle_of_attack = 4.0;
        state.attitude.pitch = 2.0;
        state.attitude.roll = 0.0;
        state.attitude.yaw = 90.0;
        state.vertical_speed = 0.0;
        state.load_factor_g = 1.0;
        state.flight_phase = FlightPhase::CRUISE;

        // Update FEP with normal conditions
        fep_->update(state);

        // No protection activation in normal flight
        ControlCommands commands;
        commands.elevator = 0.0;
        commands.aileron = 0.0;
        commands.rudder = 0.0;

        ControlCommands protected_commands = fep_->protectCommands(commands);

        std::cout << "  Aircraft within envelope. No protection activated.\n";
        std::cout << "  FEP protection active: " << (fep_->isProtectionActive() ? "YES" : "NO") << "\n\n";
    }

    void simulateEnvelopeExceedance() {
        std::cout << "Phase 2: Approaching envelope limit (high AoA)\n";

        AircraftState state;
        state.airspeed = 180.0;  // Slower speed
        state.altitude = 35000.0;
        state.angle_of_attack = 14.0;  // Approaching stall
        state.attitude.pitch = 12.0;
        state.attitude.roll = 5.0;
        state.attitude.yaw = 90.0;
        state.vertical_speed = -500.0;
        state.load_factor_g = 1.2;
        state.flight_phase = FlightPhase::CLIMB;

        // Update FEP and log warning state
        fep_->update(state);

        // Pilot commands nose up (would increase AoA further)
        ControlCommands commands;
        commands.elevator = 5.0;  // Nose up command
        commands.aileron = 0.0;
        commands.rudder = 0.0;

        ControlCommands protected_commands = fep_->protectCommands(commands);

        std::cout << "  Original elevator command: " << commands.elevator << " deg\n";
        std::cout << "  Protected elevator command: " << protected_commands.elevator << " deg\n";
        std::cout << "  FEP protection active: " << (fep_->isProtectionActive() ? "YES" : "NO") << "\n";

        // DR-FEP-03: Record protection activation to FDR
        if (fep_->isProtectionActive() && fdr_logger_->isHealthy()) {
            fdr_logger_->recordProtectionActivation(
                FEPEngagementType::AOA_PROTECTION,
                state,
                commands,
                LimitType::MAX_AOA,
                15.0,  // AoA limit
                state.angle_of_attack);

            fdr_logger_->recordControlOverride(commands, protected_commands, state);

            std::cout << "  FEP activation logged to FDR\n";
        }

        std::cout << "\n";
    }

    void simulateRecovery() {
        std::cout << "Phase 3: Recovery to safe flight condition\n";

        AircraftState state;
        state.airspeed = 220.0;  // Recovered speed
        state.altitude = 34500.0;
        state.angle_of_attack = 6.0;  // Safe AoA
        state.attitude.pitch = 3.0;
        state.attitude.roll = 0.0;
        state.attitude.yaw = 90.0;
        state.vertical_speed = -200.0;
        state.load_factor_g = 1.0;
        state.flight_phase = FlightPhase::CRUISE;

        // Update FEP
        fep_->update(state);

        ControlCommands commands;
        commands.elevator = 0.0;
        commands.aileron = 0.0;
        commands.rudder = 0.0;

        ControlCommands protected_commands = fep_->protectCommands(commands);

        // DR-FEP-03: Record successful recovery
        if (!fep_->isProtectionActive() && fdr_logger_->isHealthy()) {
            fdr_logger_->recordProtectionDeactivation(
                FEPEngagementType::AOA_PROTECTION,
                state,
                true,  // Successful recovery
                150);  // 150ms recovery time

            std::cout << "  Recovery logged to FDR\n";
        }

        std::cout << "  Aircraft recovered to safe flight condition\n";
        std::cout << "  FEP protection active: " << (fep_->isProtectionActive() ? "YES" : "NO") << "\n\n";
    }

    void generateComplianceReport() {
        std::cout << "Phase 4: Generating DR-FEP-03 Compliance Report\n";
        std::cout << fdr_logger_->generateComplianceReport();
    }

    std::shared_ptr<FlightDataRecorderInterface> fdr_interface_;
    std::unique_ptr<FEPFlightDataLogger> fdr_logger_;
    std::unique_ptr<FlightEnvelopeProtection> fep_;
    AircraftConfiguration aircraft_config_;
};

} // namespace examples
} // namespace ap

int main() {
    ap::examples::FEPFDRLoggingDemo demo;

    ap::StatusCode status = demo.initialize();
    if (status != ap::StatusCode::OK) {
        std::cerr << "Failed to initialize demo\n";
        return 1;
    }

    demo.runDemo();
    demo.shutdown();

    return 0;
}
