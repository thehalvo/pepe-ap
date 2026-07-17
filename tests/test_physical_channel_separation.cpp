/**
 * @file test_physical_channel_separation.cpp
 * @brief Physical Channel Separation Unit Tests
 *
 * Tests for the physical channel separation implementation that ensures
 * proper physical and electrical separation between redundant FCC channels
 * to prevent common mode failures.
 *
 * Requirements Verified:
 * FCC-1.3.11: Physical Channel Separation Implementation
 * FCC-1.3.12: Independent Power Supplies
 * FCC-1.3.13: Diverse Processors
 * FCC-1.3.14: Physical Location Separation
 * FCC-1.3.15: Common Mode Failure Prevention
 * SR-FCC-01: Dual redundant configuration for DAL A/B
 * SR-FCC-05: Continued operation from healthy channels on failure
 * CR-SYS-05: Common cause failure analysis for redundant systems
 *
 * DO-178C Compliance:
 * DAL A verification for physical channel separation
 */

#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "physical_channel_separation.h"
#include "ap_types.h"
#include <cmath>

using namespace ap;
using namespace testing;

class PhysicalChannelSeparationTest : public ::testing::Test {
protected:
    void SetUp() override {
        requirements_.min_physical_separation_m = 1.0;
        requirements_.independent_power_required = true;
        requirements_.diverse_processors_required = true;
        requirements_.separate_cooling_zones = true;
        requirements_.independent_io_boards = true;
        requirements_.max_common_mode_failure_prob = 1e-9;

        separator_ = std::make_unique<PhysicalChannelSeparation>(2, requirements_);
    }

    void TearDown() override {
        separator_.reset();
    }

    PowerSupplyConfig createPowerConfig(const std::string& id,
                                        const std::string& source,
                                        double voltage = 28.0) {
        PowerSupplyConfig config;
        config.supply_id = id;
        config.supply_type = "PRIMARY";
        config.voltage_nominal = voltage;
        config.current_max_amps = 10.0;
        config.power_source = source;
        config.has_ups_backup = true;
        config.holdover_time_ms = 500.0;
        return config;
    }

    ProcessorConfig createProcessorConfig(const std::string& id,
                                          const std::string& manufacturer,
                                          const std::string& architecture) {
        ProcessorConfig config;
        config.processor_id = id;
        config.processor_type = "Flight Control Processor";
        config.manufacturer = manufacturer;
        config.architecture = architecture;
        config.core_count = 4;
        config.clock_speed_mhz = 1000.0;
        config.memory_type = "DDR4";
        config.memory_size_mb = 512;
        config.has_ecc_memory = true;
        config.has_watchdog = true;
        return config;
    }

    PhysicalLocationConfig createLocationConfig(const std::string& id,
                                                const std::string& bay,
                                                const std::string& cooling,
                                                double x, double y, double z) {
        PhysicalLocationConfig config;
        config.location_id = id;
        config.avionics_bay = bay;
        config.x_position_m = x;
        config.y_position_m = y;
        config.z_position_m = z;
        config.min_separation_m = 1.0;
        config.cooling_zone = cooling;
        config.fire_suppression = true;
        return config;
    }

    IOBoardConfig createIOBoardConfig(const std::string& id,
                                      bool galvanic_isolation = true,
                                      double isolation_voltage = 500.0) {
        IOBoardConfig config;
        config.board_id = id;
        config.board_type = "Flight Control I/O";
        config.supported_protocols = {"ARINC429", "AFDX", "MIL-STD-1553"};
        config.input_channels = 16;
        config.output_channels = 8;
        config.galvanic_isolation = galvanic_isolation;
        config.isolation_voltage = isolation_voltage;
        return config;
    }

    void configureFullyCompliantDualChannel() {
        separator_->configurePowerSupply(0, createPowerConfig("PSU_A", "ENGINE_1"));
        separator_->configurePowerSupply(1, createPowerConfig("PSU_B", "ENGINE_2"));

        separator_->configureProcessor(0, createProcessorConfig("CPU_A", "Freescale", "PowerPC"));
        separator_->configureProcessor(1, createProcessorConfig("CPU_B", "Texas Instruments", "ARM"));

        separator_->configurePhysicalLocation(0, createLocationConfig("LOC_A", "FORWARD", "ZONE_1", 0.0, 0.0, 0.0));
        separator_->configurePhysicalLocation(1, createLocationConfig("LOC_B", "AFT", "ZONE_2", 2.0, 0.0, 0.0));

        separator_->configureIOBoard(0, createIOBoardConfig("IO_A"));
        separator_->configureIOBoard(1, createIOBoardConfig("IO_B"));
    }

    ChannelSeparationRequirements requirements_;
    std::unique_ptr<PhysicalChannelSeparation> separator_;
};

TEST_F(PhysicalChannelSeparationTest, ConstructorInitializesCorrectly) {
    EXPECT_NE(separator_, nullptr);
}

TEST_F(PhysicalChannelSeparationTest, ConfigurePowerSupplyValidChannel) {
    auto config = createPowerConfig("PSU_A", "ENGINE_1");
    EXPECT_EQ(separator_->configurePowerSupply(0, config), StatusCode::SUCCESS);
}

TEST_F(PhysicalChannelSeparationTest, ConfigurePowerSupplyInvalidChannel) {
    auto config = createPowerConfig("PSU_A", "ENGINE_1");
    EXPECT_EQ(separator_->configurePowerSupply(5, config), StatusCode::ERROR_INVALID_PARAMETER);
    EXPECT_EQ(separator_->configurePowerSupply(-1, config), StatusCode::ERROR_INVALID_PARAMETER);
}

TEST_F(PhysicalChannelSeparationTest, ConfigurePowerSupplyEmptyId) {
    auto config = createPowerConfig("", "ENGINE_1");
    EXPECT_EQ(separator_->configurePowerSupply(0, config), StatusCode::ERROR_INVALID_PARAMETER);
}

TEST_F(PhysicalChannelSeparationTest, ConfigurePowerSupplyInvalidVoltage) {
    auto config = createPowerConfig("PSU_A", "ENGINE_1");
    config.voltage_nominal = 0.0;
    EXPECT_EQ(separator_->configurePowerSupply(0, config), StatusCode::ERROR_INVALID_PARAMETER);

    config.voltage_nominal = -5.0;
    EXPECT_EQ(separator_->configurePowerSupply(0, config), StatusCode::ERROR_INVALID_PARAMETER);
}

TEST_F(PhysicalChannelSeparationTest, ConfigureProcessorValidChannel) {
    auto config = createProcessorConfig("CPU_A", "Freescale", "PowerPC");
    EXPECT_EQ(separator_->configureProcessor(0, config), StatusCode::SUCCESS);
}

TEST_F(PhysicalChannelSeparationTest, ConfigureProcessorInvalidChannel) {
    auto config = createProcessorConfig("CPU_A", "Freescale", "PowerPC");
    EXPECT_EQ(separator_->configureProcessor(10, config), StatusCode::ERROR_INVALID_PARAMETER);
}

TEST_F(PhysicalChannelSeparationTest, ConfigureProcessorEmptyId) {
    auto config = createProcessorConfig("", "Freescale", "PowerPC");
    EXPECT_EQ(separator_->configureProcessor(0, config), StatusCode::ERROR_INVALID_PARAMETER);
}

TEST_F(PhysicalChannelSeparationTest, ConfigureProcessorInvalidClockSpeed) {
    auto config = createProcessorConfig("CPU_A", "Freescale", "PowerPC");
    config.clock_speed_mhz = 0.0;
    EXPECT_EQ(separator_->configureProcessor(0, config), StatusCode::ERROR_INVALID_PARAMETER);
}

TEST_F(PhysicalChannelSeparationTest, ConfigurePhysicalLocationValidChannel) {
    auto config = createLocationConfig("LOC_A", "FORWARD", "ZONE_1", 0.0, 0.0, 0.0);
    EXPECT_EQ(separator_->configurePhysicalLocation(0, config), StatusCode::SUCCESS);
}

TEST_F(PhysicalChannelSeparationTest, ConfigurePhysicalLocationInvalidChannel) {
    auto config = createLocationConfig("LOC_A", "FORWARD", "ZONE_1", 0.0, 0.0, 0.0);
    EXPECT_EQ(separator_->configurePhysicalLocation(100, config), StatusCode::ERROR_INVALID_PARAMETER);
}

TEST_F(PhysicalChannelSeparationTest, ConfigureIOBoardValidChannel) {
    auto config = createIOBoardConfig("IO_A");
    EXPECT_EQ(separator_->configureIOBoard(0, config), StatusCode::SUCCESS);
}

TEST_F(PhysicalChannelSeparationTest, ConfigureIOBoardInvalidChannel) {
    auto config = createIOBoardConfig("IO_A");
    EXPECT_EQ(separator_->configureIOBoard(-5, config), StatusCode::ERROR_INVALID_PARAMETER);
}

TEST_F(PhysicalChannelSeparationTest, ValidateSeparationFullyCompliant) {
    configureFullyCompliantDualChannel();
    EXPECT_TRUE(separator_->validateSeparation());
}

TEST_F(PhysicalChannelSeparationTest, ValidateSeparationIncompleteConfig) {
    separator_->configurePowerSupply(0, createPowerConfig("PSU_A", "ENGINE_1"));
    EXPECT_FALSE(separator_->validateSeparation());
}

TEST_F(PhysicalChannelSeparationTest, ValidateSeparationSharedPowerSource) {
    separator_->configurePowerSupply(0, createPowerConfig("PSU_A", "ENGINE_1"));
    separator_->configurePowerSupply(1, createPowerConfig("PSU_B", "ENGINE_1"));

    separator_->configureProcessor(0, createProcessorConfig("CPU_A", "Freescale", "PowerPC"));
    separator_->configureProcessor(1, createProcessorConfig("CPU_B", "TI", "ARM"));

    separator_->configurePhysicalLocation(0, createLocationConfig("LOC_A", "FORWARD", "ZONE_1", 0.0, 0.0, 0.0));
    separator_->configurePhysicalLocation(1, createLocationConfig("LOC_B", "AFT", "ZONE_2", 2.0, 0.0, 0.0));

    separator_->configureIOBoard(0, createIOBoardConfig("IO_A"));
    separator_->configureIOBoard(1, createIOBoardConfig("IO_B"));

    EXPECT_FALSE(separator_->validateSeparation());
}

TEST_F(PhysicalChannelSeparationTest, ValidateSeparationIdenticalProcessors) {
    separator_->configurePowerSupply(0, createPowerConfig("PSU_A", "ENGINE_1"));
    separator_->configurePowerSupply(1, createPowerConfig("PSU_B", "ENGINE_2"));

    separator_->configureProcessor(0, createProcessorConfig("CPU_A", "Freescale", "PowerPC"));
    separator_->configureProcessor(1, createProcessorConfig("CPU_B", "Freescale", "PowerPC"));

    separator_->configurePhysicalLocation(0, createLocationConfig("LOC_A", "FORWARD", "ZONE_1", 0.0, 0.0, 0.0));
    separator_->configurePhysicalLocation(1, createLocationConfig("LOC_B", "AFT", "ZONE_2", 2.0, 0.0, 0.0));

    separator_->configureIOBoard(0, createIOBoardConfig("IO_A"));
    separator_->configureIOBoard(1, createIOBoardConfig("IO_B"));

    EXPECT_FALSE(separator_->validateSeparation());
}

TEST_F(PhysicalChannelSeparationTest, ValidateSeparationInsufficientPhysicalDistance) {
    separator_->configurePowerSupply(0, createPowerConfig("PSU_A", "ENGINE_1"));
    separator_->configurePowerSupply(1, createPowerConfig("PSU_B", "ENGINE_2"));

    separator_->configureProcessor(0, createProcessorConfig("CPU_A", "Freescale", "PowerPC"));
    separator_->configureProcessor(1, createProcessorConfig("CPU_B", "TI", "ARM"));

    separator_->configurePhysicalLocation(0, createLocationConfig("LOC_A", "FORWARD", "ZONE_1", 0.0, 0.0, 0.0));
    separator_->configurePhysicalLocation(1, createLocationConfig("LOC_B", "FORWARD", "ZONE_2", 0.5, 0.0, 0.0));

    separator_->configureIOBoard(0, createIOBoardConfig("IO_A"));
    separator_->configureIOBoard(1, createIOBoardConfig("IO_B"));

    EXPECT_FALSE(separator_->validateSeparation());
}

TEST_F(PhysicalChannelSeparationTest, HasIndependentPowerTrue) {
    separator_->configurePowerSupply(0, createPowerConfig("PSU_A", "ENGINE_1"));
    separator_->configurePowerSupply(1, createPowerConfig("PSU_B", "ENGINE_2"));

    EXPECT_TRUE(separator_->hasIndependentPower(0, 1));
}

TEST_F(PhysicalChannelSeparationTest, HasIndependentPowerFalse) {
    separator_->configurePowerSupply(0, createPowerConfig("PSU_A", "ENGINE_1"));
    separator_->configurePowerSupply(1, createPowerConfig("PSU_B", "ENGINE_1"));

    EXPECT_FALSE(separator_->hasIndependentPower(0, 1));
}

TEST_F(PhysicalChannelSeparationTest, HasIndependentPowerMissingConfig) {
    separator_->configurePowerSupply(0, createPowerConfig("PSU_A", "ENGINE_1"));
    EXPECT_FALSE(separator_->hasIndependentPower(0, 1));
}

TEST_F(PhysicalChannelSeparationTest, HasDiverseProcessorsTrue) {
    separator_->configureProcessor(0, createProcessorConfig("CPU_A", "Freescale", "PowerPC"));
    separator_->configureProcessor(1, createProcessorConfig("CPU_B", "TI", "ARM"));

    EXPECT_TRUE(separator_->hasDiverseProcessors(0, 1));
}

TEST_F(PhysicalChannelSeparationTest, HasDiverseProcessorsFalse) {
    separator_->configureProcessor(0, createProcessorConfig("CPU_A", "Freescale", "PowerPC"));
    separator_->configureProcessor(1, createProcessorConfig("CPU_B", "Freescale", "PowerPC"));

    EXPECT_FALSE(separator_->hasDiverseProcessors(0, 1));
}

TEST_F(PhysicalChannelSeparationTest, HasDiverseProcessorsDifferentArchitecture) {
    separator_->configureProcessor(0, createProcessorConfig("CPU_A", "Freescale", "PowerPC"));
    separator_->configureProcessor(1, createProcessorConfig("CPU_B", "Freescale", "ARM"));

    EXPECT_TRUE(separator_->hasDiverseProcessors(0, 1));
}

TEST_F(PhysicalChannelSeparationTest, GetPhysicalSeparationCorrectDistance) {
    separator_->configurePhysicalLocation(0, createLocationConfig("LOC_A", "FORWARD", "ZONE_1", 0.0, 0.0, 0.0));
    separator_->configurePhysicalLocation(1, createLocationConfig("LOC_B", "AFT", "ZONE_2", 3.0, 4.0, 0.0));

    double separation = separator_->getPhysicalSeparation(0, 1);
    EXPECT_NEAR(separation, 5.0, 0.001);
}

TEST_F(PhysicalChannelSeparationTest, GetPhysicalSeparation3D) {
    separator_->configurePhysicalLocation(0, createLocationConfig("LOC_A", "FORWARD", "ZONE_1", 0.0, 0.0, 0.0));
    separator_->configurePhysicalLocation(1, createLocationConfig("LOC_B", "AFT", "ZONE_2", 1.0, 1.0, 1.0));

    double separation = separator_->getPhysicalSeparation(0, 1);
    EXPECT_NEAR(separation, std::sqrt(3.0), 0.001);
}

TEST_F(PhysicalChannelSeparationTest, GetPhysicalSeparationMissingConfig) {
    separator_->configurePhysicalLocation(0, createLocationConfig("LOC_A", "FORWARD", "ZONE_1", 0.0, 0.0, 0.0));
    EXPECT_EQ(separator_->getPhysicalSeparation(0, 1), 0.0);
}

TEST_F(PhysicalChannelSeparationTest, AreThermallyIsolatedTrue) {
    separator_->configurePhysicalLocation(0, createLocationConfig("LOC_A", "FORWARD", "ZONE_1", 0.0, 0.0, 0.0));
    separator_->configurePhysicalLocation(1, createLocationConfig("LOC_B", "AFT", "ZONE_2", 2.0, 0.0, 0.0));

    EXPECT_TRUE(separator_->areThermallyIsolated(0, 1));
}

TEST_F(PhysicalChannelSeparationTest, AreThermallyIsolatedFalse) {
    separator_->configurePhysicalLocation(0, createLocationConfig("LOC_A", "FORWARD", "ZONE_1", 0.0, 0.0, 0.0));
    separator_->configurePhysicalLocation(1, createLocationConfig("LOC_B", "FORWARD", "ZONE_1", 2.0, 0.0, 0.0));

    EXPECT_FALSE(separator_->areThermallyIsolated(0, 1));
}

TEST_F(PhysicalChannelSeparationTest, GetIsolationStatusFullyIsolated) {
    configureFullyCompliantDualChannel();

    auto status = separator_->getIsolationStatus(0, 1);

    EXPECT_TRUE(status.power_isolated);
    EXPECT_TRUE(status.processor_isolated);
    EXPECT_TRUE(status.io_isolated);
    EXPECT_TRUE(status.physically_separated);
    EXPECT_TRUE(status.thermally_isolated);
    EXPECT_NEAR(status.isolation_quality, 1.0, 0.001);
    EXPECT_TRUE(status.isolation_violations.empty());
}

TEST_F(PhysicalChannelSeparationTest, GetIsolationStatusPartialIsolation) {
    separator_->configurePowerSupply(0, createPowerConfig("PSU_A", "ENGINE_1"));
    separator_->configurePowerSupply(1, createPowerConfig("PSU_B", "ENGINE_1"));

    separator_->configureProcessor(0, createProcessorConfig("CPU_A", "Freescale", "PowerPC"));
    separator_->configureProcessor(1, createProcessorConfig("CPU_B", "TI", "ARM"));

    separator_->configurePhysicalLocation(0, createLocationConfig("LOC_A", "FORWARD", "ZONE_1", 0.0, 0.0, 0.0));
    separator_->configurePhysicalLocation(1, createLocationConfig("LOC_B", "AFT", "ZONE_2", 2.0, 0.0, 0.0));

    separator_->configureIOBoard(0, createIOBoardConfig("IO_A"));
    separator_->configureIOBoard(1, createIOBoardConfig("IO_B"));

    auto status = separator_->getIsolationStatus(0, 1);

    EXPECT_FALSE(status.power_isolated);
    EXPECT_TRUE(status.processor_isolated);
    EXPECT_TRUE(status.io_isolated);
    EXPECT_TRUE(status.physically_separated);
    EXPECT_TRUE(status.thermally_isolated);
    EXPECT_NEAR(status.isolation_quality, 0.8, 0.001);
    EXPECT_FALSE(status.isolation_violations.empty());
}

TEST_F(PhysicalChannelSeparationTest, GetIsolationStatusInvalidChannels) {
    auto status = separator_->getIsolationStatus(0, 0);
    EXPECT_FALSE(status.isolation_violations.empty());

    status = separator_->getIsolationStatus(0, 10);
    EXPECT_FALSE(status.isolation_violations.empty());
}

TEST_F(PhysicalChannelSeparationTest, GetCommonModeFailureProbabilityLow) {
    configureFullyCompliantDualChannel();

    double cmf_prob = separator_->getCommonModeFailureProbability();
    EXPECT_LT(cmf_prob, requirements_.max_common_mode_failure_prob);
}

TEST_F(PhysicalChannelSeparationTest, GetCommonModeFailureProbabilityHighSharedResources) {
    separator_->configurePowerSupply(0, createPowerConfig("PSU_A", "ENGINE_1"));
    separator_->configurePowerSupply(1, createPowerConfig("PSU_B", "ENGINE_1"));

    separator_->configureProcessor(0, createProcessorConfig("CPU_A", "Freescale", "PowerPC"));
    separator_->configureProcessor(1, createProcessorConfig("CPU_B", "Freescale", "PowerPC"));

    separator_->configurePhysicalLocation(0, createLocationConfig("LOC_A", "FORWARD", "ZONE_1", 0.0, 0.0, 0.0));
    separator_->configurePhysicalLocation(1, createLocationConfig("LOC_B", "FORWARD", "ZONE_1", 0.5, 0.0, 0.0));

    separator_->configureIOBoard(0, createIOBoardConfig("IO_A", false));
    separator_->configureIOBoard(1, createIOBoardConfig("IO_B", false));

    double cmf_prob = separator_->getCommonModeFailureProbability();
    EXPECT_GT(cmf_prob, 1e-10);
}

TEST_F(PhysicalChannelSeparationTest, GetPowerSupplyConfigValid) {
    auto original = createPowerConfig("PSU_A", "ENGINE_1", 28.0);
    separator_->configurePowerSupply(0, original);

    auto retrieved = separator_->getPowerSupplyConfig(0);
    EXPECT_EQ(retrieved.supply_id, "PSU_A");
    EXPECT_EQ(retrieved.power_source, "ENGINE_1");
    EXPECT_EQ(retrieved.voltage_nominal, 28.0);
}

TEST_F(PhysicalChannelSeparationTest, GetPowerSupplyConfigInvalid) {
    auto config = separator_->getPowerSupplyConfig(5);
    EXPECT_TRUE(config.supply_id.empty());
}

TEST_F(PhysicalChannelSeparationTest, GetProcessorConfigValid) {
    auto original = createProcessorConfig("CPU_A", "Freescale", "PowerPC");
    separator_->configureProcessor(0, original);

    auto retrieved = separator_->getProcessorConfig(0);
    EXPECT_EQ(retrieved.processor_id, "CPU_A");
    EXPECT_EQ(retrieved.manufacturer, "Freescale");
    EXPECT_EQ(retrieved.architecture, "PowerPC");
}

TEST_F(PhysicalChannelSeparationTest, GetProcessorConfigInvalid) {
    auto config = separator_->getProcessorConfig(99);
    EXPECT_TRUE(config.processor_id.empty());
}

TEST_F(PhysicalChannelSeparationTest, MonitorSeparationIntegrityCompliant) {
    configureFullyCompliantDualChannel();
    EXPECT_TRUE(separator_->monitorSeparationIntegrity());
}

TEST_F(PhysicalChannelSeparationTest, MonitorSeparationIntegrityNonCompliant) {
    separator_->configurePowerSupply(0, createPowerConfig("PSU_A", "ENGINE_1"));
    separator_->configurePowerSupply(1, createPowerConfig("PSU_B", "ENGINE_1"));

    separator_->configureProcessor(0, createProcessorConfig("CPU_A", "Freescale", "PowerPC"));
    separator_->configureProcessor(1, createProcessorConfig("CPU_B", "TI", "ARM"));

    separator_->configurePhysicalLocation(0, createLocationConfig("LOC_A", "FORWARD", "ZONE_1", 0.0, 0.0, 0.0));
    separator_->configurePhysicalLocation(1, createLocationConfig("LOC_B", "AFT", "ZONE_2", 2.0, 0.0, 0.0));

    separator_->configureIOBoard(0, createIOBoardConfig("IO_A"));
    separator_->configureIOBoard(1, createIOBoardConfig("IO_B"));

    EXPECT_FALSE(separator_->monitorSeparationIntegrity());
}

TEST_F(PhysicalChannelSeparationTest, RunValidationTestsPass) {
    configureFullyCompliantDualChannel();
    EXPECT_TRUE(separator_->runValidationTests());
}

TEST_F(PhysicalChannelSeparationTest, RunValidationTestsFailIncomplete) {
    separator_->configurePowerSupply(0, createPowerConfig("PSU_A", "ENGINE_1"));
    EXPECT_FALSE(separator_->runValidationTests());
}

TEST_F(PhysicalChannelSeparationTest, GenerateComplianceReportNotEmpty) {
    configureFullyCompliantDualChannel();
    std::string report = separator_->generateComplianceReport();

    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("Physical Channel Separation"), std::string::npos);
    EXPECT_NE(report.find("COMPLIANT"), std::string::npos);
}

TEST_F(PhysicalChannelSeparationTest, GenerateComplianceReportContainsRequirements) {
    configureFullyCompliantDualChannel();
    std::string report = separator_->generateComplianceReport();

    EXPECT_NE(report.find("FCC-1.3.11"), std::string::npos);
    EXPECT_NE(report.find("FCC-1.3.12"), std::string::npos);
    EXPECT_NE(report.find("FCC-1.3.13"), std::string::npos);
    EXPECT_NE(report.find("FCC-1.3.14"), std::string::npos);
    EXPECT_NE(report.find("FCC-1.3.15"), std::string::npos);
    EXPECT_NE(report.find("SR-FCC-01"), std::string::npos);
}

TEST_F(PhysicalChannelSeparationTest, GenerateComplianceReportNonCompliant) {
    separator_->configurePowerSupply(0, createPowerConfig("PSU_A", "ENGINE_1"));
    separator_->configurePowerSupply(1, createPowerConfig("PSU_B", "ENGINE_1"));

    separator_->configureProcessor(0, createProcessorConfig("CPU_A", "Freescale", "PowerPC"));
    separator_->configureProcessor(1, createProcessorConfig("CPU_B", "Freescale", "PowerPC"));

    separator_->configurePhysicalLocation(0, createLocationConfig("LOC_A", "FORWARD", "ZONE_1", 0.0, 0.0, 0.0));
    separator_->configurePhysicalLocation(1, createLocationConfig("LOC_B", "FORWARD", "ZONE_1", 0.5, 0.0, 0.0));

    separator_->configureIOBoard(0, createIOBoardConfig("IO_A"));
    separator_->configureIOBoard(1, createIOBoardConfig("IO_B"));

    std::string report = separator_->generateComplianceReport();

    EXPECT_NE(report.find("NON-COMPLIANT"), std::string::npos);
    EXPECT_NE(report.find("FAIL"), std::string::npos);
}

TEST_F(PhysicalChannelSeparationTest, TripleChannelConfigurationCompliant) {
    ChannelSeparationRequirements triple_req;
    triple_req.min_physical_separation_m = 0.8;
    triple_req.independent_power_required = true;
    triple_req.diverse_processors_required = true;
    triple_req.separate_cooling_zones = true;
    triple_req.independent_io_boards = true;
    triple_req.max_common_mode_failure_prob = 1e-9;

    auto triple_separator = std::make_unique<PhysicalChannelSeparation>(3, triple_req);

    triple_separator->configurePowerSupply(0, createPowerConfig("PSU_A", "ENGINE_1"));
    triple_separator->configurePowerSupply(1, createPowerConfig("PSU_B", "ENGINE_2"));
    triple_separator->configurePowerSupply(2, createPowerConfig("PSU_C", "APU"));

    triple_separator->configureProcessor(0, createProcessorConfig("CPU_A", "Freescale", "PowerPC"));
    triple_separator->configureProcessor(1, createProcessorConfig("CPU_B", "TI", "ARM"));
    triple_separator->configureProcessor(2, createProcessorConfig("CPU_C", "Intel", "x86"));

    triple_separator->configurePhysicalLocation(0, createLocationConfig("LOC_A", "FORWARD", "ZONE_1", 0.0, 0.0, 0.0));
    triple_separator->configurePhysicalLocation(1, createLocationConfig("LOC_B", "CENTER", "ZONE_2", 1.0, 0.0, 0.0));
    triple_separator->configurePhysicalLocation(2, createLocationConfig("LOC_C", "AFT", "ZONE_3", 2.0, 0.0, 0.0));

    triple_separator->configureIOBoard(0, createIOBoardConfig("IO_A"));
    triple_separator->configureIOBoard(1, createIOBoardConfig("IO_B"));
    triple_separator->configureIOBoard(2, createIOBoardConfig("IO_C"));

    EXPECT_TRUE(triple_separator->validateSeparation());
    EXPECT_TRUE(triple_separator->runValidationTests());
}

TEST_F(PhysicalChannelSeparationTest, ValidationCachingBehavior) {
    configureFullyCompliantDualChannel();

    bool first_result = separator_->validateSeparation();
    bool second_result = separator_->validateSeparation();

    EXPECT_EQ(first_result, second_result);
}

TEST_F(PhysicalChannelSeparationTest, ValidationCacheInvalidatedOnConfigChange) {
    configureFullyCompliantDualChannel();

    EXPECT_TRUE(separator_->validateSeparation());

    separator_->configurePowerSupply(1, createPowerConfig("PSU_B", "ENGINE_1"));

    EXPECT_FALSE(separator_->validateSeparation());
}

TEST_F(PhysicalChannelSeparationTest, IOBoardWithoutGalvanicIsolation) {
    separator_->configurePowerSupply(0, createPowerConfig("PSU_A", "ENGINE_1"));
    separator_->configurePowerSupply(1, createPowerConfig("PSU_B", "ENGINE_2"));

    separator_->configureProcessor(0, createProcessorConfig("CPU_A", "Freescale", "PowerPC"));
    separator_->configureProcessor(1, createProcessorConfig("CPU_B", "TI", "ARM"));

    separator_->configurePhysicalLocation(0, createLocationConfig("LOC_A", "FORWARD", "ZONE_1", 0.0, 0.0, 0.0));
    separator_->configurePhysicalLocation(1, createLocationConfig("LOC_B", "AFT", "ZONE_2", 2.0, 0.0, 0.0));

    separator_->configureIOBoard(0, createIOBoardConfig("IO_A", false));
    separator_->configureIOBoard(1, createIOBoardConfig("IO_B", true));

    EXPECT_FALSE(separator_->validateSeparation());
}

TEST_F(PhysicalChannelSeparationTest, SameIOBoardForBothChannels) {
    separator_->configurePowerSupply(0, createPowerConfig("PSU_A", "ENGINE_1"));
    separator_->configurePowerSupply(1, createPowerConfig("PSU_B", "ENGINE_2"));

    separator_->configureProcessor(0, createProcessorConfig("CPU_A", "Freescale", "PowerPC"));
    separator_->configureProcessor(1, createProcessorConfig("CPU_B", "TI", "ARM"));

    separator_->configurePhysicalLocation(0, createLocationConfig("LOC_A", "FORWARD", "ZONE_1", 0.0, 0.0, 0.0));
    separator_->configurePhysicalLocation(1, createLocationConfig("LOC_B", "AFT", "ZONE_2", 2.0, 0.0, 0.0));

    separator_->configureIOBoard(0, createIOBoardConfig("IO_SHARED"));
    separator_->configureIOBoard(1, createIOBoardConfig("IO_SHARED"));

    EXPECT_FALSE(separator_->validateSeparation());
}

