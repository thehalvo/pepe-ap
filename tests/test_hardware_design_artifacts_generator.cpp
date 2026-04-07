#include <gtest/gtest.h>
#include "hardware_design_artifacts_generator.h"
#include "sensor_interface_board_do254_compliance.h"
#include "hardware_compliance_tracker.h"
#include <memory>
#include <filesystem>

namespace ap {
namespace hardware {
namespace test {

/**
 * @brief Test fixture for HardwareDesignArtifactsGenerator tests
 *
 * Tests hardware design artifact generation for DO-254 compliance per:
 * - CR-HW-01: Custom hardware boards interfacing with safety critical sensors
 *             shall align with DO-254 guidelines for Level A or Level B hardware
 * - CR-HW-02: Hardware requirements shall be traceable to system requirements
 * - CR-HW-03: Hardware design verification shall demonstrate compliance with
 *             all hardware requirements
 */
class HardwareDesignArtifactsGeneratorTest : public ::testing::Test {
protected:
    void SetUp() override {
        generator_ = std::make_unique<HardwareDesignArtifactsGenerator>();

        ArtifactGeneratorConfig config;
        config.output_directory = "/tmp/hw_artifacts_test";
        config.schematic_subdirectory = "schematics";
        config.hdl_subdirectory = "hdl";
        config.pcb_subdirectory = "pcb";
        config.minimum_dal = HardwareDAL::LEVEL_B;
        config.enforce_dal_compliance = true;
        config.generate_testbenches = true;
        config.include_traceability = true;

        auto status = generator_->initialize(config);
        ASSERT_EQ(status, StatusCode::SUCCESS);
    }

    void TearDown() override {
        if (generator_) {
            generator_->shutdown();
        }
    }

    std::unique_ptr<HardwareDesignArtifactsGenerator> generator_;
};

// ============================================================================
// Initialization Tests
// ============================================================================

TEST_F(HardwareDesignArtifactsGeneratorTest, InitializationSuccess) {
    // Generator was initialized in SetUp, verify it can be re-initialized after shutdown
    generator_->shutdown();

    ArtifactGeneratorConfig config;
    config.output_directory = "/tmp/hw_artifacts_test";
    auto status = generator_->initialize(config);
    EXPECT_EQ(status, StatusCode::SUCCESS);
}

TEST_F(HardwareDesignArtifactsGeneratorTest, DoubleInitializationReturnsAlreadyInitialized) {
    ArtifactGeneratorConfig config;
    config.output_directory = "/tmp/hw_artifacts_test";
    auto status = generator_->initialize(config);
    EXPECT_EQ(status, StatusCode::ALREADY_INITIALIZED);
}

TEST_F(HardwareDesignArtifactsGeneratorTest, ShutdownSuccess) {
    auto status = generator_->shutdown();
    EXPECT_EQ(status, StatusCode::SUCCESS);
}

// ============================================================================
// Schematic Generation Tests
// ============================================================================

TEST_F(HardwareDesignArtifactsGeneratorTest, GenerateAirDataInterfaceSchematic) {
    auto schematic = generator_->generateAirDataInterfaceSchematic("BOARD-001", HardwareDAL::LEVEL_A);

    EXPECT_FALSE(schematic.design_id.empty());
    EXPECT_EQ(schematic.design_name, "Air Data Interface Board");
    EXPECT_EQ(schematic.dal_level, HardwareDAL::LEVEL_A);
    EXPECT_EQ(schematic.board_id, "BOARD-001");
    EXPECT_FALSE(schematic.sheets.empty());

    // Verify sheet contents
    const auto& main_sheet = schematic.sheets[0];
    EXPECT_FALSE(main_sheet.components.empty());
    EXPECT_FALSE(main_sheet.nets.empty());

    // Verify requirements traceability per CR-HW-02
    EXPECT_FALSE(schematic.linked_requirements.empty());
    bool has_fr_sif_01 = std::find(schematic.linked_requirements.begin(),
                                    schematic.linked_requirements.end(),
                                    "FR-SIF-01") != schematic.linked_requirements.end();
    EXPECT_TRUE(has_fr_sif_01);
}

TEST_F(HardwareDesignArtifactsGeneratorTest, GenerateInertialInterfaceSchematic) {
    auto schematic = generator_->generateInertialInterfaceSchematic("BOARD-002", HardwareDAL::LEVEL_A);

    EXPECT_FALSE(schematic.design_id.empty());
    EXPECT_EQ(schematic.design_name, "Inertial Interface Board");
    EXPECT_EQ(schematic.dal_level, HardwareDAL::LEVEL_A);

    // DAL A should have redundant IMU per FR-SIF-04
    const auto& sheet = schematic.sheets[0];
    int imu_count = 0;
    for (const auto& comp : sheet.components) {
        if (comp.description.find("IMU") != std::string::npos) {
            imu_count++;
        }
    }
    EXPECT_GE(imu_count, 2); // Should have redundant IMU for DAL A
}

TEST_F(HardwareDesignArtifactsGeneratorTest, GenerateARINC429InterfaceSchematic) {
    auto schematic = generator_->generateARINC429InterfaceSchematic("BOARD-003", HardwareDAL::LEVEL_B, 4);

    EXPECT_FALSE(schematic.design_id.empty());
    EXPECT_EQ(schematic.design_name, "ARINC 429 Interface Board");
    EXPECT_EQ(schematic.dal_level, HardwareDAL::LEVEL_B);

    // Verify 4 channel transceivers
    const auto& sheet = schematic.sheets[0];
    int transceiver_count = 0;
    for (const auto& comp : sheet.components) {
        if (comp.description.find("ARINC 429") != std::string::npos &&
            comp.description.find("Line Driver") != std::string::npos) {
            transceiver_count++;
        }
    }
    EXPECT_EQ(transceiver_count, 4);

    // Verify IR-FCC-01 requirement traceability
    bool has_ir_fcc_01 = std::find(schematic.linked_requirements.begin(),
                                    schematic.linked_requirements.end(),
                                    "IR-FCC-01") != schematic.linked_requirements.end();
    EXPECT_TRUE(has_ir_fcc_01);
}

TEST_F(HardwareDesignArtifactsGeneratorTest, GenerateSchematicByBoardType) {
    auto schematic = generator_->generateSchematic(
        SensorInterfaceBoardType::ARINC_429_INTERFACE, "BOARD-004", HardwareDAL::LEVEL_B);

    EXPECT_EQ(schematic.design_name, "ARINC 429 Interface Board");
}

TEST_F(HardwareDesignArtifactsGeneratorTest, SchematicContainsPowerSupplySection) {
    auto schematic = generator_->generateAirDataInterfaceSchematic("BOARD-005", HardwareDAL::LEVEL_A);

    const auto& sheet = schematic.sheets[0];
    bool has_power_connector = false;
    bool has_regulator = false;

    for (const auto& comp : sheet.components) {
        if (comp.reference_designator.find("J_PWR") != std::string::npos) {
            has_power_connector = true;
        }
        if (comp.description.find("LDO") != std::string::npos ||
            comp.description.find("regulator") != std::string::npos) {
            has_regulator = true;
        }
    }

    EXPECT_TRUE(has_power_connector);
    EXPECT_TRUE(has_regulator);
}

TEST_F(HardwareDesignArtifactsGeneratorTest, SchematicContainsESDProtection) {
    auto schematic = generator_->generateAirDataInterfaceSchematic("BOARD-006", HardwareDAL::LEVEL_B);

    const auto& sheet = schematic.sheets[0];
    bool has_esd = false;

    for (const auto& comp : sheet.components) {
        if (comp.reference_designator.find("D_ESD") != std::string::npos ||
            comp.description.find("ESD") != std::string::npos) {
            has_esd = true;
            break;
        }
    }

    EXPECT_TRUE(has_esd);
}

// ============================================================================
// HDL Generation Tests
// ============================================================================

TEST_F(HardwareDesignArtifactsGeneratorTest, GenerateHDLDesign) {
    auto hdl = generator_->generateHDL(
        SensorInterfaceBoardType::ARINC_429_INTERFACE,
        "BOARD-010",
        HardwareDAL::LEVEL_A,
        HDLLanguage::VHDL_2008);

    EXPECT_FALSE(hdl.design_id.empty());
    EXPECT_EQ(hdl.dal_level, HardwareDAL::LEVEL_A);
    EXPECT_EQ(hdl.primary_language, HDLLanguage::VHDL_2008);
    EXPECT_FALSE(hdl.modules.empty());
    EXPECT_FALSE(hdl.top_module.empty());

    // Verify requirements traceability
    EXPECT_FALSE(hdl.linked_requirements.empty());
}

TEST_F(HardwareDesignArtifactsGeneratorTest, GenerateARINC429ReceiverHDL) {
    auto module = generator_->generateARINC429ReceiverHDL("arinc429_rx", 4, HDLLanguage::VHDL_2008);

    EXPECT_EQ(module.module_name, "arinc429_rx");
    EXPECT_EQ(module.language, HDLLanguage::VHDL_2008);
    EXPECT_FALSE(module.ports.empty());
    EXPECT_FALSE(module.processes.empty());

    // Verify clock and reset ports
    bool has_clk = false;
    bool has_rst = false;
    for (const auto& port : module.ports) {
        if (port.port_name == "clk") has_clk = true;
        if (port.port_name == "rst_n") has_rst = true;
    }
    EXPECT_TRUE(has_clk);
    EXPECT_TRUE(has_rst);

    // Verify data output port with proper width
    bool has_data_out = false;
    for (const auto& port : module.ports) {
        if (port.port_name == "data_out" && port.width == 32) {
            has_data_out = true;
            break;
        }
    }
    EXPECT_TRUE(has_data_out);

    // Verify IR-FCC-01 requirement traceability
    bool has_ir_fcc_01 = std::find(module.linked_requirements.begin(),
                                    module.linked_requirements.end(),
                                    "IR-FCC-01") != module.linked_requirements.end();
    EXPECT_TRUE(has_ir_fcc_01);
}

TEST_F(HardwareDesignArtifactsGeneratorTest, GenerateARINC429TransmitterHDL) {
    auto module = generator_->generateARINC429TransmitterHDL("arinc429_tx", 2, HDLLanguage::VERILOG_2001);

    EXPECT_EQ(module.module_name, "arinc429_tx");
    EXPECT_EQ(module.language, HDLLanguage::VERILOG_2001);
    EXPECT_FALSE(module.ports.empty());

    // Verify transmit ports
    bool has_tx_a = false;
    bool has_tx_b = false;
    for (const auto& port : module.ports) {
        if (port.port_name.find("tx_a") != std::string::npos) has_tx_a = true;
        if (port.port_name.find("tx_b") != std::string::npos) has_tx_b = true;
    }
    EXPECT_TRUE(has_tx_a);
    EXPECT_TRUE(has_tx_b);
}

TEST_F(HardwareDesignArtifactsGeneratorTest, GenerateADCInterfaceHDL) {
    auto module = generator_->generateADCInterfaceHDL("adc_if", 8, 24, HDLLanguage::VHDL_2008);

    EXPECT_EQ(module.module_name, "adc_if");
    EXPECT_FALSE(module.ports.empty());

    // Verify SPI interface ports
    bool has_spi_sclk = false;
    bool has_spi_miso = false;
    for (const auto& port : module.ports) {
        if (port.port_name == "spi_sclk") has_spi_sclk = true;
        if (port.port_name == "spi_miso") has_spi_miso = true;
    }
    EXPECT_TRUE(has_spi_sclk);
    EXPECT_TRUE(has_spi_miso);

    // Verify 24-bit data output
    bool has_24bit_output = false;
    for (const auto& port : module.ports) {
        if (port.port_name == "adc_data" && port.width == 24) {
            has_24bit_output = true;
            break;
        }
    }
    EXPECT_TRUE(has_24bit_output);
}

TEST_F(HardwareDesignArtifactsGeneratorTest, GenerateSensorVoterHDL) {
    auto module = generator_->generateSensorVoterHDL("voter", 3, 32, HDLLanguage::VHDL_2008);

    EXPECT_EQ(module.module_name, "voter");
    EXPECT_FALSE(module.ports.empty());

    // Verify sensor input ports (3 channels)
    int sensor_input_count = 0;
    for (const auto& port : module.ports) {
        if (port.port_name.find("sensor_data") != std::string::npos) {
            sensor_input_count++;
        }
    }
    EXPECT_EQ(sensor_input_count, 3);

    // Verify voted output
    bool has_voted_data = false;
    for (const auto& port : module.ports) {
        if (port.port_name == "voted_data") {
            has_voted_data = true;
            break;
        }
    }
    EXPECT_TRUE(has_voted_data);

    // Verify SR-SIF-06 requirement traceability (sensor voting)
    bool has_sr_sif_06 = std::find(module.linked_requirements.begin(),
                                    module.linked_requirements.end(),
                                    "SR-SIF-06") != module.linked_requirements.end();
    EXPECT_TRUE(has_sr_sif_06);
}

TEST_F(HardwareDesignArtifactsGeneratorTest, GenerateTestbench) {
    auto module = generator_->generateARINC429ReceiverHDL("arinc429_rx", 2, HDLLanguage::VHDL_2008);
    auto testbench = generator_->generateTestbench(module);

    EXPECT_EQ(testbench.module_name, "arinc429_rx_tb");
    EXPECT_FALSE(testbench.signals.empty());
    EXPECT_FALSE(testbench.processes.empty());

    // Verify clock generation process
    bool has_clk_gen = false;
    for (const auto& proc : testbench.processes) {
        if (proc.process_name.find("clk_gen") != std::string::npos) {
            has_clk_gen = true;
            break;
        }
    }
    EXPECT_TRUE(has_clk_gen);
}

TEST_F(HardwareDesignArtifactsGeneratorTest, GenerateHDLSourceCodeVHDL) {
    auto module = generator_->generateARINC429ReceiverHDL("test_rx", 1, HDLLanguage::VHDL_2008);
    std::string code = generator_->generateHDLSourceCode(module);

    // Verify VHDL structure
    EXPECT_TRUE(code.find("library IEEE") != std::string::npos);
    EXPECT_TRUE(code.find("entity test_rx is") != std::string::npos);
    EXPECT_TRUE(code.find("architecture rtl") != std::string::npos);
    EXPECT_TRUE(code.find("port") != std::string::npos);
}

TEST_F(HardwareDesignArtifactsGeneratorTest, GenerateHDLSourceCodeVerilog) {
    auto module = generator_->generateARINC429ReceiverHDL("test_rx", 1, HDLLanguage::VERILOG_2001);
    std::string code = generator_->generateHDLSourceCode(module);

    // Verify Verilog structure
    EXPECT_TRUE(code.find("module test_rx") != std::string::npos);
    EXPECT_TRUE(code.find("input") != std::string::npos);
    EXPECT_TRUE(code.find("output") != std::string::npos);
    EXPECT_TRUE(code.find("endmodule") != std::string::npos);
}

// ============================================================================
// PCB Layout Generation Tests
// ============================================================================

TEST_F(HardwareDesignArtifactsGeneratorTest, GeneratePCBLayout) {
    auto schematic = generator_->generateAirDataInterfaceSchematic("BOARD-020", HardwareDAL::LEVEL_A);
    auto pcb = generator_->generatePCBLayout(
        SensorInterfaceBoardType::AIR_DATA_INTERFACE,
        "BOARD-020",
        HardwareDAL::LEVEL_A,
        schematic);

    EXPECT_FALSE(pcb.design_id.empty());
    EXPECT_EQ(pcb.dal_level, HardwareDAL::LEVEL_A);
    EXPECT_GT(pcb.board_width_mm, 0.0);
    EXPECT_GT(pcb.board_height_mm, 0.0);
    EXPECT_GT(pcb.board_thickness_mm, 0.0);
    EXPECT_FALSE(pcb.layer_stack.empty());
    EXPECT_EQ(pcb.schematic_id, schematic.design_id);

    // Verify CR-HW-01 requirement traceability
    bool has_cr_hw_01 = std::find(pcb.linked_requirements.begin(),
                                   pcb.linked_requirements.end(),
                                   "CR-HW-01") != pcb.linked_requirements.end();
    EXPECT_TRUE(has_cr_hw_01);
}

TEST_F(HardwareDesignArtifactsGeneratorTest, GenerateLayerStackDALA) {
    auto stack = generator_->generateLayerStack(HardwareDAL::LEVEL_A, 8);

    EXPECT_GE(stack.size(), 8);

    // Verify layer types
    bool has_top_signal = false;
    bool has_ground_plane = false;
    bool has_power_plane = false;
    bool has_bottom_signal = false;

    for (const auto& layer : stack) {
        if (layer.layer_type == PCBLayerType::SIGNAL_TOP) has_top_signal = true;
        if (layer.layer_type == PCBLayerType::GROUND_PLANE) has_ground_plane = true;
        if (layer.layer_type == PCBLayerType::POWER_PLANE) has_power_plane = true;
        if (layer.layer_type == PCBLayerType::SIGNAL_BOTTOM) has_bottom_signal = true;
    }

    EXPECT_TRUE(has_top_signal);
    EXPECT_TRUE(has_ground_plane);
    EXPECT_TRUE(has_power_plane);
    EXPECT_TRUE(has_bottom_signal);
}

TEST_F(HardwareDesignArtifactsGeneratorTest, GenerateLayerStackDALB) {
    auto stack = generator_->generateLayerStack(HardwareDAL::LEVEL_B, 6);

    EXPECT_GE(stack.size(), 6);
}

TEST_F(HardwareDesignArtifactsGeneratorTest, GenerateDesignRulesDALA) {
    auto rules = generator_->generateDesignRules(HardwareDAL::LEVEL_A);

    // DAL A should have tighter tolerances
    EXPECT_GE(rules.min_trace_width_mm, 0.1);
    EXPECT_GE(rules.min_clearance_mm, 0.1);
    EXPECT_GE(rules.min_via_drill_mm, 0.2);
    EXPECT_GT(rules.differential_impedance_ohm, 0.0);
    EXPECT_GT(rules.single_ended_impedance_ohm, 0.0);

    // Verify per-class rules exist
    EXPECT_FALSE(rules.class_trace_widths.empty());
    EXPECT_FALSE(rules.class_clearances.empty());
}

TEST_F(HardwareDesignArtifactsGeneratorTest, GenerateDesignRulesDALB) {
    auto rules_a = generator_->generateDesignRules(HardwareDAL::LEVEL_A);
    auto rules_b = generator_->generateDesignRules(HardwareDAL::LEVEL_B);

    // DAL A should have tighter or equal tolerances to DAL B
    EXPECT_GE(rules_a.min_trace_width_mm, rules_b.min_trace_width_mm);
    EXPECT_GE(rules_a.min_via_annular_mm, rules_b.min_via_annular_mm);
}

TEST_F(HardwareDesignArtifactsGeneratorTest, AutoPlaceComponents) {
    auto schematic = generator_->generateAirDataInterfaceSchematic("BOARD-021", HardwareDAL::LEVEL_B);
    auto pcb = generator_->generatePCBLayout(
        SensorInterfaceBoardType::AIR_DATA_INTERFACE,
        "BOARD-021",
        HardwareDAL::LEVEL_B,
        schematic);

    // Verify components were placed
    EXPECT_FALSE(pcb.placements.empty());

    // Verify placements are within board boundaries
    for (const auto& placement : pcb.placements) {
        EXPECT_GE(placement.x_mm, 0.0);
        EXPECT_GE(placement.y_mm, 0.0);
        EXPECT_LE(placement.x_mm, pcb.board_width_mm);
        EXPECT_LE(placement.y_mm, pcb.board_height_mm);
    }
}

// ============================================================================
// Design Verification Tests
// ============================================================================

TEST_F(HardwareDesignArtifactsGeneratorTest, RunSchematicDRC) {
    auto schematic = generator_->generateAirDataInterfaceSchematic("BOARD-030", HardwareDAL::LEVEL_B);
    auto report = generator_->runSchematicDRC(schematic);

    EXPECT_FALSE(report.report_id.empty());
    EXPECT_EQ(report.design_id, schematic.design_id);
    EXPECT_EQ(report.design_type, "schematic");
    EXPECT_FALSE(report.drc_results.empty());
    EXPECT_GE(report.coverage_percentage, 0.0);
    EXPECT_LE(report.coverage_percentage, 100.0);
}

TEST_F(HardwareDesignArtifactsGeneratorTest, RunHDLDRC) {
    auto hdl = generator_->generateHDL(
        SensorInterfaceBoardType::ARINC_429_INTERFACE,
        "BOARD-031",
        HardwareDAL::LEVEL_B,
        HDLLanguage::VHDL_2008);
    auto report = generator_->runHDLDRC(hdl);

    EXPECT_FALSE(report.report_id.empty());
    EXPECT_EQ(report.design_id, hdl.design_id);
    EXPECT_EQ(report.design_type, "hdl");
}

TEST_F(HardwareDesignArtifactsGeneratorTest, RunPCBLayoutDRC) {
    auto schematic = generator_->generateAirDataInterfaceSchematic("BOARD-032", HardwareDAL::LEVEL_B);
    auto pcb = generator_->generatePCBLayout(
        SensorInterfaceBoardType::AIR_DATA_INTERFACE,
        "BOARD-032",
        HardwareDAL::LEVEL_B,
        schematic);
    auto report = generator_->runPCBLayoutDRC(pcb);

    EXPECT_FALSE(report.report_id.empty());
    EXPECT_EQ(report.design_id, pcb.design_id);
    EXPECT_EQ(report.design_type, "pcb");
}

// ============================================================================
// Artifact Management Tests
// ============================================================================

TEST_F(HardwareDesignArtifactsGeneratorTest, RegisterAndRetrieveSchematic) {
    auto schematic = generator_->generateAirDataInterfaceSchematic("BOARD-040", HardwareDAL::LEVEL_B);
    auto status = generator_->registerSchematicDesign(schematic);
    EXPECT_EQ(status, StatusCode::SUCCESS);

    auto retrieved = generator_->getSchematicDesign(schematic.design_id);
    ASSERT_TRUE(retrieved.has_value());
    EXPECT_EQ(retrieved->design_id, schematic.design_id);
    EXPECT_EQ(retrieved->board_id, schematic.board_id);
}

TEST_F(HardwareDesignArtifactsGeneratorTest, RegisterAndRetrieveHDL) {
    auto hdl = generator_->generateHDL(
        SensorInterfaceBoardType::ARINC_429_INTERFACE,
        "BOARD-041",
        HardwareDAL::LEVEL_B,
        HDLLanguage::VHDL_2008);
    auto status = generator_->registerHDLDesign(hdl);
    EXPECT_EQ(status, StatusCode::SUCCESS);

    auto retrieved = generator_->getHDLDesign(hdl.design_id);
    ASSERT_TRUE(retrieved.has_value());
    EXPECT_EQ(retrieved->design_id, hdl.design_id);
}

TEST_F(HardwareDesignArtifactsGeneratorTest, RegisterAndRetrievePCBLayout) {
    auto schematic = generator_->generateAirDataInterfaceSchematic("BOARD-042", HardwareDAL::LEVEL_B);
    auto pcb = generator_->generatePCBLayout(
        SensorInterfaceBoardType::AIR_DATA_INTERFACE,
        "BOARD-042",
        HardwareDAL::LEVEL_B,
        schematic);
    auto status = generator_->registerPCBLayoutDesign(pcb);
    EXPECT_EQ(status, StatusCode::SUCCESS);

    auto retrieved = generator_->getPCBLayoutDesign(pcb.design_id);
    ASSERT_TRUE(retrieved.has_value());
    EXPECT_EQ(retrieved->design_id, pcb.design_id);
}

TEST_F(HardwareDesignArtifactsGeneratorTest, GetDesignsForBoard) {
    std::string board_id = "BOARD-043";

    // Generate and register all artifacts
    auto schematic = generator_->generateAirDataInterfaceSchematic(board_id, HardwareDAL::LEVEL_B);
    generator_->registerSchematicDesign(schematic);

    auto hdl = generator_->generateHDL(
        SensorInterfaceBoardType::AIR_DATA_INTERFACE,
        board_id,
        HardwareDAL::LEVEL_B,
        HDLLanguage::VHDL_2008);
    generator_->registerHDLDesign(hdl);

    auto pcb = generator_->generatePCBLayout(
        SensorInterfaceBoardType::AIR_DATA_INTERFACE,
        board_id,
        HardwareDAL::LEVEL_B,
        schematic);
    generator_->registerPCBLayoutDesign(pcb);

    // Retrieve all designs for board
    auto [schematics, hdl_designs, pcb_layouts] = generator_->getDesignsForBoard(board_id);

    EXPECT_EQ(schematics.size(), 1);
    EXPECT_EQ(hdl_designs.size(), 1);
    EXPECT_EQ(pcb_layouts.size(), 1);
}

TEST_F(HardwareDesignArtifactsGeneratorTest, GetNonExistentDesignReturnsNullopt) {
    auto result = generator_->getSchematicDesign("NON_EXISTENT_ID");
    EXPECT_FALSE(result.has_value());
}

// ============================================================================
// Certification Evidence Tests
// ============================================================================

TEST_F(HardwareDesignArtifactsGeneratorTest, GenerateArtifactSummaryReport) {
    std::string board_id = "BOARD-050";

    auto schematic = generator_->generateAirDataInterfaceSchematic(board_id, HardwareDAL::LEVEL_A);
    generator_->registerSchematicDesign(schematic);

    auto hdl = generator_->generateHDL(
        SensorInterfaceBoardType::AIR_DATA_INTERFACE,
        board_id,
        HardwareDAL::LEVEL_A,
        HDLLanguage::VHDL_2008);
    generator_->registerHDLDesign(hdl);

    std::string report = generator_->generateArtifactSummaryReport(board_id);

    // Verify report contains expected sections
    EXPECT_TRUE(report.find("Hardware Design Artifacts Summary Report") != std::string::npos);
    EXPECT_TRUE(report.find("Board ID: " + board_id) != std::string::npos);
    EXPECT_TRUE(report.find("DO-254") != std::string::npos);
    EXPECT_TRUE(report.find("Schematics:") != std::string::npos);
    EXPECT_TRUE(report.find("HDL Designs:") != std::string::npos);
    EXPECT_TRUE(report.find("Requirements Coverage:") != std::string::npos);
    EXPECT_TRUE(report.find("CR-HW-01") != std::string::npos);
    EXPECT_TRUE(report.find("CR-HW-02") != std::string::npos);
    EXPECT_TRUE(report.find("CR-HW-03") != std::string::npos);
}

// ============================================================================
// Factory Tests
// ============================================================================

TEST_F(HardwareDesignArtifactsGeneratorTest, FactoryCreateDALAGenerator) {
    auto dal_a_gen = HardwareDesignArtifactsFactory::createDALAGenerator("/tmp/dal_a_test");
    EXPECT_NE(dal_a_gen, nullptr);
}

TEST_F(HardwareDesignArtifactsGeneratorTest, FactoryCreateDALBGenerator) {
    auto dal_b_gen = HardwareDesignArtifactsFactory::createDALBGenerator("/tmp/dal_b_test");
    EXPECT_NE(dal_b_gen, nullptr);
}

TEST_F(HardwareDesignArtifactsGeneratorTest, FactoryCreateDefaultDesignRules) {
    auto rules_a = HardwareDesignArtifactsFactory::createDefaultDesignRules(HardwareDAL::LEVEL_A);
    auto rules_b = HardwareDesignArtifactsFactory::createDefaultDesignRules(HardwareDAL::LEVEL_B);

    EXPECT_GT(rules_a.min_trace_width_mm, 0.0);
    EXPECT_GT(rules_b.min_trace_width_mm, 0.0);
    EXPECT_EQ(rules_a.differential_impedance_ohm, 100.0);
    EXPECT_EQ(rules_a.single_ended_impedance_ohm, 50.0);
}

TEST_F(HardwareDesignArtifactsGeneratorTest, FactoryCreateStandardComponents) {
    auto components = HardwareDesignArtifactsFactory::createStandardComponents(
        SensorInterfaceBoardType::AIR_DATA_INTERFACE);

    EXPECT_FALSE(components.empty());

    // Verify standard components include regulator and decoupling
    bool has_regulator = false;
    bool has_cap = false;
    for (const auto& comp : components) {
        if (comp.description.find("regulator") != std::string::npos ||
            comp.description.find("LDO") != std::string::npos) {
            has_regulator = true;
        }
        if (comp.description.find("capacitor") != std::string::npos) {
            has_cap = true;
        }
    }
    EXPECT_TRUE(has_regulator);
    EXPECT_TRUE(has_cap);
}

// ============================================================================
// Integration with DO-254 Compliance Manager Tests
// ============================================================================

TEST_F(HardwareDesignArtifactsGeneratorTest, IntegrationWithComplianceManager) {
    // Create compliance manager
    auto compliance_tracker = std::make_shared<HardwareComplianceTracker>();
    DO254ComplianceConfig tracker_config;
    compliance_tracker->initialize(tracker_config);

    auto compliance_manager = std::make_shared<SensorInterfaceBoardDO254Compliance>();
    compliance_manager->initialize(compliance_tracker);

    // Create generator with compliance integration
    auto integrated_generator = std::make_unique<HardwareDesignArtifactsGenerator>();
    ArtifactGeneratorConfig config;
    config.output_directory = "/tmp/integrated_test";
    integrated_generator->initialize(config, compliance_manager);

    // Generate and register artifacts
    auto schematic = integrated_generator->generateAirDataInterfaceSchematic("INTEG-001", HardwareDAL::LEVEL_A);
    auto status = integrated_generator->registerSchematicDesign(schematic);
    EXPECT_EQ(status, StatusCode::SUCCESS);

    // Cleanup
    integrated_generator->shutdown();
    compliance_manager->shutdown();
}

// ============================================================================
// Requirements Traceability Tests (CR-HW-02)
// ============================================================================

TEST_F(HardwareDesignArtifactsGeneratorTest, SchematicComponentsHaveRequirementTraceability) {
    auto schematic = generator_->generateAirDataInterfaceSchematic("BOARD-060", HardwareDAL::LEVEL_A);

    int traced_components = 0;
    for (const auto& sheet : schematic.sheets) {
        for (const auto& comp : sheet.components) {
            if (!comp.linked_requirement_id.empty()) {
                traced_components++;
            }
        }
    }

    // Key components should have requirement traceability
    EXPECT_GT(traced_components, 0);
}

TEST_F(HardwareDesignArtifactsGeneratorTest, SchematicNetsHaveRequirementTraceability) {
    auto schematic = generator_->generateARINC429InterfaceSchematic("BOARD-061", HardwareDAL::LEVEL_B, 4);

    int traced_nets = 0;
    for (const auto& sheet : schematic.sheets) {
        for (const auto& net : sheet.nets) {
            if (!net.linked_requirement_id.empty()) {
                traced_nets++;
            }
        }
    }

    // Key signal nets should have requirement traceability
    EXPECT_GT(traced_nets, 0);
}

TEST_F(HardwareDesignArtifactsGeneratorTest, HDLPortsHaveRequirementTraceability) {
    auto module = generator_->generateARINC429ReceiverHDL("traced_rx", 2, HDLLanguage::VHDL_2008);

    int traced_ports = 0;
    for (const auto& port : module.ports) {
        if (!port.linked_requirement_id.empty()) {
            traced_ports++;
        }
    }

    // Key interface ports should have requirement traceability
    EXPECT_GT(traced_ports, 0);
}

TEST_F(HardwareDesignArtifactsGeneratorTest, HDLProcessesHaveRequirementTraceability) {
    auto module = generator_->generateSensorVoterHDL("traced_voter", 3, 32, HDLLanguage::VHDL_2008);

    int traced_processes = 0;
    for (const auto& process : module.processes) {
        if (!process.linked_requirement_id.empty()) {
            traced_processes++;
        }
    }

    // Key processes should have requirement traceability
    EXPECT_GT(traced_processes, 0);
}

} // namespace test
} // namespace hardware
} // namespace ap
