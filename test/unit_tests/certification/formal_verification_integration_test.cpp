#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "formal_verification_integration.h"
#include <filesystem>
#include <fstream>
#include <chrono>

using namespace ap::verification;
using namespace testing;

namespace fs = std::filesystem;

class FormalVerificationIntegrationTest : public ::testing::Test {
protected:
    void SetUp() override {
        integration_ = std::make_unique<FormalVerificationIntegration>();
        test_output_dir_ = fs::temp_directory_path() / "fvi_test";
        fs::create_directories(test_output_dir_);
    }

    void TearDown() override {
        if (fs::exists(test_output_dir_)) {
            fs::remove_all(test_output_dir_);
        }
    }

    FormalSpecification createTestSpec(const std::string& id,
                                       PropertyType type,
                                       DevelopmentAssuranceLevel dal) {
        FormalSpecification spec;
        spec.spec_id = id;
        spec.description = "Test specification " + id;
        spec.property_type = type;
        spec.formal_notation = "LTL";
        spec.property_formula = "G (request -> F grant)";
        spec.dal_level = dal;
        spec.requirement_id = "REQ_" + id;
        spec.certification_objective = "6.3.4.a";
        return spec;
    }

    FormalModel createTestModel() {
        FormalModel model;
        model.model_name = "TestAutopilot";
        model.model_type = "state_machine";
        model.state_machine.states = {"IDLE", "ACTIVE", "FAULT"};
        model.state_machine.initial_state = "IDLE";
        model.state_machine.final_states = {"FAULT"};

        FormalModel::StateMachine::Transition t1;
        t1.from_state = "IDLE";
        t1.to_state = "ACTIVE";
        t1.guard_condition = "enable";
        model.state_machine.transitions.push_back(t1);

        FormalModel::StateMachine::Transition t2;
        t2.from_state = "ACTIVE";
        t2.to_state = "FAULT";
        t2.guard_condition = "error";
        model.state_machine.transitions.push_back(t2);

        FormalModel::StateMachine::Transition t3;
        t3.from_state = "ACTIVE";
        t3.to_state = "IDLE";
        t3.guard_condition = "disable";
        model.state_machine.transitions.push_back(t3);

        return model;
    }

    std::unique_ptr<FormalVerificationIntegration> integration_;
    fs::path test_output_dir_;
};

// Test tool registration
TEST_F(FormalVerificationIntegrationTest, ToolRegistration) {
    // Registering with non existent path should fail
    EXPECT_FALSE(integration_->registerTool(FormalToolType::CBMC, "/nonexistent/path/cbmc"));

    // If cbmc exists on the system, registration should succeed
    // This is a system dependent test
}

// Test specification management
TEST_F(FormalVerificationIntegrationTest, SpecificationManagement) {
    auto spec1 = createTestSpec("SPEC_001", PropertyType::SAFETY, DevelopmentAssuranceLevel::LEVEL_A);
    auto spec2 = createTestSpec("SPEC_002", PropertyType::LIVENESS, DevelopmentAssuranceLevel::LEVEL_B);

    integration_->addSpecification(spec1);
    integration_->addSpecification(spec2);

    auto specs = integration_->getSpecifications();
    EXPECT_EQ(2, specs.size());
}

// Test FCC property generation
TEST_F(FormalVerificationIntegrationTest, GenerateFCCProperties) {
    auto fcc_props = AutopilotFormalProperties::generateFCCProperties();

    EXPECT_GE(fcc_props.size(), 3);

    // Verify timing property exists
    auto timing_prop = std::find_if(fcc_props.begin(), fcc_props.end(),
        [](const FormalSpecification& spec) {
            return spec.spec_id == "FCC_TIMING_001";
        });
    ASSERT_NE(timing_prop, fcc_props.end());
    EXPECT_EQ(PropertyType::TIMING, timing_prop->property_type);
    EXPECT_EQ(DevelopmentAssuranceLevel::LEVEL_A, timing_prop->dal_level);
    EXPECT_TRUE(timing_prop->timing.deadline_ms.has_value());
    EXPECT_EQ(20.0, timing_prop->timing.deadline_ms.value());
}

// Test envelope protection property generation
TEST_F(FormalVerificationIntegrationTest, GenerateEnvelopeProtectionProperties) {
    auto fep_props = AutopilotFormalProperties::generateEnvelopeProtectionProperties();

    EXPECT_GE(fep_props.size(), 2);

    // Verify FEP timing property
    auto timing_prop = std::find_if(fep_props.begin(), fep_props.end(),
        [](const FormalSpecification& spec) {
            return spec.spec_id == "FEP_TIMING_001";
        });
    ASSERT_NE(timing_prop, fep_props.end());
    EXPECT_TRUE(timing_prop->timing.response_time_ms.has_value());
    EXPECT_EQ(200.0, timing_prop->timing.response_time_ms.value());
}

// Test mode logic property generation
TEST_F(FormalVerificationIntegrationTest, GenerateModeLogicProperties) {
    auto mode_props = AutopilotFormalProperties::generateModeLogicProperties();

    EXPECT_GE(mode_props.size(), 7);

    // Verify no conflicting modes property
    auto conflict_prop = std::find_if(mode_props.begin(), mode_props.end(),
        [](const FormalSpecification& spec) {
            return spec.spec_id == "AFDM_CONFLICT_001";
        });
    ASSERT_NE(conflict_prop, mode_props.end());
    EXPECT_EQ(PropertyType::INVARIANT, conflict_prop->property_type);
    EXPECT_EQ("SR-AFDM-03", conflict_prop->requirement_id);
}

// Test redundancy property generation
TEST_F(FormalVerificationIntegrationTest, GenerateRedundancyProperties) {
    auto red_props = AutopilotFormalProperties::generateRedundancyProperties();

    EXPECT_GE(red_props.size(), 9);

    // Verify channel failover property
    auto failover_prop = std::find_if(red_props.begin(), red_props.end(),
        [](const FormalSpecification& spec) {
            return spec.spec_id == "RED_FAILOVER_001";
        });
    ASSERT_NE(failover_prop, red_props.end());
    EXPECT_EQ("SR-FCC-05", failover_prop->requirement_id);

    // Verify watchdog timing
    auto watchdog_prop = std::find_if(red_props.begin(), red_props.end(),
        [](const FormalSpecification& spec) {
            return spec.spec_id == "RED_WATCHDOG_001";
        });
    ASSERT_NE(watchdog_prop, red_props.end());
    EXPECT_TRUE(watchdog_prop->timing.response_time_ms.has_value());
    EXPECT_EQ(50.0, watchdog_prop->timing.response_time_ms.value());
}

// Test sensor fusion property generation
TEST_F(FormalVerificationIntegrationTest, GenerateSensorFusionProperties) {
    auto sif_props = AutopilotFormalProperties::generateSensorFusionProperties();

    EXPECT_GE(sif_props.size(), 10);

    // Verify pipeline latency property
    auto latency_prop = std::find_if(sif_props.begin(), sif_props.end(),
        [](const FormalSpecification& spec) {
            return spec.spec_id == "SIF_LATENCY_001";
        });
    ASSERT_NE(latency_prop, sif_props.end());
    EXPECT_EQ(PropertyType::TIMING, latency_prop->property_type);
    EXPECT_TRUE(latency_prop->timing.deadline_ms.has_value());
    EXPECT_EQ(50.0, latency_prop->timing.deadline_ms.value());
}

// Test stall protection property generation
TEST_F(FormalVerificationIntegrationTest, GenerateStallProtectionProperties) {
    auto sp_props = AutopilotFormalProperties::generateStallProtectionProperties();

    EXPECT_GE(sp_props.size(), 13);

    // Verify stick pusher timing property
    auto pusher_timing = std::find_if(sp_props.begin(), sp_props.end(),
        [](const FormalSpecification& spec) {
            return spec.spec_id == "SP_PUSHER_TIMING_001";
        });
    ASSERT_NE(pusher_timing, sp_props.end());
    EXPECT_EQ(PropertyType::TIMING, pusher_timing->property_type);
    EXPECT_TRUE(pusher_timing->timing.response_time_ms.has_value());
    EXPECT_EQ(1000.0, pusher_timing->timing.response_time_ms.value());
    EXPECT_EQ("PR-SP-03", pusher_timing->requirement_id);

    // Verify no nuisance activations property
    auto no_nuisance = std::find_if(sp_props.begin(), sp_props.end(),
        [](const FormalSpecification& spec) {
            return spec.spec_id == "SP_NO_NUISANCE_001";
        });
    ASSERT_NE(no_nuisance, sp_props.end());
    EXPECT_EQ(PropertyType::INVARIANT, no_nuisance->property_type);
    EXPECT_EQ("PR-SP-05", no_nuisance->requirement_id);
}

// Test DO-178C property set generation for DAL A
TEST_F(FormalVerificationIntegrationTest, CreateDO178CPropertySetDALA) {
    auto dal_a_props = AutopilotFormalProperties::createDO178CPropertySet(
        DevelopmentAssuranceLevel::LEVEL_A);

    // Should include all property categories plus redundancy
    EXPECT_GE(dal_a_props.size(), 40);

    // All properties should be DAL A or higher (lower enum value means higher criticality)
    for (const auto& prop : dal_a_props) {
        EXPECT_LE(prop.dal_level, DevelopmentAssuranceLevel::LEVEL_A);
    }
}

// Test DO-178C property set generation for DAL C
TEST_F(FormalVerificationIntegrationTest, CreateDO178CPropertySetDALC) {
    auto dal_c_props = AutopilotFormalProperties::createDO178CPropertySet(
        DevelopmentAssuranceLevel::LEVEL_C);

    // Should exclude redundancy properties and DAL A/B only properties
    auto dal_a_props = AutopilotFormalProperties::createDO178CPropertySet(
        DevelopmentAssuranceLevel::LEVEL_A);
    EXPECT_LT(dal_c_props.size(), dal_a_props.size());

    // All properties should be DAL C or higher
    for (const auto& prop : dal_c_props) {
        EXPECT_LE(prop.dal_level, DevelopmentAssuranceLevel::LEVEL_C);
    }
}

// Test model extraction from code
TEST_F(FormalVerificationIntegrationTest, ExtractModelFromCode) {
    // Create a simple test source file
    std::string test_source = R"(
        enum class FlightState {
            IDLE,
            TAKEOFF,
            CRUISE,
            LANDING
        };

        void processState(FlightState& state) {
            switch (state) {
                case FlightState::IDLE: // STATE: IDLE
                    if (throttle_up) {
                        state = FlightState::TAKEOFF;
                    }
                    break;
                case FlightState::TAKEOFF: // STATE: TAKEOFF
                    if (altitude > 1000) {
                        state = FlightState::CRUISE;
                    }
                    break;
                case FlightState::CRUISE: // STATE: CRUISE
                    if (approach_mode) {
                        state = FlightState::LANDING;
                    }
                    break;
                case FlightState::LANDING: // STATE: LANDING
                    if (on_ground) {
                        state = FlightState::IDLE;
                    }
                    break;
            }
        }
    )";

    std::string source_file = test_output_dir_ / "test_state_machine.cpp";
    {
        std::ofstream file(source_file);
        file << test_source;
    }

    auto model = integration_->extractModelFromCode(source_file);

    EXPECT_EQ("test_state_machine", model.model_name);
    EXPECT_GE(model.state_machine.states.size(), 4);
}

// Test certification package generation
TEST_F(FormalVerificationIntegrationTest, GenerateCertificationPackage) {
    // Create test verification results
    std::vector<FormalVerificationResult> results;

    for (int i = 0; i < 5; ++i) {
        FormalVerificationResult result;
        result.spec_id = "SPEC_" + std::to_string(i);
        result.tool_used = FormalToolType::CBMC;
        result.property_holds = (i != 2); // One failure
        result.details.states_explored = 10000 * (i + 1);
        result.details.verification_time_sec = 5.0 + i;
        result.coverage.code_coverage_percent = 95.0 + i;
        result.certification_acceptable = result.property_holds;
        results.push_back(result);
    }

    auto package = integration_->generateCertificationPackage(results);

    EXPECT_EQ(5, package.verification_results.size());
    EXPECT_FALSE(package.all_properties_verified);
    EXPECT_DOUBLE_EQ(0.8, package.overall_confidence); // 4/5 verified
    EXPECT_FALSE(package.summary_report.empty());
    EXPECT_GE(package.verification_assumptions.size(), 1);
    EXPECT_GE(package.verification_limitations.size(), 1);
}

// Test batch verification configuration
TEST_F(FormalVerificationIntegrationTest, BatchVerificationConfig) {
    FormalVerificationIntegration::BatchVerificationConfig config;
    config.tools_to_use = {FormalToolType::CBMC, FormalToolType::SPARK_ADA};
    config.parallel_execution = true;
    config.timeout_per_property_sec = 3600;
    config.memory_limit_mb = 8192;
    config.generate_counter_examples = true;
    config.stop_on_first_violation = false;

    EXPECT_EQ(2, config.tools_to_use.size());
    EXPECT_TRUE(config.parallel_execution);
    EXPECT_EQ(3600, config.timeout_per_property_sec);
}

// Test property type coverage
TEST_F(FormalVerificationIntegrationTest, PropertyTypeCoverage) {
    auto all_props = AutopilotFormalProperties::createDO178CPropertySet(
        DevelopmentAssuranceLevel::LEVEL_A);

    std::map<PropertyType, int> type_counts;
    for (const auto& prop : all_props) {
        type_counts[prop.property_type]++;
    }

    // Verify we have all major property types represented
    EXPECT_GT(type_counts[PropertyType::SAFETY], 0);
    EXPECT_GT(type_counts[PropertyType::LIVENESS], 0);
    EXPECT_GT(type_counts[PropertyType::TIMING], 0);
    EXPECT_GT(type_counts[PropertyType::INVARIANT], 0);
}

// Test requirement traceability
TEST_F(FormalVerificationIntegrationTest, RequirementTraceability) {
    auto fcc_props = AutopilotFormalProperties::generateFCCProperties();

    for (const auto& prop : fcc_props) {
        // All properties should have a requirement ID
        EXPECT_FALSE(prop.requirement_id.empty())
            << "Property " << prop.spec_id << " missing requirement ID";
    }

    auto sp_props = AutopilotFormalProperties::generateStallProtectionProperties();

    for (const auto& prop : sp_props) {
        // All stall protection properties should trace to SP requirements
        EXPECT_TRUE(prop.requirement_id.find("SP") != std::string::npos ||
                   prop.requirement_id.find("FR-SP") != std::string::npos ||
                   prop.requirement_id.find("PR-SP") != std::string::npos ||
                   prop.requirement_id.find("SR-SP") != std::string::npos ||
                   prop.requirement_id.find("DR-SP") != std::string::npos)
            << "Property " << prop.spec_id << " has unexpected requirement ID: "
            << prop.requirement_id;
    }
}

// Test formal notation consistency
TEST_F(FormalVerificationIntegrationTest, FormalNotationConsistency) {
    auto all_props = AutopilotFormalProperties::createDO178CPropertySet(
        DevelopmentAssuranceLevel::LEVEL_A);

    for (const auto& prop : all_props) {
        // All properties should have a formal notation
        EXPECT_FALSE(prop.formal_notation.empty())
            << "Property " << prop.spec_id << " missing formal notation";

        // Timing properties should use TCTL
        if (prop.property_type == PropertyType::TIMING) {
            EXPECT_EQ("TCTL", prop.formal_notation)
                << "Timing property " << prop.spec_id << " should use TCTL notation";
        }
    }
}

// Test tool type enumeration
TEST_F(FormalVerificationIntegrationTest, ToolTypeEnumeration) {
    // Verify all expected tool types are available
    EXPECT_NE(static_cast<int>(FormalToolType::SPARK_ADA),
              static_cast<int>(FormalToolType::CBMC));
    EXPECT_NE(static_cast<int>(FormalToolType::SPIN),
              static_cast<int>(FormalToolType::UPPAAL));
    EXPECT_NE(static_cast<int>(FormalToolType::NUSMV),
              static_cast<int>(FormalToolType::TLA_PLUS));
    EXPECT_NE(static_cast<int>(FormalToolType::PRISM),
              static_cast<int>(FormalToolType::ASTRÉE));
    EXPECT_NE(static_cast<int>(FormalToolType::POLYSPACE),
              static_cast<int>(FormalToolType::FRAMAC));
}

// Test verification report generation
TEST_F(FormalVerificationIntegrationTest, GenerateVerificationReport) {
    std::vector<FormalVerificationResult> results;

    FormalVerificationResult result1;
    result1.spec_id = "TEST_001";
    result1.tool_used = FormalToolType::CBMC;
    result1.property_holds = true;
    result1.details.verification_time_sec = 10.5;
    result1.details.states_explored = 50000;
    result1.coverage.code_coverage_percent = 98.5;
    result1.certification_acceptable = true;
    results.push_back(result1);

    FormalVerificationResult result2;
    result2.spec_id = "TEST_002";
    result2.tool_used = FormalToolType::SPARK_ADA;
    result2.property_holds = false;
    result2.details.verification_time_sec = 25.3;
    result2.details.states_explored = 75000;
    result2.counter_example.found = true;
    result2.counter_example.execution_trace = {"state1", "state2", "state3"};
    result2.counter_example.violation_description = "Invariant violated";
    result2.certification_acceptable = false;
    results.push_back(result2);

    std::string report_path = test_output_dir_ / "verification_report.txt";
    integration_->generateVerificationReport(results, report_path);

    EXPECT_TRUE(fs::exists(report_path));

    std::ifstream report(report_path);
    std::string content((std::istreambuf_iterator<char>(report)),
                        std::istreambuf_iterator<char>());

    EXPECT_TRUE(content.find("TEST_001") != std::string::npos);
    EXPECT_TRUE(content.find("TEST_002") != std::string::npos);
    EXPECT_TRUE(content.find("VERIFIED") != std::string::npos);
    EXPECT_TRUE(content.find("VIOLATED") != std::string::npos);
}

// Test timing constraint validation
TEST_F(FormalVerificationIntegrationTest, TimingConstraintValidation) {
    auto fcc_props = AutopilotFormalProperties::generateFCCProperties();

    // Find the FCC timing property
    auto timing_prop = std::find_if(fcc_props.begin(), fcc_props.end(),
        [](const FormalSpecification& spec) {
            return spec.property_type == PropertyType::TIMING;
        });

    if (timing_prop != fcc_props.end()) {
        // Verify timing constraints are set
        EXPECT_TRUE(timing_prop->timing.deadline_ms.has_value() ||
                   timing_prop->timing.response_time_ms.has_value() ||
                   timing_prop->timing.period_ms.has_value());
    }
}
