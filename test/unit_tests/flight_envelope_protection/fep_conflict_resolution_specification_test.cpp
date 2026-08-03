/**
 * @file fep_conflict_resolution_specification_test.cpp
 * @brief Unit tests for FEP conflict resolution specification per DO-178C DAL A
 *
 * DO-178C Verification Requirements:
 * - [VR-FEP-01]: Tests approach edges of flight envelope with multiple conditions
 * - [VR-FEP-02]: Tests verify FEP intervenes consistently before limits breached
 * - [VR-FEP-05]: Tests verify protective actions do not cause unintended excursions
 * - [VR-FEP-07]: All protective paths tested including multi-protection coordination
 *
 * Functional Requirements Verified:
 * - [FR-FEP-05]: System intervenes when aircraft approaches safe operating limits
 * - [FR-FEP-06]: System overrides control inputs detecting stall/overspeed/overbank
 * - [FR-FEP-09]: Graduated protection response proportional to proximity
 *
 * Safety Requirements Verified:
 * - [SR-FEP-05]: No false protection activations causing loss of control
 *
 * Design Requirements Verified:
 * - [DR-FEP-02]: Hysteresis in protection activation/deactivation
 */

#include <gtest/gtest.h>
#include "fep_conflict_resolution_specification.h"
#include <cmath>

namespace ap {
namespace test {

class ConflictResolutionSpecificationTest : public ::testing::Test {
protected:
    void SetUp() override {
        spec_ = std::make_unique<ConflictResolutionSpecification>(CertificationLevel::DAL_A);
        spec_->initializeDefaultSpecifications();
    }

    std::unique_ptr<ConflictResolutionSpecification> spec_;
};

/**
 * @test Verify coffin corner adjustment specification
 * @requirement [FR-FEP-05] Multi-protection intervention
 * @requirement [FR-FEP-06] Override for stall plus overspeed
 */
TEST_F(ConflictResolutionSpecificationTest, CoffinCornerAdjustmentSpecification) {
    auto coffin_spec = ConflictResolutionSpecification::getCoffinCornerSpecification();

    EXPECT_EQ(coffin_spec.conflict_type, ConflictType::COFFIN_CORNER);
    EXPECT_EQ(coffin_spec.severity, ConflictSeverityLevel::HIGH);

    EXPECT_DOUBLE_EQ(coffin_spec.base_adjustment_deg,
                     CriticalConflictResolutionConstants::COFFIN_CORNER_BASE_ADJUSTMENT_DEG);

    EXPECT_DOUBLE_EQ(coffin_spec.min_adjustment_deg,
                     CriticalConflictResolutionConstants::COFFIN_CORNER_MIN_ADJUSTMENT_DEG);
    EXPECT_DOUBLE_EQ(coffin_spec.max_adjustment_deg,
                     CriticalConflictResolutionConstants::COFFIN_CORNER_MAX_ADJUSTMENT_DEG);

    EXPECT_TRUE(coffin_spec.isValid());
}

/**
 * @test Verify adjustment computation follows mathematical specification
 * @requirement [FR-FEP-09] Graduated protection response
 */
TEST_F(ConflictResolutionSpecificationTest, AdjustmentComputationMath) {
    auto coffin_spec = ConflictResolutionSpecification::getCoffinCornerSpecification();

    double adjustment_low = coffin_spec.computeAdjustment(0.0, 5.0);
    double adjustment_mid = coffin_spec.computeAdjustment(0.5, 2.0);
    double adjustment_high = coffin_spec.computeAdjustment(1.0, 0.0);

    EXPECT_LE(adjustment_high, adjustment_mid);
    EXPECT_LE(adjustment_mid, adjustment_low);

    EXPECT_GE(adjustment_low, coffin_spec.min_adjustment_deg);
    EXPECT_LE(adjustment_low, coffin_spec.max_adjustment_deg);

    EXPECT_GE(adjustment_high, coffin_spec.min_adjustment_deg);
    EXPECT_LE(adjustment_high, coffin_spec.max_adjustment_deg);
}

/**
 * @test Verify severity level adjustments are properly scaled
 * @requirement [FR-FEP-09] Graduated protection response proportional to proximity
 */
TEST_F(ConflictResolutionSpecificationTest, SeverityLevelScaling) {
    double activation = 0.7;
    double margin = 0.5;

    double adj_critical = spec_->computeAdjustment(
        ConflictType::COFFIN_CORNER, ConflictSeverityLevel::CRITICAL, activation, margin);
    double adj_high = spec_->computeAdjustment(
        ConflictType::AUTHORITY_COMPETITION, ConflictSeverityLevel::HIGH, activation, margin);
    double adj_medium = spec_->computeAdjustment(
        ConflictType::AUTHORITY_COMPETITION, ConflictSeverityLevel::MEDIUM, activation, margin);
    double adj_low = spec_->computeAdjustment(
        ConflictType::AUTHORITY_COMPETITION, ConflictSeverityLevel::LOW, activation, margin);

    EXPECT_LE(adj_high, adj_medium);
    EXPECT_LE(adj_medium, adj_low);

    EXPECT_LE(adj_critical, -5.0);
}

/**
 * @test Verify authority blending configuration
 * @requirement [FR-FEP-06] Override or limit autopilot control inputs
 */
TEST_F(ConflictResolutionSpecificationTest, AuthorityBlendingConfiguration) {
    auto config = ConflictResolutionSpecification::getDefaultBlendingConfiguration();

    EXPECT_EQ(config.method, AuthorityBlendingMethod::MOST_RESTRICTIVE);
    EXPECT_EQ(config.combination_model, AuthorityCombinationModel::MIN_MAX_ENVELOPE);

    EXPECT_DOUBLE_EQ(config.blending_rate_limit_deg_per_sec,
                     CriticalConflictResolutionConstants::BLENDING_RATE_LIMIT_DEG_PER_SEC);
    EXPECT_DOUBLE_EQ(config.activation_threshold,
                     CriticalConflictResolutionConstants::ACTIVATION_THRESHOLD);
    EXPECT_DOUBLE_EQ(config.dominance_threshold,
                     CriticalConflictResolutionConstants::DOMINANCE_THRESHOLD);

    EXPECT_TRUE(config.protection_weights.count("LOAD_FACTOR") > 0);
    EXPECT_TRUE(config.protection_weights.count("STALL") > 0);
    EXPECT_TRUE(config.protection_weights.count("OVERSPEED") > 0);
}

/**
 * @test Verify protection weight computation
 * @requirement [FR-FEP-09] Graduated protection response
 */
TEST_F(ConflictResolutionSpecificationTest, ProtectionWeightComputation) {
    ProtectionAuthorityWeight weight;
    weight.protection_id = "TEST";
    weight.base_weight = 1.0;
    weight.activation_scaling_exponent = 1.5;
    weight.priority_boost_factor = 1.0;
    weight.margin_sensitivity = 0.5;

    double weight_low_activation = weight.computeEffectiveWeight(0.3, 2.0);
    double weight_high_activation = weight.computeEffectiveWeight(0.9, 2.0);

    EXPECT_LT(weight_low_activation, weight_high_activation);

    double weight_large_margin = weight.computeEffectiveWeight(0.7, 5.0);
    double weight_small_margin = weight.computeEffectiveWeight(0.7, 0.5);

    EXPECT_LT(weight_large_margin, weight_small_margin);
}

/**
 * @test Verify blended limit computation with most restrictive method
 * @requirement [FR-FEP-05] Intervene when approaching safe operating limits
 */
TEST_F(ConflictResolutionSpecificationTest, BlendedLimitMostRestrictive) {
    std::map<std::string, double> protection_limits = {
        {"STALL", 30.0},
        {"OVERSPEED", 25.0},
        {"LOAD_FACTOR", 35.0}
    };

    std::map<std::string, double> activation_levels = {
        {"STALL", 0.7},
        {"OVERSPEED", 0.5},
        {"LOAD_FACTOR", 0.3}
    };

    std::map<std::string, int> priorities = {
        {"STALL", 2},
        {"OVERSPEED", 3},
        {"LOAD_FACTOR", 1}
    };

    double blended = spec_->computeBlendedLimit(protection_limits, activation_levels, priorities);

    EXPECT_LE(blended, 30.0);
    EXPECT_LE(blended, 25.0);
}

/**
 * @test Verify conflict classification
 * @requirement [FR-FEP-06] Detecting impending stall, overspeed, overbank
 */
TEST_F(ConflictResolutionSpecificationTest, ConflictClassification) {
    std::map<std::string, double> stall_overspeed = {
        {"STALL", 0.8},
        {"OVERSPEED", 0.7}
    };

    ConflictType coffin = spec_->classifyConflict({"STALL", "OVERSPEED"}, stall_overspeed);
    EXPECT_EQ(coffin, ConflictType::COFFIN_CORNER);

    std::map<std::string, double> g_stall = {
        {"LOAD_FACTOR", 0.6},
        {"STALL", 0.5}
    };

    ConflictType high_g_stall = spec_->classifyConflict({"LOAD_FACTOR", "STALL"}, g_stall);
    EXPECT_EQ(high_g_stall, ConflictType::HIGH_G_STALL);

    std::map<std::string, double> triple = {
        {"STALL", 0.5},
        {"OVERSPEED", 0.4},
        {"LOAD_FACTOR", 0.6}
    };

    ConflictType triple_type = spec_->classifyConflict(
        {"STALL", "OVERSPEED", "LOAD_FACTOR"}, triple);
    EXPECT_EQ(triple_type, ConflictType::TRIPLE_PROTECTION);
}

/**
 * @test Verify severity determination
 * @requirement [FR-FEP-09] Graduated protection response
 */
TEST_F(ConflictResolutionSpecificationTest, SeverityDetermination) {
    std::map<std::string, double> high_activation = {
        {"STALL", 0.95},
        {"OVERSPEED", 0.9}
    };

    ConflictSeverityLevel critical = spec_->determineSeverity(
        ConflictType::COFFIN_CORNER, high_activation);
    EXPECT_EQ(critical, ConflictSeverityLevel::CRITICAL);

    std::map<std::string, double> medium_activation = {
        {"STALL", 0.5},
        {"OVERSPEED", 0.4}
    };

    ConflictSeverityLevel high = spec_->determineSeverity(
        ConflictType::COFFIN_CORNER, medium_activation);
    EXPECT_EQ(high, ConflictSeverityLevel::HIGH);

    std::map<std::string, double> low_activation = {
        {"BANK_ANGLE", 0.4}
    };

    ConflictSeverityLevel low = spec_->determineSeverity(
        ConflictType::AUTHORITY_COMPETITION, low_activation);
    EXPECT_EQ(low, ConflictSeverityLevel::LOW);
}

/**
 * @test Verify conflict resolution produces valid results
 * @requirement [VR-FEP-05] Protective actions do not cause unintended excursions
 */
TEST_F(ConflictResolutionSpecificationTest, ConflictResolutionValidity) {
    std::map<std::string, double> activation_levels = {
        {"STALL", 0.8},
        {"OVERSPEED", 0.6}
    };

    std::map<std::string, double> protection_limits = {
        {"STALL", 30.0},
        {"OVERSPEED", 25.0}
    };

    std::map<std::string, int> priorities = {
        {"STALL", 2},
        {"OVERSPEED", 3}
    };

    auto result = spec_->resolveConflict(
        ConflictType::COFFIN_CORNER, activation_levels, protection_limits, priorities);

    EXPECT_EQ(result.conflict_type, ConflictType::COFFIN_CORNER);
    EXPECT_LE(result.applied_adjustment_deg, 0.0);
    EXPECT_GE(result.applied_adjustment_deg, -20.0);
    EXPECT_TRUE(result.certification_compliant);
}

/**
 * @test Verify statistics tracking
 * @requirement [DR-FEP-03] Log all protection activations
 */
TEST_F(ConflictResolutionSpecificationTest, StatisticsTracking) {
    std::map<std::string, double> activation_levels = {{"STALL", 0.7}};
    std::map<std::string, double> protection_limits = {{"STALL", 30.0}};
    std::map<std::string, int> priorities = {{"STALL", 2}};

    spec_->resolveConflict(ConflictType::COFFIN_CORNER,
                          activation_levels, protection_limits, priorities);
    spec_->resolveConflict(ConflictType::HIGH_G_STALL,
                          activation_levels, protection_limits, priorities);
    spec_->resolveConflict(ConflictType::AUTHORITY_COMPETITION,
                          activation_levels, protection_limits, priorities);

    auto stats = spec_->getStatistics();

    EXPECT_EQ(stats.total_conflicts_resolved, 3);
    EXPECT_TRUE(stats.conflicts_by_type.count(ConflictType::COFFIN_CORNER) > 0);
    EXPECT_TRUE(stats.conflicts_by_type.count(ConflictType::HIGH_G_STALL) > 0);
}

/**
 * @test Verify certification report generation
 * @requirement [CR-DEL-03] System Safety Assessment artifacts
 */
TEST_F(ConflictResolutionSpecificationTest, CertificationReportGeneration) {
    std::string report = spec_->generateCertificationReport();

    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("Conflict Resolution"), std::string::npos);
    EXPECT_NE(report.find("Authority Blending"), std::string::npos);
    EXPECT_NE(report.find("Mathematical Specification"), std::string::npos);
    EXPECT_NE(report.find("FR-FEP"), std::string::npos);
}

/**
 * @test Verify adjustment bounds are respected
 * @requirement [SR-FEP-05] No false protection activations
 */
TEST_F(ConflictResolutionSpecificationTest, AdjustmentBoundsRespected) {
    for (double activation = 0.0; activation <= 1.0; activation += 0.1) {
        for (double margin = 0.0; margin <= 10.0; margin += 1.0) {
            double adj = spec_->computeAdjustment(
                ConflictType::COFFIN_CORNER, ConflictSeverityLevel::HIGH,
                activation, margin);

            EXPECT_GE(adj, CriticalConflictResolutionConstants::HIGH_SEVERITY_MIN_ADJUSTMENT_DEG);
            EXPECT_LE(adj, 0.0);
        }
    }
}

/**
 * @test Verify specification registration
 * @requirement [DR-FEP-01] Envelope limits as configurable parameters
 */
TEST_F(ConflictResolutionSpecificationTest, SpecificationRegistration) {
    BankAngleAdjustmentSpecification custom_spec;
    custom_spec.requirement_id = "CUSTOM-001";
    custom_spec.conflict_type = ConflictType::HYSTERESIS_OVERLAP;
    custom_spec.severity = ConflictSeverityLevel::MEDIUM;
    custom_spec.base_adjustment_deg = -3.0;
    custom_spec.severity_factor_deg = -0.5;
    custom_spec.activation_factor_deg = -1.0;
    custom_spec.margin_recovery_deg = 0.3;
    custom_spec.min_adjustment_deg = -8.0;
    custom_spec.max_adjustment_deg = -1.0;
    custom_spec.rationale = "Custom hysteresis overlap handling";

    auto status = spec_->registerAdjustmentSpecification(custom_spec);
    EXPECT_EQ(status, StatusCode::OK);

    auto retrieved = spec_->getAdjustmentSpecification(
        ConflictType::HYSTERESIS_OVERLAP, ConflictSeverityLevel::MEDIUM);
    EXPECT_TRUE(retrieved.has_value());
    EXPECT_EQ(retrieved->requirement_id, "CUSTOM-001");
}

/**
 * @test Verify invalid specification rejection
 * @requirement [VR-FEP-02] FEP intervenes consistently
 */
TEST_F(ConflictResolutionSpecificationTest, InvalidSpecificationRejection) {
    BankAngleAdjustmentSpecification invalid_spec;
    invalid_spec.requirement_id = "INVALID-001";
    invalid_spec.conflict_type = ConflictType::NONE;
    invalid_spec.severity = ConflictSeverityLevel::LOW;
    invalid_spec.base_adjustment_deg = -5.0;
    invalid_spec.min_adjustment_deg = 0.0;
    invalid_spec.max_adjustment_deg = -10.0;

    auto status = spec_->registerAdjustmentSpecification(invalid_spec);
    EXPECT_EQ(status, StatusCode::INVALID_ARGUMENT);
}

/**
 * @test Verify blending configuration update
 * @requirement [DR-FEP-01] Configurable parameters
 */
TEST_F(ConflictResolutionSpecificationTest, BlendingConfigurationUpdate) {
    AuthorityBlendingConfiguration new_config;
    new_config.method = AuthorityBlendingMethod::WEIGHTED_AVERAGE;
    new_config.combination_model = AuthorityCombinationModel::LINEAR_SUPERPOSITION;
    new_config.blending_rate_limit_deg_per_sec = 3.0;
    new_config.activation_threshold = 0.2;
    new_config.dominance_threshold = 0.9;
    new_config.priority_exponent = 0.7;
    new_config.margin_influence_factor = 0.3;

    auto status = spec_->configureAuthorityBlending(new_config);
    EXPECT_EQ(status, StatusCode::OK);

    auto retrieved = spec_->getAuthorityBlendingConfiguration();
    EXPECT_EQ(retrieved.method, AuthorityBlendingMethod::WEIGHTED_AVERAGE);
    EXPECT_DOUBLE_EQ(retrieved.activation_threshold, 0.2);
}

/**
 * @test Verify certification criteria check
 * @requirement [CR-SW-01] MC/DC coverage for DAL A
 */
TEST_F(ConflictResolutionSpecificationTest, CertificationCriteriaCheck) {
    EXPECT_TRUE(spec_->meetsCertificationCriteria());

    std::map<std::string, double> activation_levels = {{"STALL", 0.9}};
    std::map<std::string, double> protection_limits = {{"STALL", 30.0}};
    std::map<std::string, int> priorities = {{"STALL", 2}};

    for (int i = 0; i < 10; i++) {
        spec_->resolveConflict(ConflictType::COFFIN_CORNER,
                              activation_levels, protection_limits, priorities);
    }

    EXPECT_TRUE(spec_->meetsCertificationCriteria());
}

/**
 * @test Verify string conversion utilities
 */
TEST_F(ConflictResolutionSpecificationTest, StringConversions) {
    EXPECT_EQ(ConflictResolutionSpecification::conflictTypeToString(ConflictType::COFFIN_CORNER),
              "COFFIN_CORNER");
    EXPECT_EQ(ConflictResolutionSpecification::conflictTypeToString(ConflictType::HIGH_G_STALL),
              "HIGH_G_STALL");
    EXPECT_EQ(ConflictResolutionSpecification::conflictTypeToString(ConflictType::TRIPLE_PROTECTION),
              "TRIPLE_PROTECTION");

    EXPECT_EQ(ConflictResolutionSpecification::severityToString(ConflictSeverityLevel::CRITICAL),
              "CRITICAL");
    EXPECT_EQ(ConflictResolutionSpecification::severityToString(ConflictSeverityLevel::HIGH),
              "HIGH");
    EXPECT_EQ(ConflictResolutionSpecification::severityToString(ConflictSeverityLevel::MEDIUM),
              "MEDIUM");
}

/**
 * @test Verify MC/DC path coverage for conflict type classification
 * @requirement [CR-SW-01] MC/DC coverage for DAL A
 */
TEST_F(ConflictResolutionSpecificationTest, MCDCConflictClassification) {
    std::vector<std::string> stall_only = {"STALL"};
    std::map<std::string, double> single_active = {{"STALL", 0.5}};
    auto none = spec_->classifyConflict(stall_only, single_active);
    EXPECT_NE(none, ConflictType::COFFIN_CORNER);

    std::vector<std::string> stall_overspeed = {"STALL", "OVERSPEED"};
    std::map<std::string, double> both_active = {{"STALL", 0.5}, {"OVERSPEED", 0.5}};
    auto coffin = spec_->classifyConflict(stall_overspeed, both_active);
    EXPECT_EQ(coffin, ConflictType::COFFIN_CORNER);

    std::map<std::string, double> stall_low = {{"STALL", 0.05}, {"OVERSPEED", 0.5}};
    auto not_coffin = spec_->classifyConflict(stall_overspeed, stall_low);
    EXPECT_NE(not_coffin, ConflictType::COFFIN_CORNER);

    std::map<std::string, double> overspeed_low = {{"STALL", 0.5}, {"OVERSPEED", 0.05}};
    auto also_not_coffin = spec_->classifyConflict(stall_overspeed, overspeed_low);
    EXPECT_NE(also_not_coffin, ConflictType::COFFIN_CORNER);
}

/**
 * @test Verify statistics reset functionality
 */
TEST_F(ConflictResolutionSpecificationTest, StatisticsReset) {
    std::map<std::string, double> activation_levels = {{"STALL", 0.7}};
    std::map<std::string, double> protection_limits = {{"STALL", 30.0}};
    std::map<std::string, int> priorities = {{"STALL", 2}};

    spec_->resolveConflict(ConflictType::COFFIN_CORNER,
                          activation_levels, protection_limits, priorities);

    auto stats_before = spec_->getStatistics();
    EXPECT_GT(stats_before.total_conflicts_resolved, 0);

    spec_->resetStatistics();

    auto stats_after = spec_->getStatistics();
    EXPECT_EQ(stats_after.total_conflicts_resolved, 0);
}

} // namespace test
} // namespace ap
