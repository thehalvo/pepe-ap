#include <gtest/gtest.h>
#include "cockpit_display_status_interface.h"
#include "fep_display_status_builder.h"
#include "flight_envelope_protection.h"
#include "aircraft_configuration.h"

namespace ap {

class FEPDisplayStatusIntegrationTest : public ::testing::Test {
protected:
    void SetUp() override {
        display_interface_ = createCockpitDisplayStatusInterface();

        DisplayStatusConfig config;
        config.enable_fep_detailed_status = true;
        display_interface_->initialize(config);
    }

    void TearDown() override {
        if (display_interface_) {
            display_interface_->shutdown();
        }
    }

    std::unique_ptr<CockpitDisplayStatusInterface> display_interface_;
};

// Test that FEP detailed status structures are properly initialized
TEST_F(FEPDisplayStatusIntegrationTest, FEPDetailedStatusInitialization) {
    FEPDetailedDisplayStatus status;

    // Verify default initialization
    EXPECT_FALSE(status.data_valid);
    EXPECT_FALSE(status.any_limit_approaching);
    EXPECT_FALSE(status.any_limit_exceeded);
    EXPECT_FALSE(status.any_protection_active);
    EXPECT_TRUE(status.system_healthy);
}

// Test speed margins structure
TEST_F(FEPDisplayStatusIntegrationTest, SpeedMarginsEncoding) {
    FEPSpeedMargins margins;
    margins.overspeed_margin.margin_to_soft = 25.5;  // 25.5 knots to VMO
    margins.overspeed_margin.margin_percentage = 85.0;
    margins.overspeed_margin.approaching_limit = false;
    margins.min_speed_margin.margin_to_soft = 30.0;  // 30 knots above stall
    margins.min_speed_margin.margin_percentage = 90.0;
    margins.vmo_limit_kts = 350.0;
    margins.stall_speed_kts = 120.0;
    margins.data_valid = true;

    // Encode and verify
    auto word = display_interface_->encodeFEPSpeedMargins(margins);

    // Check that label is correct
    EXPECT_EQ(word.getLabel(), static_cast<uint8_t>(DisplayStatusLabel::FEP_SPEED_MARGINS));

    // Verify SSM indicates normal operation for valid data
    EXPECT_EQ(word.getSSM(), static_cast<uint8_t>(avionics::ARINC429SSM::NORMAL_OPERATION));
}

// Test AoA margins encoding
TEST_F(FEPDisplayStatusIntegrationTest, AoAMarginsEncoding) {
    FEPAoAMargins margins;
    margins.aoa_margin.current_value = 8.5;
    margins.aoa_margin.soft_limit = 12.0;  // Stick shaker
    margins.aoa_margin.hard_limit = 15.0;  // Stall
    margins.aoa_margin.margin_to_soft = 3.5;  // 3.5 degrees to stick shaker
    margins.stick_shaker_proximity = 0.25;  // 25% toward stick shaker
    margins.aoa_margin.approaching_limit = false;
    margins.data_valid = true;

    auto word = display_interface_->encodeFEPAoAMargins(margins);

    EXPECT_EQ(word.getLabel(), static_cast<uint8_t>(DisplayStatusLabel::FEP_AOA_MARGINS));
    EXPECT_EQ(word.getSSM(), static_cast<uint8_t>(avionics::ARINC429SSM::NORMAL_OPERATION));
}

// Test attitude margins encoding
TEST_F(FEPDisplayStatusIntegrationTest, AttitudeMarginsEncoding) {
    FEPAttitudeMargins margins;
    margins.bank_margin.margin_percentage = 75.0;  // 75% margin remaining
    margins.bank_margin.approaching_limit = false;
    margins.pitch_up_margin.margin_percentage = 80.0;
    margins.pitch_up_margin.approaching_limit = false;
    margins.current_bank_deg = 20.0;
    margins.current_pitch_deg = 5.0;
    margins.data_valid = true;

    auto word = display_interface_->encodeFEPAttitudeMargins(margins);

    EXPECT_EQ(word.getLabel(), static_cast<uint8_t>(DisplayStatusLabel::FEP_ATTITUDE_MARGINS));
}

// Test protection authority encoding
TEST_F(FEPDisplayStatusIntegrationTest, ProtectionAuthorityEncoding) {
    FEPProtectionAuthority authority;
    authority.fep_authority_percentage = 35.0;  // 35% FEP control
    authority.pilot_authority_percentage = 65.0;  // 65% pilot control
    authority.pitch_intervention_level = InterventionLevel::SOFT_LIMIT;
    authority.roll_intervention_level = InterventionLevel::ADVISORY;
    authority.overall_intervention_level = InterventionLevel::SOFT_LIMIT;
    authority.pilot_override_available = true;
    authority.data_valid = true;

    auto word = display_interface_->encodeFEPProtectionAuthority(authority);

    EXPECT_EQ(word.getLabel(), static_cast<uint8_t>(DisplayStatusLabel::FEP_PROTECTION_AUTHORITY));

    // Decode and verify authority percentage encoding
    uint32_t data = word.getData();
    uint8_t auth_encoded = data & 0xFF;
    double decoded_auth = auth_encoded / 2.55;
    EXPECT_NEAR(decoded_auth, 35.0, 1.0);  // Within 1% accuracy

    // Verify intervention levels
    uint8_t pitch_level = (data >> 8) & 0x07;
    EXPECT_EQ(pitch_level, static_cast<uint8_t>(InterventionLevel::SOFT_LIMIT));

    // Verify pilot override flag
    bool override_available = (data >> 17) & 0x01;
    EXPECT_TRUE(override_available);
}

// Test warning intensity encoding
TEST_F(FEPDisplayStatusIntegrationTest, WarningIntensityEncoding) {
    FEPWarningIntensity intensity;
    intensity.overall_intensity = 0.65;  // 65% intensity
    intensity.overspeed_intensity = 0.4;
    intensity.stall_intensity = 0.65;
    intensity.recommended_display_color = 1;  // Amber
    intensity.aural_warning_active = true;
    intensity.visual_caution_active = true;
    intensity.data_valid = true;

    auto word = display_interface_->encodeFEPWarningIntensity(intensity);

    EXPECT_EQ(word.getLabel(), static_cast<uint8_t>(DisplayStatusLabel::FEP_WARNING_INTENSITY));

    // Decode and verify intensity encoding
    uint32_t data = word.getData();
    uint8_t overall_encoded = data & 0xFF;
    double decoded_intensity = overall_encoded / 255.0;
    EXPECT_NEAR(decoded_intensity, 0.65, 0.01);

    // Verify color encoding
    uint8_t color = (data >> 16) & 0x03;
    EXPECT_EQ(color, 1);  // Amber

    // Verify aural warning flag
    bool aural_active = (data >> 18) & 0x01;
    EXPECT_TRUE(aural_active);
}

// Test degradation status encoding
TEST_F(FEPDisplayStatusIntegrationTest, DegradationStatusEncoding) {
    FEPDegradationStatus status;
    status.severity = DegradedModeSeverity::MODERATE;
    status.is_degraded = true;
    status.protection_available = true;
    status.airspeed_protection_degraded = true;
    status.using_backup_airspeed = true;
    status.active_airspeed_sensors = 2;
    status.crew_alert_required = true;
    status.data_valid = true;

    auto word = display_interface_->encodeFEPDegradedStatus(status);

    EXPECT_EQ(word.getLabel(), static_cast<uint8_t>(DisplayStatusLabel::FEP_DEGRADED_STATUS));

    // Verify SSM indicates functional test for degraded but operational
    EXPECT_EQ(word.getSSM(), static_cast<uint8_t>(avionics::ARINC429SSM::FUNCTIONAL_TEST));

    // Decode and verify severity
    uint32_t data = word.getData();
    uint8_t severity = data & 0x07;
    EXPECT_EQ(severity, static_cast<uint8_t>(DegradedModeSeverity::MODERATE));

    // Verify flags
    EXPECT_TRUE((data >> 3) & 0x01);   // is_degraded
    EXPECT_TRUE((data >> 4) & 0x01);   // protection_available
    EXPECT_TRUE((data >> 5) & 0x01);   // airspeed degraded
    EXPECT_TRUE((data >> 10) & 0x01);  // using backup airspeed
    EXPECT_TRUE((data >> 13) & 0x01);  // crew alert required

    // Verify sensor count
    uint8_t airspeed_sensors = (data >> 14) & 0x0F;
    EXPECT_EQ(airspeed_sensors, 2);
}

// Test load factor margins encoding
TEST_F(FEPDisplayStatusIntegrationTest, LoadFactorMarginsEncoding) {
    FEPLoadFactorMargins margins;
    margins.current_load_factor = 1.8;
    margins.positive_g_margin.margin_to_soft = 0.7;  // 0.7 G to buffet
    margins.positive_g_margin.approaching_limit = false;
    margins.max_positive_g = 2.5;
    margins.data_valid = true;

    auto word = display_interface_->encodeFEPLoadFactorMargins(margins);

    EXPECT_EQ(word.getLabel(), static_cast<uint8_t>(DisplayStatusLabel::FEP_LOAD_FACTOR_MARGIN));

    // Decode and verify load factor (with +5G offset)
    uint32_t data = word.getData();
    uint8_t load_encoded = (data >> 10) & 0xFF;
    double decoded_load = (load_encoded / 10.0) - 5.0;
    EXPECT_NEAR(decoded_load, 1.8, 0.1);
}

// Test FEP status compliance checking
TEST_F(FEPDisplayStatusIntegrationTest, FEPStatusCompliance) {
    // Before any transmissions, should be compliant
    EXPECT_TRUE(display_interface_->isFEPStatusCompliant());

    // Verify FEP detailed status is enabled
    EXPECT_TRUE(display_interface_->isFEPDetailedStatusEnabled());
}

// Test FEP detailed status update
TEST_F(FEPDisplayStatusIntegrationTest, FEPDetailedStatusUpdate) {
    FEPDetailedDisplayStatus fep_status;
    fep_status.speed_margins.overspeed_margin.margin_to_soft = 30.0;
    fep_status.speed_margins.data_valid = true;
    fep_status.aoa_margins.stick_shaker_proximity = 0.2;
    fep_status.aoa_margins.data_valid = true;
    fep_status.protection_authority.fep_authority_percentage = 0.0;
    fep_status.protection_authority.data_valid = true;
    fep_status.warning_intensity.overall_intensity = 0.0;
    fep_status.warning_intensity.data_valid = true;
    fep_status.degradation_status.is_degraded = false;
    fep_status.degradation_status.data_valid = true;
    fep_status.any_protection_active = false;
    fep_status.system_healthy = true;
    fep_status.data_valid = true;

    auto result = display_interface_->updateFEPDetailedStatus(fep_status);
    EXPECT_EQ(result, StatusCode::SUCCESS);

    // Verify the status was stored
    auto retrieved = display_interface_->getFEPDetailedStatus();
    EXPECT_TRUE(retrieved.data_valid);
    EXPECT_NEAR(retrieved.speed_margins.overspeed_margin.margin_to_soft, 30.0, 0.01);
}

TEST_F(FEPDisplayStatusIntegrationTest, FEPBuilderOutputIsPublishedToDisplayInterface) {
    AircraftConfiguration config;
    auto fep = createFEP(config);
    ASSERT_NE(fep, nullptr);
    ASSERT_EQ(fep->initialize(), StatusCode::OK);

    AircraftState state;
    state.airspeed = 250.0;
    state.altitude = 10000.0;
    state.angle_of_attack = 3.0;
    state.attitude.pitch = 2.0;
    state.attitude.roll = 0.0;
    state.nz = 1.0;
    ASSERT_EQ(fep->update(state), StatusCode::OK);

    FEPDisplayStatusBuilder builder(fep.get());
    const FEPDetailedDisplayStatus status = builder.build(state);
    ASSERT_TRUE(status.data_valid);
    ASSERT_TRUE(status.speed_margins.data_valid);
    ASSERT_TRUE(status.warning_intensity.data_valid);

    ASSERT_EQ(display_interface_->updateFEPDetailedStatus(status), StatusCode::SUCCESS);
    const FEPDetailedDisplayStatus published = display_interface_->getFEPDetailedStatus();
    EXPECT_EQ(published.sequence_number, status.sequence_number);
    EXPECT_EQ(published.any_limit_approaching, status.any_limit_approaching);
    EXPECT_NEAR(published.speed_margins.vmo_limit_kts,
                status.speed_margins.vmo_limit_kts, 0.01);
}

// Test compliance report generation
TEST_F(FEPDisplayStatusIntegrationTest, ComplianceReportGeneration) {
    std::string report = display_interface_->generateFEPStatusComplianceReport();

    // Verify report contains expected sections
    EXPECT_TRUE(report.find("IR-FEP-03") != std::string::npos);
    EXPECT_TRUE(report.find("Speed Margins") != std::string::npos);
    EXPECT_TRUE(report.find("Protection Authority") != std::string::npos);
    EXPECT_TRUE(report.find("Degraded Status") != std::string::npos);
}

// Test invalid data SSM encoding
TEST_F(FEPDisplayStatusIntegrationTest, InvalidDataSSMEncoding) {
    FEPSpeedMargins margins;
    margins.data_valid = false;  // Invalid data

    auto word = display_interface_->encodeFEPSpeedMargins(margins);

    // SSM should indicate no computed data
    EXPECT_EQ(word.getSSM(), static_cast<uint8_t>(avionics::ARINC429SSM::NO_COMPUTED_DATA));
}

// Test protection unavailable SSM encoding
TEST_F(FEPDisplayStatusIntegrationTest, ProtectionUnavailableSSMEncoding) {
    FEPDegradationStatus status;
    status.severity = DegradedModeSeverity::CRITICAL;
    status.is_degraded = true;
    status.protection_available = false;  // Protection not available
    status.data_valid = true;

    auto word = display_interface_->encodeFEPDegradedStatus(status);

    // SSM should indicate failure warning when protection unavailable
    EXPECT_EQ(word.getSSM(), static_cast<uint8_t>(avionics::ARINC429SSM::FAILURE_WARNING));
}

// Test margin percentage calculation edge cases
TEST_F(FEPDisplayStatusIntegrationTest, MarginPercentageEdgeCases) {
    FEPAttitudeMargins margins;

    // Test 0% margin (at hard limit)
    margins.bank_margin.margin_percentage = 0.0;
    margins.bank_margin.at_limit = true;
    margins.pitch_up_margin.margin_percentage = 100.0;
    margins.data_valid = true;

    auto word = display_interface_->encodeFEPAttitudeMargins(margins);
    uint32_t data = word.getData();

    uint8_t bank_pct = data & 0xFF;
    EXPECT_EQ(bank_pct, 0);

    uint8_t pitch_pct = (data >> 8) & 0xFF;
    EXPECT_EQ(pitch_pct, 100);
}

// Test full override intervention level encoding
TEST_F(FEPDisplayStatusIntegrationTest, FullOverrideEncodingTest) {
    FEPProtectionAuthority authority;
    authority.fep_authority_percentage = 100.0;
    authority.pilot_authority_percentage = 0.0;
    authority.overall_intervention_level = InterventionLevel::FULL_OVERRIDE;
    authority.pilot_override_available = false;
    authority.data_valid = true;

    auto word = display_interface_->encodeFEPProtectionAuthority(authority);

    uint32_t data = word.getData();

    // Verify full authority
    uint8_t auth_encoded = data & 0xFF;
    EXPECT_EQ(auth_encoded, 255);

    // Verify full override level
    uint8_t overall_level = (data >> 14) & 0x07;
    EXPECT_EQ(overall_level, static_cast<uint8_t>(InterventionLevel::FULL_OVERRIDE));

    // Verify pilot override not available
    bool override_available = (data >> 17) & 0x01;
    EXPECT_FALSE(override_available);
}

// Test integration with DisplayStatusData
TEST_F(FEPDisplayStatusIntegrationTest, DisplayStatusDataIntegration) {
    DisplayStatusData status_data;
    status_data.envelope_protection_active = true;
    status_data.stall_warning_active = false;
    status_data.overspeed_warning_active = false;
    status_data.data_valid = true;

    // Set FEP detailed status
    status_data.fep_detailed_status.protection_authority.fep_authority_percentage = 25.0;
    status_data.fep_detailed_status.warning_intensity.overall_intensity = 0.3;
    status_data.fep_detailed_status.any_protection_active = true;
    status_data.fep_detailed_status.data_valid = true;

    auto result = display_interface_->updateStatusData(status_data);
    EXPECT_EQ(result, StatusCode::SUCCESS);

    auto retrieved = display_interface_->getCurrentStatus();
    EXPECT_TRUE(retrieved.envelope_protection_active);
    EXPECT_TRUE(retrieved.fep_detailed_status.any_protection_active);
    EXPECT_NEAR(retrieved.fep_detailed_status.protection_authority.fep_authority_percentage,
                25.0, 0.01);
}

} // namespace ap
