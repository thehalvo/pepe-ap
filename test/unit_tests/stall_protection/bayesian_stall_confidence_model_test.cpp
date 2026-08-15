#include <gtest/gtest.h>
#include "bayesian_stall_confidence_model.h"
#include "stall_protection.h"
#include "test_helpers.h"
#include <cmath>
#include <thread>
#include <chrono>

namespace ap {
namespace test {

class BayesianStallConfidenceModelTest : public ::testing::Test {
protected:
    void SetUp() override {
        config_ = createTestAircraftConfig();
        hyperparams_ = BayesianModelHyperparams();
        hyperparams_.num_particles = 100;
        hyperparams_.monte_carlo_samples = 200;
        hyperparams_.prediction_horizon_sec = 5.0;
        hyperparams_.random_seed = 0x5EED1234u;
    }

    void TearDown() override {
        model_.reset();
    }

    AircraftConfiguration config_;
    BayesianModelHyperparams hyperparams_;
    std::unique_ptr<BayesianStallConfidenceModel> model_;

    AircraftState createNormalFlightState() {
        AircraftState state;
        state.angle_of_attack = 5.0;
        state.airspeed = 250.0;
        state.altitude = 10000.0;
        state.pitch_rate = 0.0;
        state.attitude.pitch = 3.0;
        state.attitude.roll = 0.0;
        state.flap_position = 0.0;
        state.gear_extended = false;
        state.weight_kg = 50000.0;
        state.center_of_gravity_pct = 25.0;
        state.load_factor_g = 1.0;
        state.thrust_setting_pct = 70.0;
        return state;
    }

    AircraftState createApproachingStallState() {
        AircraftState state = createNormalFlightState();
        state.angle_of_attack = 12.0;
        state.airspeed = 140.0;
        state.pitch_rate = 2.0;
        return state;
    }

    AircraftState createNearStallState() {
        AircraftState state = createNormalFlightState();
        state.angle_of_attack = 14.0;
        state.airspeed = 125.0;
        state.pitch_rate = 3.0;
        return state;
    }

    SPSFusedSensorData createFusedSensorData(const AircraftState& state) {
        SPSFusedSensorData data;
        data.aoa_deg = state.angle_of_attack;
        data.aoa_uncertainty_deg = 0.5;
        data.airspeed_kts = state.airspeed;
        data.airspeed_uncertainty_kts = 2.0;
        data.pitch_rate_deg_s = state.pitch_rate;
        data.pitch_rate_uncertainty_deg_s = 0.1;
        data.overall_confidence = 0.95;
        data.valid_aoa_sensor_count = 3;
        data.degraded_mode = false;
        data.flap_position_deg = state.flap_position;
        data.gear_down = state.gear_extended;
        data.weight_lbs = state.weight_kg * 2.20462;
        data.cg_percent_mac = state.center_of_gravity_pct;
        data.altitude_ft = state.altitude;
        return data;
    }
};

TEST_F(BayesianStallConfidenceModelTest, InitializationSucceeds) {
    model_ = std::make_unique<BayesianStallConfidenceModel>(config_, hyperparams_);
    StatusCode result = model_->initialize();

    EXPECT_EQ(result, StatusCode::SUCCESS);
}

TEST_F(BayesianStallConfidenceModelTest, DoubleInitializationReturnsAlreadyInitialized) {
    model_ = std::make_unique<BayesianStallConfidenceModel>(config_, hyperparams_);
    model_->initialize();

    StatusCode result = model_->initialize();

    EXPECT_EQ(result, StatusCode::ALREADY_INITIALIZED);
}

TEST_F(BayesianStallConfidenceModelTest, UpdateRequiresInitialization) {
    model_ = std::make_unique<BayesianStallConfidenceModel>(config_, hyperparams_);
    AircraftState state = createNormalFlightState();
    SPSFusedSensorData fused_data = createFusedSensorData(state);

    StatusCode result = model_->update(state, fused_data);

    EXPECT_EQ(result, StatusCode::NOT_INITIALIZED);
}

TEST_F(BayesianStallConfidenceModelTest, UpdateSucceedsAfterInitialization) {
    model_ = std::make_unique<BayesianStallConfidenceModel>(config_, hyperparams_);
    model_->initialize();

    AircraftState state = createNormalFlightState();
    SPSFusedSensorData fused_data = createFusedSensorData(state);

    StatusCode result = model_->update(state, fused_data);

    EXPECT_EQ(result, StatusCode::SUCCESS);
}

TEST_F(BayesianStallConfidenceModelTest, NormalFlightHasLowStallProbability) {
    model_ = std::make_unique<BayesianStallConfidenceModel>(config_, hyperparams_);
    model_->initialize();

    AircraftState state = createNormalFlightState();
    SPSFusedSensorData fused_data = createFusedSensorData(state);

    for (int i = 0; i < 10; ++i) {
        model_->update(state, fused_data);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    StochasticStallPrediction prediction = model_->getStochasticPrediction();

    EXPECT_LT(prediction.stall_probability, 0.1);
    EXPECT_FALSE(prediction.stall_predicted);
}

TEST_F(BayesianStallConfidenceModelTest, ApproachingStallHasIncreasedProbability) {
    model_ = std::make_unique<BayesianStallConfidenceModel>(config_, hyperparams_);
    model_->initialize();

    AircraftState state = createApproachingStallState();
    SPSFusedSensorData fused_data = createFusedSensorData(state);

    for (int i = 0; i < 20; ++i) {
        model_->update(state, fused_data);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    StochasticStallPrediction prediction = model_->getStochasticPrediction();

    EXPECT_GT(prediction.stall_probability, 0.0);
    EXPECT_GT(prediction.warning_activation_probability, 0.3);
}

TEST_F(BayesianStallConfidenceModelTest, NearStallHasHighProbability) {
    model_ = std::make_unique<BayesianStallConfidenceModel>(config_, hyperparams_);
    model_->initialize();

    AircraftState state = createNearStallState();
    SPSFusedSensorData fused_data = createFusedSensorData(state);

    for (int i = 0; i < 20; ++i) {
        model_->update(state, fused_data);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    StochasticStallPrediction prediction = model_->getStochasticPrediction();

    EXPECT_GT(prediction.warning_activation_probability, 0.5);
    EXPECT_GT(prediction.protection_activation_probability, 0.2);
}

TEST_F(BayesianStallConfidenceModelTest, CredibleIntervalsAreWellFormed) {
    model_ = std::make_unique<BayesianStallConfidenceModel>(config_, hyperparams_);
    model_->initialize();

    AircraftState state = createApproachingStallState();
    SPSFusedSensorData fused_data = createFusedSensorData(state);

    for (int i = 0; i < 20; ++i) {
        model_->update(state, fused_data);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    CredibleInterval margin_ci = model_->getStallMarginInterval(0.95);

    EXPECT_LE(margin_ci.lower_99, margin_ci.lower_95);
    EXPECT_LE(margin_ci.lower_95, margin_ci.lower_68);
    EXPECT_LE(margin_ci.lower_68, margin_ci.median);
    EXPECT_LE(margin_ci.median, margin_ci.upper_68);
    EXPECT_LE(margin_ci.upper_68, margin_ci.upper_95);
    EXPECT_LE(margin_ci.upper_95, margin_ci.upper_99);

    EXPECT_GT(margin_ci.standard_deviation, 0.0);
}

TEST_F(BayesianStallConfidenceModelTest, BayesianStateHasReasonableValues) {
    model_ = std::make_unique<BayesianStallConfidenceModel>(config_, hyperparams_);
    model_->initialize();

    AircraftState state = createNormalFlightState();
    SPSFusedSensorData fused_data = createFusedSensorData(state);

    for (int i = 0; i < 10; ++i) {
        model_->update(state, fused_data);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    BayesianStallState bayes_state = model_->getBayesianState();

    EXPECT_NEAR(bayes_state.aoa_mean, state.angle_of_attack, 2.0);
    EXPECT_NEAR(bayes_state.airspeed_mean, state.airspeed, 20.0);
    EXPECT_GT(bayes_state.aoa_variance, 0.0);
    EXPECT_GT(bayes_state.airspeed_variance, 0.0);
    EXPECT_GT(bayes_state.stall_aoa_mean, bayes_state.aoa_mean);
}

TEST_F(BayesianStallConfidenceModelTest, EffectiveSampleSizeIsPositive) {
    model_ = std::make_unique<BayesianStallConfidenceModel>(config_, hyperparams_);
    model_->initialize();

    AircraftState state = createNormalFlightState();
    SPSFusedSensorData fused_data = createFusedSensorData(state);

    for (int i = 0; i < 10; ++i) {
        model_->update(state, fused_data);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    double ess = model_->getEffectiveSampleSize();

    EXPECT_GT(ess, 0.0);
    EXPECT_LE(ess, hyperparams_.num_particles);
}

TEST_F(BayesianStallConfidenceModelTest, ParticleWeightsAreNormalized) {
    model_ = std::make_unique<BayesianStallConfidenceModel>(config_, hyperparams_);
    model_->initialize();

    AircraftState state = createNormalFlightState();
    SPSFusedSensorData fused_data = createFusedSensorData(state);
    model_->update(state, fused_data);

    std::vector<double> weights = model_->getParticleWeights();

    EXPECT_EQ(weights.size(), static_cast<size_t>(hyperparams_.num_particles));

    double sum = 0.0;
    for (double w : weights) {
        EXPECT_GE(w, 0.0);
        EXPECT_LE(w, 1.0);
        sum += w;
    }

    EXPECT_NEAR(sum, 1.0, 1e-6);
}

TEST_F(BayesianStallConfidenceModelTest, TurbulenceIncreasesUncertainty) {
    model_ = std::make_unique<BayesianStallConfidenceModel>(config_, hyperparams_);
    model_->initialize();

    AircraftState state = createNormalFlightState();
    SPSFusedSensorData fused_data = createFusedSensorData(state);

    for (int i = 0; i < 10; ++i) {
        model_->update(state, fused_data);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    CredibleInterval baseline_ci = model_->getStallMarginInterval(0.95);
    double baseline_width = baseline_ci.upper_95 - baseline_ci.lower_95;

    FlightConditionPrior turbulent_prior;
    turbulent_prior.turbulence_intensity = 0.8;
    turbulent_prior.turbulence_variance_factor = 3.0;
    model_->updateFlightConditionPrior(turbulent_prior);

    for (int i = 0; i < 10; ++i) {
        model_->update(state, fused_data);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    CredibleInterval turbulent_ci = model_->getStallMarginInterval(0.95);
    double turbulent_width = turbulent_ci.upper_95 - turbulent_ci.lower_95;

    EXPECT_GT(turbulent_width, baseline_width);
}

TEST_F(BayesianStallConfidenceModelTest, DegradedSensorModeReducesConfidence) {
    model_ = std::make_unique<BayesianStallConfidenceModel>(config_, hyperparams_);
    model_->initialize();

    AircraftState state = createNormalFlightState();

    SPSFusedSensorData good_data = createFusedSensorData(state);
    good_data.valid_aoa_sensor_count = 3;
    good_data.overall_confidence = 0.95;
    good_data.degraded_mode = false;

    for (int i = 0; i < 10; ++i) {
        model_->update(state, good_data);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    StochasticStallPrediction good_prediction = model_->getStochasticPrediction();

    model_->resetParticleFilter();

    SPSFusedSensorData degraded_data = createFusedSensorData(state);
    degraded_data.valid_aoa_sensor_count = 1;
    degraded_data.overall_confidence = 0.6;
    degraded_data.degraded_mode = true;

    for (int i = 0; i < 10; ++i) {
        model_->update(state, degraded_data);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    StochasticStallPrediction degraded_prediction = model_->getStochasticPrediction();

    EXPECT_LT(degraded_prediction.data_quality_factor, good_prediction.data_quality_factor);
}

TEST_F(BayesianStallConfidenceModelTest, LearningCanBeEnabledAndDisabled) {
    model_ = std::make_unique<BayesianStallConfidenceModel>(config_, hyperparams_);
    model_->initialize();

    EXPECT_TRUE(model_->isLearningEnabled());

    model_->setLearningEnabled(false);
    EXPECT_FALSE(model_->isLearningEnabled());

    model_->setLearningEnabled(true);
    EXPECT_TRUE(model_->isLearningEnabled());
}

TEST_F(BayesianStallConfidenceModelTest, HistoricalStallEventUpdatesModel) {
    model_ = std::make_unique<BayesianStallConfidenceModel>(config_, hyperparams_);
    model_->initialize();

    BayesianModelMetrics metrics_before = model_->getMetrics();

    HistoricalStallEvent event;
    event.aoa_at_stall = 15.5;
    event.airspeed_at_stall = 115.0;
    event.flap_position = 30.0;
    event.gear_extended = true;
    event.weight_fraction = 0.8;
    event.altitude_ft = 5000.0;
    event.bank_angle = 0.0;
    event.load_factor = 1.0;
    event.ice_contamination = 0.0;
    event.was_predicted = false;
    event.prediction_lead_time_sec = 0.0;
    event.prediction_confidence = 0.0;
    event.event_time = std::chrono::steady_clock::now();

    model_->updateWithStallEvent(event);

    BayesianModelMetrics metrics_after = model_->getMetrics();

    EXPECT_EQ(metrics_after.false_negatives, metrics_before.false_negatives + 1);
    EXPECT_EQ(metrics_after.total_predictions, metrics_before.total_predictions + 1);
}

TEST_F(BayesianStallConfidenceModelTest, HyperparametersCanBeModified) {
    model_ = std::make_unique<BayesianStallConfidenceModel>(config_, hyperparams_);
    model_->initialize();

    BayesianModelHyperparams new_hyperparams = hyperparams_;
    new_hyperparams.prediction_horizon_sec = 10.0;
    new_hyperparams.learning_rate = 0.2;

    model_->setHyperparameters(new_hyperparams);

    BayesianModelHyperparams retrieved = model_->getHyperparameters();

    EXPECT_DOUBLE_EQ(retrieved.prediction_horizon_sec, 10.0);
    EXPECT_DOUBLE_EQ(retrieved.learning_rate, 0.2);
}

TEST_F(BayesianStallConfidenceModelTest, CertificationReportIsGenerated) {
    model_ = std::make_unique<BayesianStallConfidenceModel>(config_, hyperparams_);
    model_->initialize();

    AircraftState state = createNormalFlightState();
    SPSFusedSensorData fused_data = createFusedSensorData(state);
    model_->update(state, fused_data);

    std::string report = model_->generateCertificationReport();

    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("BAYESIAN STALL CONFIDENCE MODEL"), std::string::npos);
    EXPECT_NE(report.find("MODEL CONFIGURATION"), std::string::npos);
    EXPECT_NE(report.find("PERFORMANCE METRICS"), std::string::npos);
    EXPECT_NE(report.find("REQUIREMENT COMPLIANCE"), std::string::npos);
}

TEST_F(BayesianStallConfidenceModelTest, ModelValidationChecksRequirements) {
    model_ = std::make_unique<BayesianStallConfidenceModel>(config_, hyperparams_);
    model_->initialize();

    AircraftState state = createNormalFlightState();
    SPSFusedSensorData fused_data = createFusedSensorData(state);

    for (int i = 0; i < 10; ++i) {
        model_->update(state, fused_data);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    SPSContractValidationResult validation = model_->validateModel();

    EXPECT_TRUE(validation.contract_satisfied);
    EXPECT_GT(validation.compliance_score, 0.5);
}

TEST_F(BayesianStallConfidenceModelTest, CallbacksAreInvoked) {
    model_ = std::make_unique<BayesianStallConfidenceModel>(config_, hyperparams_);
    model_->initialize();

    bool callback_invoked = false;
    StochasticStallPrediction received_prediction;

    model_->registerPredictionCallback([&](const StochasticStallPrediction& pred) {
        callback_invoked = true;
        received_prediction = pred;
    });

    AircraftState state = createNormalFlightState();
    SPSFusedSensorData fused_data = createFusedSensorData(state);
    model_->update(state, fused_data);

    EXPECT_TRUE(callback_invoked);
}

TEST_F(BayesianStallConfidenceModelTest, StallProbabilityScalesWithTimeWindow) {
    model_ = std::make_unique<BayesianStallConfidenceModel>(config_, hyperparams_);
    model_->initialize();

    AircraftState state = createApproachingStallState();
    SPSFusedSensorData fused_data = createFusedSensorData(state);

    for (int i = 0; i < 20; ++i) {
        model_->update(state, fused_data);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    double prob_3sec = model_->getStallProbability(3.0);
    double prob_5sec = model_->getStallProbability(5.0);
    double prob_10sec = model_->getStallProbability(10.0);

    EXPECT_LE(prob_3sec, prob_5sec);
    EXPECT_LE(prob_5sec, prob_10sec);
}

TEST_F(BayesianStallConfidenceModelTest, PredictionComputationTimeIsTracked) {
    model_ = std::make_unique<BayesianStallConfidenceModel>(config_, hyperparams_);
    model_->initialize();

    AircraftState state = createNormalFlightState();
    SPSFusedSensorData fused_data = createFusedSensorData(state);
    model_->update(state, fused_data);

    StochasticStallPrediction prediction = model_->getStochasticPrediction();

    EXPECT_GT(prediction.computation_time_ms, 0.0);
    EXPECT_LT(prediction.computation_time_ms, 500.0);
}

TEST_F(BayesianStallConfidenceModelTest, UncertaintySourcesAreIdentified) {
    model_ = std::make_unique<BayesianStallConfidenceModel>(config_, hyperparams_);
    model_->initialize();

    FlightConditionPrior turbulent_prior;
    turbulent_prior.turbulence_intensity = 0.7;
    turbulent_prior.turbulence_variance_factor = 2.0;
    model_->updateFlightConditionPrior(turbulent_prior);

    AircraftState state = createNormalFlightState();
    SPSFusedSensorData fused_data = createFusedSensorData(state);
    fused_data.valid_aoa_sensor_count = 2;
    fused_data.overall_confidence = 0.7;

    for (int i = 0; i < 10; ++i) {
        model_->update(state, fused_data);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    StochasticStallPrediction prediction = model_->getStochasticPrediction();

    EXPECT_FALSE(prediction.uncertainty_sources.empty());
}

TEST_F(BayesianStallConfidenceModelTest, FactoryFunctionCreatesModel) {
    auto model = createBayesianStallConfidenceModel(config_);
    EXPECT_NE(model, nullptr);

    StatusCode result = model->initialize();
    EXPECT_EQ(result, StatusCode::SUCCESS);
}

TEST_F(BayesianStallConfidenceModelTest, FactoryFunctionWithHyperparamsCreatesModel) {
    auto model = createBayesianStallConfidenceModel(config_, hyperparams_);
    EXPECT_NE(model, nullptr);

    StatusCode result = model->initialize();
    EXPECT_EQ(result, StatusCode::SUCCESS);

    BayesianModelHyperparams retrieved = model->getHyperparameters();
    EXPECT_EQ(retrieved.num_particles, hyperparams_.num_particles);
}

class StandardSPSBayesianIntegrationTest : public ::testing::Test {
protected:
    void SetUp() override {
        config_ = createTestAircraftConfig();
        sps_ = std::make_unique<StandardSPS>(config_, nullptr);
        sps_->initialize();
    }

    void TearDown() override {
        sps_.reset();
    }

    AircraftConfiguration config_;
    std::unique_ptr<StandardSPS> sps_;

    AircraftState createTestState() {
        AircraftState state;
        state.angle_of_attack = 8.0;
        state.airspeed = 200.0;
        state.altitude = 10000.0;
        state.pitch_rate = 0.0;
        state.attitude.pitch = 3.0;
        state.attitude.roll = 0.0;
        state.flap_position = 0.0;
        state.gear_extended = false;
        state.weight_kg = 50000.0;
        state.center_of_gravity_pct = 25.0;
        state.load_factor_g = 1.0;
        state.thrust_setting_pct = 70.0;
        return state;
    }
};

TEST_F(StandardSPSBayesianIntegrationTest, BayesianModelInitializesInSPS) {
    EXPECT_TRUE(sps_->isBayesianModelInitialized());

    StatusCode result = sps_->initializeBayesianModel();

    EXPECT_EQ(result, StatusCode::ALREADY_INITIALIZED);
    EXPECT_TRUE(sps_->isBayesianModelInitialized());
}

TEST_F(StandardSPSBayesianIntegrationTest, SPSUpdatesPropagateToB_BayesianModel) {
    AircraftState state = createTestState();

    for (int i = 0; i < 10; ++i) {
        sps_->update(state);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    StochasticStallPrediction prediction = sps_->getStochasticStallPrediction();

    EXPECT_GE(prediction.stall_probability, 0.0);
    EXPECT_LE(prediction.stall_probability, 1.0);
}

TEST_F(StandardSPSBayesianIntegrationTest, BayesianStateAccessibleFromSPS) {
    sps_->initializeBayesianModel();

    AircraftState state = createTestState();
    sps_->update(state);

    BayesianStallState bayes_state = sps_->getBayesianStallState();

    EXPECT_GT(bayes_state.aoa_mean, 0.0);
    EXPECT_GT(bayes_state.airspeed_mean, 0.0);
}

TEST_F(StandardSPSBayesianIntegrationTest, CredibleIntervalsAccessibleFromSPS) {
    sps_->initializeBayesianModel();

    AircraftState state = createTestState();

    for (int i = 0; i < 5; ++i) {
        sps_->update(state);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    CredibleInterval margin_ci = sps_->getStallMarginCredibleInterval(0.95);

    EXPECT_LE(margin_ci.lower_95, margin_ci.mean);
    EXPECT_LE(margin_ci.mean, margin_ci.upper_95);
}

TEST_F(StandardSPSBayesianIntegrationTest, BayesianMetricsAccessibleFromSPS) {
    sps_->initializeBayesianModel();

    AircraftState state = createTestState();
    sps_->update(state);

    BayesianModelMetrics metrics = sps_->getBayesianModelMetrics();

    EXPECT_GE(metrics.total_predictions, 0u);
}

TEST_F(StandardSPSBayesianIntegrationTest, BayesianReportGeneratedFromSPS) {
    sps_->initializeBayesianModel();

    AircraftState state = createTestState();
    sps_->update(state);

    std::string report = sps_->generateBayesianCertificationReport();

    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("BAYESIAN"), std::string::npos);
}

TEST_F(StandardSPSBayesianIntegrationTest, FlightConditionPriorCanBeSet) {
    sps_->initializeBayesianModel();

    FlightConditionPrior prior;
    prior.turbulence_intensity = 0.5;
    prior.icing_factor = 0.2;

    sps_->updateBayesianFlightConditionPrior(prior);

    AircraftState state = createTestState();
    sps_->update(state);

    StochasticStallPrediction prediction = sps_->getStochasticStallPrediction();

    EXPECT_FALSE(prediction.uncertainty_sources.empty());
    EXPECT_GE(prediction.stall_probability, 0.0);
    EXPECT_LE(prediction.stall_probability, 1.0);
}

TEST_F(StandardSPSBayesianIntegrationTest, StallEventRecordedForLearning) {
    sps_->initializeBayesianModel();

    HistoricalStallEvent event;
    event.aoa_at_stall = 16.0;
    event.airspeed_at_stall = 110.0;
    event.flap_position = 30.0;
    event.gear_extended = true;
    event.weight_fraction = 0.75;
    event.altitude_ft = 3000.0;
    event.bank_angle = 0.0;
    event.load_factor = 1.0;
    event.ice_contamination = 0.0;
    event.was_predicted = true;
    event.prediction_lead_time_sec = 2.5;
    event.prediction_confidence = 0.8;
    event.event_time = std::chrono::steady_clock::now();

    BayesianModelMetrics before = sps_->getBayesianModelMetrics();
    sps_->recordStallEventForBayesianLearning(event);
    BayesianModelMetrics after = sps_->getBayesianModelMetrics();

    EXPECT_EQ(after.true_positives, before.true_positives + 1);
}

TEST(ProductionStallProtectionBayesianIntegrationTest,
     BayesianModelInitializesDuringFactoryStartup) {
    auto sps = createSPS(createTestAircraftConfig(), nullptr);

    ASSERT_NE(sps, nullptr);
    ASSERT_EQ(sps->initialize(), StatusCode::OK);

    auto* standard_sps = dynamic_cast<StandardSPS*>(sps.get());
    ASSERT_NE(standard_sps, nullptr);
    EXPECT_TRUE(standard_sps->isBayesianModelInitialized());
}

} // namespace test
} // namespace ap
