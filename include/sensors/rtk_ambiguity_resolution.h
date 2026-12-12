#ifndef RTK_AMBIGUITY_RESOLUTION_H
#define RTK_AMBIGUITY_RESOLUTION_H

#include "gps_sensor_interface.h"
#include "gps_ins_integration.h"
#include <Eigen/Dense>
#include <vector>
#include <chrono>
#include <array>
#include <deque>
#include <optional>
#include <string>

namespace autopilot {
namespace sensors {
namespace rtk {

// GPS L1 and L2 carrier wavelengths
constexpr double GPS_L1_WAVELENGTH_M = 0.19029367279836488;  // c / 1575.42 MHz
constexpr double GPS_L2_WAVELENGTH_M = 0.24421021342456825;  // c / 1227.60 MHz
constexpr double GPS_L5_WAVELENGTH_M = 0.25482804879016476;  // c / 1176.45 MHz

// Wide lane and narrow lane wavelengths
constexpr double WIDE_LANE_WAVELENGTH_M = 0.86191980473116;  // L1*L2 / (L1-L2)
constexpr double NARROW_LANE_WAVELENGTH_M = 0.10695311328969;  // L1*L2 / (L1+L2)

// RTK solution status
enum class RTKSolutionStatus {
    NO_SOLUTION = 0,
    FLOAT_SOLUTION = 1,       // Float ambiguities estimated
    PARTIAL_FIXED = 2,        // Some ambiguities resolved
    FIXED_SOLUTION = 3,       // All ambiguities resolved (full RTK)
    VALIDATED_FIXED = 4,      // Fixed and validated with ratio test
    DEGRADED = 5              // Previously fixed, now degraded
};

// Cycle slip detection flags
enum class CycleSlipType {
    NONE = 0,
    GEOMETRY_FREE_DETECTED = 1,       // L1-L2 combination jump
    MELBOURNE_WUBBENA_DETECTED = 2,   // MW combination jump
    DOPPLER_INCONSISTENT = 3,         // Carrier vs Doppler mismatch
    TIME_DIFFERENCE_DETECTED = 4,     // Carrier phase time difference jump
    LOSS_OF_LOCK = 5,                 // Lock time reset
    MULTIPLE_SOURCES = 6              // Detected by multiple methods
};

// Carrier phase measurement with dual frequency support
struct CarrierPhaseMeasurement {
    uint8_t satellite_prn;
    uint8_t constellation;              // GPS=0, GLONASS=1, Galileo=2, BeiDou=3

    // L1 measurements
    double l1_carrier_phase_cycles;     // L1 carrier phase
    double l1_pseudorange_m;            // L1 code pseudorange
    double l1_doppler_hz;               // L1 Doppler frequency
    double l1_cnr_db_hz;                // L1 carrier to noise ratio
    bool l1_valid;

    // L2 measurements
    double l2_carrier_phase_cycles;     // L2 carrier phase
    double l2_pseudorange_m;            // L2 code pseudorange
    double l2_doppler_hz;               // L2 Doppler frequency
    double l2_cnr_db_hz;                // L2 carrier to noise ratio
    bool l2_valid;

    // L5 measurements (optional)
    double l5_carrier_phase_cycles;
    double l5_pseudorange_m;
    double l5_cnr_db_hz;
    bool l5_valid;

    // Lock time and quality
    uint32_t l1_lock_time_ms;
    uint32_t l2_lock_time_ms;
    bool half_cycle_ambiguity_resolved;

    // Satellite position and velocity (ECEF)
    Eigen::Vector3d satellite_position_ecef_m;
    Eigen::Vector3d satellite_velocity_ecef_ms;

    // Corrections applied
    double ionosphere_delay_l1_m;
    double troposphere_delay_m;
    double satellite_clock_bias_m;

    // Timestamp
    std::chrono::steady_clock::time_point timestamp;
    uint32_t gps_time_of_week_ms;
};

// Double difference observation
struct DoubleDifference {
    uint8_t satellite_prn;              // Non reference satellite
    uint8_t reference_prn;              // Reference satellite

    double dd_l1_carrier_cycles;        // L1 double difference carrier phase
    double dd_l2_carrier_cycles;        // L2 double difference carrier phase
    double dd_l1_code_m;                // L1 double difference pseudorange
    double dd_l2_code_m;                // L2 double difference pseudorange

    Eigen::Vector3d geometry_vector;    // Double difference geometry vector
    double dd_variance;                 // Double difference measurement variance

    bool valid;
};

// Cycle slip detection result
struct CycleSlipResult {
    uint8_t satellite_prn;
    CycleSlipType slip_type;
    int32_t estimated_l1_slip_cycles;   // Estimated L1 cycle slip magnitude
    int32_t estimated_l2_slip_cycles;   // Estimated L2 cycle slip magnitude
    double detection_confidence;         // 0 to 1 confidence in detection
    std::chrono::steady_clock::time_point detection_time;

    // Diagnostic information
    double geometry_free_jump;           // L4 combination jump magnitude
    double melbourne_wubbena_jump;        // MW combination jump magnitude
    double doppler_predicted_vs_actual;   // Difference from Doppler prediction
};

// Integer ambiguity candidate
struct AmbiguityCandidate {
    Eigen::VectorXi ambiguities;         // Integer ambiguity vector
    double squared_residual;             // Sum of squared residuals
    double probability;                  // Conditional probability
};

// LAMBDA algorithm result
struct LAMBDAResult {
    RTKSolutionStatus status = RTKSolutionStatus::NO_SOLUTION;

    // Float solution
    Eigen::VectorXd float_ambiguities;   // Float ambiguity estimates
    Eigen::MatrixXd float_covariance;    // Float ambiguity covariance

    // Fixed solution
    Eigen::VectorXi fixed_ambiguities;   // Integer resolved ambiguities
    std::vector<AmbiguityCandidate> candidates;  // Top candidates from search

    // Validation metrics
    double ratio_test_value = 0.0;
    double success_rate = 0.0;
    double bootstrapping_success_rate = 0.0;

    // Fixed position solution
    Eigen::Vector3d position_ecef_m = Eigen::Vector3d::Zero();
    Eigen::Matrix3d position_covariance = Eigen::Matrix3d::Zero();

    // Quality metrics
    double pdop = 0.0;
    double hdop = 0.0;
    double vdop = 0.0;
    uint8_t num_satellites_used = 0;

    // Processing time for certification evidence
    std::chrono::microseconds processing_time{};
};

// RTK configuration
struct RTKConfig {
    // LAMBDA algorithm parameters
    double ratio_test_threshold = 3.0;       // Ratio test threshold for validation
    double success_rate_threshold = 0.999;   // Minimum required success rate
    int max_candidates = 10;                 // Maximum candidates in search
    double chi_squared_threshold = 2.0;      // Chi squared test threshold

    // Cycle slip detection thresholds
    double geometry_free_threshold_cycles = 0.1;      // L4 jump threshold
    double melbourne_wubbena_threshold_cycles = 2.0;  // MW jump threshold
    double doppler_threshold_cycles = 0.5;            // Doppler consistency threshold
    double time_diff_threshold_cycles = 0.3;          // Time difference threshold
    uint32_t min_lock_time_ms = 1000;                 // Minimum lock time to use

    // Measurement weighting
    double l1_code_sigma_m = 0.3;            // L1 code measurement sigma
    double l2_code_sigma_m = 0.5;            // L2 code measurement sigma
    double l1_phase_sigma_cycles = 0.003;    // L1 carrier phase sigma
    double l2_phase_sigma_cycles = 0.004;    // L2 carrier phase sigma

    // Elevation dependent weighting
    double elevation_weight_a = 1.0;         // Weight = a + b/sin(el)^2
    double elevation_weight_b = 0.0;
    double min_elevation_deg = 10.0;         // Minimum satellite elevation

    // DO-178C timing requirements
    static constexpr uint32_t MAX_PROCESSING_TIME_MS = 20;  // Per PR-FCC-01
    static constexpr uint32_t MAX_LATENCY_MS = 50;          // Per PR-SIF-04

    // Certification requirements
    static constexpr double MAX_POSITION_ERROR_M = 0.02;    // 2cm RTK accuracy
    static constexpr double MAX_VELOCITY_ERROR_MS = 0.01;   // RTK velocity accuracy
};

// Integer constraint type for partial fixing
enum class ConstraintType {
    UNCONSTRAINTED = 0,
    FIXED_INTEGER = 1,
    BOUNDED = 2
};

// Integer constraint for solver
struct IntegerConstraint {
    int ambiguity_index;
    ConstraintType type;
    int32_t fixed_value;
    int32_t lower_bound;
    int32_t upper_bound;
};

// Forward declarations
class CycleSlipDetector;
class LAMBDAAlgorithm;
class IntegerConstraintSolver;

//=============================================================================
// Cycle Slip Detection
//=============================================================================

class CycleSlipDetector {
public:
    CycleSlipDetector();
    ~CycleSlipDetector();

    // Initialize detector with configuration
    bool initialize(const RTKConfig& config);

    // Process new measurements and detect cycle slips
    std::vector<CycleSlipResult> detect(
        const std::vector<CarrierPhaseMeasurement>& current_measurements,
        const std::vector<CarrierPhaseMeasurement>& previous_measurements,
        double dt_seconds);

    // Detection methods (can be called individually)
    CycleSlipResult detectGeometryFree(
        const CarrierPhaseMeasurement& current,
        const CarrierPhaseMeasurement& previous);

    CycleSlipResult detectMelbourneWubbena(
        const CarrierPhaseMeasurement& current,
        const CarrierPhaseMeasurement& previous);

    CycleSlipResult detectDopplerConsistency(
        const CarrierPhaseMeasurement& current,
        const CarrierPhaseMeasurement& previous,
        double dt_seconds);

    CycleSlipResult detectTimeDifference(
        const CarrierPhaseMeasurement& current,
        const CarrierPhaseMeasurement& previous,
        double dt_seconds);

    CycleSlipResult detectLossOfLock(
        const CarrierPhaseMeasurement& current,
        const CarrierPhaseMeasurement& previous);

    // Cycle slip repair (estimate integer slip magnitude)
    bool repairCycleSlip(
        CycleSlipResult& slip,
        const CarrierPhaseMeasurement& current,
        const CarrierPhaseMeasurement& previous);

    // Reset detector state for a satellite
    void resetSatellite(uint8_t prn);

    // Clear all history
    void reset();

    // Get detector health status
    bool isHealthy() const;

private:
    class Impl;
    std::unique_ptr<Impl> pImpl_;
};

//=============================================================================
// LAMBDA Algorithm for Integer Ambiguity Resolution
//=============================================================================

class LAMBDAAlgorithm {
public:
    LAMBDAAlgorithm();
    ~LAMBDAAlgorithm();

    // Initialize algorithm with configuration
    bool initialize(const RTKConfig& config);

    // Main entry point: resolve ambiguities from float solution
    LAMBDAResult resolve(
        const Eigen::VectorXd& float_ambiguities,
        const Eigen::MatrixXd& float_covariance,
        const std::vector<DoubleDifference>& observations,
        const Eigen::Vector3d& approximate_position);

    // Step 1: Decorrelation transform (Z transformation)
    bool decorrelate(
        const Eigen::MatrixXd& Q_float,
        Eigen::MatrixXd& L,
        Eigen::MatrixXd& D,
        Eigen::MatrixXi& Z);

    // Step 2: Integer search in transformed space
    std::vector<AmbiguityCandidate> searchIntegers(
        const Eigen::VectorXd& z_float,
        const Eigen::MatrixXd& L,
        const Eigen::VectorXd& D,
        int max_candidates);

    // Step 3: Inverse transform candidates back to original space
    void inverseTransform(
        std::vector<AmbiguityCandidate>& candidates,
        const Eigen::MatrixXi& Z);

    // Step 4: Validation tests
    bool validateSolution(
        const AmbiguityCandidate& best,
        const AmbiguityCandidate& second_best,
        double& ratio_test_value);

    // Compute success rate using bootstrapping
    double computeSuccessRate(
        const Eigen::VectorXd& float_ambiguities,
        const Eigen::MatrixXd& float_covariance);

    // Compute fixed position from resolved ambiguities
    bool computeFixedPosition(
        const Eigen::VectorXi& fixed_ambiguities,
        const std::vector<DoubleDifference>& observations,
        const Eigen::Vector3d& approximate_position,
        Eigen::Vector3d& fixed_position,
        Eigen::Matrix3d& position_covariance);

    // Partial ambiguity resolution (fix subset of ambiguities)
    LAMBDAResult resolvePartial(
        const Eigen::VectorXd& float_ambiguities,
        const Eigen::MatrixXd& float_covariance,
        const std::vector<IntegerConstraint>& constraints);

    // Get processing statistics
    struct ProcessingStats {
        uint64_t total_resolutions;
        uint64_t successful_fixes;
        uint64_t partial_fixes;
        double average_processing_time_ms;
        double success_rate;
    };
    ProcessingStats getStatistics() const;

    // Reset algorithm state
    void reset();

private:
    class Impl;
    std::unique_ptr<Impl> pImpl_;
};

//=============================================================================
// Integer Constraint Solver
//=============================================================================

class IntegerConstraintSolver {
public:
    IntegerConstraintSolver();
    ~IntegerConstraintSolver();

    // Initialize solver
    bool initialize(const RTKConfig& config);

    // Solve constrained integer least squares
    bool solve(
        const Eigen::VectorXd& float_solution,
        const Eigen::MatrixXd& covariance,
        const std::vector<IntegerConstraint>& constraints,
        Eigen::VectorXi& integer_solution,
        double& residual);

    // Add constraint dynamically
    void addConstraint(const IntegerConstraint& constraint);

    // Remove constraint
    void removeConstraint(int ambiguity_index);

    // Clear all constraints
    void clearConstraints();

    // Propagate constraints through time update
    void propagateConstraints(
        const Eigen::MatrixXd& state_transition);

    // Check constraint consistency
    bool checkConsistency(
        const Eigen::VectorXd& float_solution,
        const std::vector<IntegerConstraint>& constraints,
        double threshold);

    // Get current constraints
    std::vector<IntegerConstraint> getConstraints() const;

private:
    class Impl;
    std::unique_ptr<Impl> pImpl_;
};

//=============================================================================
// RTK Positioning Engine
//=============================================================================

class RTKPositioningEngine {
public:
    RTKPositioningEngine();
    ~RTKPositioningEngine();

    // Initialize engine with configuration
    bool initialize(const RTKConfig& config);

    // Process new carrier phase measurements
    LAMBDAResult process(
        const std::vector<CarrierPhaseMeasurement>& rover_measurements,
        const std::vector<CarrierPhaseMeasurement>& base_measurements,
        const Eigen::Vector3d& base_position_ecef);

    // Process with existing float solution from Kalman filter
    LAMBDAResult processWithFloatSolution(
        const Eigen::VectorXd& float_ambiguities,
        const Eigen::MatrixXd& float_covariance,
        const std::vector<CarrierPhaseMeasurement>& rover_measurements,
        const std::vector<CarrierPhaseMeasurement>& base_measurements,
        const Eigen::Vector3d& base_position_ecef);

    // Get current RTK solution status
    RTKSolutionStatus getStatus() const;

    // Get number of fixed ambiguities
    int getNumFixedAmbiguities() const;

    // Get fixed ambiguities vector
    Eigen::VectorXi getFixedAmbiguities() const;

    // Reset to float solution
    void resetToFloat();

    // Full reset
    void reset();

    // Health and diagnostics
    bool isHealthy() const;
    std::chrono::milliseconds getTimeSinceLastFix() const;
    double getAverageSuccessRate() const;

    // Certification evidence generation
    struct CertificationEvidence {
        std::string requirement_id;
        std::string test_description;
        bool passed;
        double measured_value;
        double required_value;
        std::chrono::steady_clock::time_point timestamp;
    };
    std::vector<CertificationEvidence> generateCertificationEvidence() const;

private:
    class Impl;
    std::unique_ptr<Impl> pImpl_;
};

//=============================================================================
// Helper Functions
//=============================================================================

// Form double difference observations
std::vector<DoubleDifference> formDoubleDifferences(
    const std::vector<CarrierPhaseMeasurement>& rover_measurements,
    const std::vector<CarrierPhaseMeasurement>& base_measurements,
    uint8_t reference_prn);

// Select optimal reference satellite
uint8_t selectReferenceSatellite(
    const std::vector<CarrierPhaseMeasurement>& measurements);

// Compute ionosphere free combination
double ionosphereFreePhase(double l1_phase, double l2_phase);
double ionosphereFreeCode(double l1_code, double l2_code);

// Compute wide lane and narrow lane combinations
double wideLanePhase(double l1_phase, double l2_phase);
double narrowLanePhase(double l1_phase, double l2_phase);

// Melbourne Wubbena combination
double melbourneWubbena(
    double l1_phase, double l2_phase,
    double l1_code, double l2_code);

// Geometry free combination
double geometryFreePhase(double l1_phase, double l2_phase);

//=============================================================================
// Cycle Slip Repair Propagation
//=============================================================================

enum class RepairValidationStatus {
    NOT_VALIDATED = 0,
    GEOMETRY_CONSISTENT = 1,
    AMBIGUITY_RECOVERED = 2,
    PARTIAL_RECOVERY = 3,
    REPAIR_FAILED = 4,
    REPAIR_REJECTED = 5
};

enum class AmbiguityRecoveryStrategy {
    FULL_REINITIALIZE = 0,
    PARTIAL_REINITIALIZE = 1,
    CONSTRAINED_SEARCH = 2,
    INCREMENTAL_UPDATE = 3,
    HOLD_LAST_VALID = 4
};

struct CycleSlipRepairState {
    uint8_t satellite_prn;
    int32_t l1_repair_cycles;
    int32_t l2_repair_cycles;
    double repair_confidence;
    RepairValidationStatus validation_status;

    double pre_repair_residual;
    double post_repair_residual;
    double residual_improvement_ratio;

    bool propagated_to_filter;
    bool ambiguity_recovered;
    std::chrono::steady_clock::time_point repair_time;
    std::chrono::steady_clock::time_point validation_time;
};

struct AmbiguityRecoveryState {
    uint8_t satellite_prn;
    AmbiguityRecoveryStrategy strategy_used;

    Eigen::VectorXd pre_slip_ambiguity_float;
    Eigen::VectorXi pre_slip_ambiguity_fixed;
    Eigen::MatrixXd pre_slip_covariance;

    Eigen::VectorXd post_repair_ambiguity_float;
    Eigen::VectorXi post_repair_ambiguity_fixed;
    Eigen::MatrixXd post_repair_covariance;

    double covariance_inflation_factor;
    int epochs_since_slip;
    int epochs_to_refix;
    bool refix_achieved;

    std::chrono::steady_clock::time_point slip_time;
    std::chrono::steady_clock::time_point recovery_time;
};

struct RepairPropagationConfig {
    double max_repair_residual_threshold_m = 0.05;
    double repair_confidence_threshold = 0.8;
    double covariance_inflation_factor = 10.0;
    double refix_ratio_threshold = 2.5;
    int max_epochs_without_refix = 60;
    int min_epochs_for_validation = 3;
    bool allow_partial_repair = true;
    bool propagate_to_filter_immediately = false;

    static constexpr uint32_t MAX_PROPAGATION_TIME_MS = 5;
    static constexpr double MAX_POSITION_JUMP_M = 0.1;
};

struct FilterCorrectionVector {
    Eigen::VectorXd position_correction_m;
    Eigen::VectorXd velocity_correction_ms;
    Eigen::VectorXd ambiguity_correction_cycles;
    Eigen::MatrixXd covariance_adjustment;

    double total_correction_magnitude_m;
    bool requires_reset;
    std::string correction_reason;
};

class CycleSlipRepairPropagator {
public:
    CycleSlipRepairPropagator();
    ~CycleSlipRepairPropagator();

    bool initialize(const RepairPropagationConfig& config);

    CycleSlipRepairState applyRepair(
        const CycleSlipResult& detected_slip,
        CarrierPhaseMeasurement& measurement,
        const CarrierPhaseMeasurement& previous_measurement);

    bool validateRepair(
        CycleSlipRepairState& repair_state,
        const std::vector<CarrierPhaseMeasurement>& current_measurements,
        const std::vector<DoubleDifference>& double_differences,
        const Eigen::Vector3d& current_position_ecef);

    FilterCorrectionVector computeFilterCorrection(
        const CycleSlipRepairState& repair_state,
        const Eigen::VectorXd& current_state,
        const Eigen::MatrixXd& current_covariance,
        const std::vector<DoubleDifference>& observations);

    AmbiguityRecoveryState initiateAmbiguityRecovery(
        uint8_t satellite_prn,
        const CycleSlipRepairState& repair_state,
        const Eigen::VectorXd& float_ambiguities,
        const Eigen::VectorXi& fixed_ambiguities,
        const Eigen::MatrixXd& ambiguity_covariance);

    bool updateAmbiguityRecovery(
        AmbiguityRecoveryState& recovery_state,
        const LAMBDAResult& new_lambda_result);

    AmbiguityRecoveryStrategy selectRecoveryStrategy(
        const CycleSlipRepairState& repair_state,
        const CycleSlipType slip_type,
        double repair_confidence);

    Eigen::MatrixXd computeCovarianceInflation(
        const Eigen::MatrixXd& pre_slip_covariance,
        const std::vector<int>& affected_indices,
        double inflation_factor);

    bool propagateRepairToIntegratedFilter(
        const CycleSlipRepairState& repair_state,
        const FilterCorrectionVector& correction,
        Eigen::VectorXd& filter_state,
        Eigen::MatrixXd& filter_covariance);

    std::vector<IntegerConstraint> generatePostRepairConstraints(
        const AmbiguityRecoveryState& recovery_state,
        const std::vector<int>& unaffected_satellite_indices);

    bool checkRepairConsistency(
        const CycleSlipRepairState& repair_state,
        const std::vector<CycleSlipRepairState>& recent_repairs,
        int consistency_window_epochs);

    std::vector<CycleSlipRepairState> getActiveRepairs() const;
    std::vector<AmbiguityRecoveryState> getPendingRecoveries() const;

    struct PropagationStatistics {
        uint64_t total_slips_detected;
        uint64_t repairs_attempted;
        uint64_t repairs_validated;
        uint64_t repairs_propagated;
        uint64_t ambiguities_recovered;
        uint64_t recovery_failures;
        double average_repair_confidence;
        double average_epochs_to_recovery;
        double average_residual_improvement;
        std::chrono::microseconds average_propagation_time;
    };
    PropagationStatistics getStatistics() const;

    void reset();

private:
    class Impl;
    std::unique_ptr<Impl> pImpl_;
};

class IntegratedCycleSlipManager {
public:
    IntegratedCycleSlipManager();
    ~IntegratedCycleSlipManager();

    bool initialize(
        const RTKConfig& rtk_config,
        const RepairPropagationConfig& propagation_config);

    struct ProcessingResult {
        std::vector<CycleSlipResult> detected_slips;
        std::vector<CycleSlipRepairState> applied_repairs;
        std::vector<AmbiguityRecoveryState> recovery_states;
        FilterCorrectionVector filter_correction;
        RTKSolutionStatus rtk_status;
        bool repairs_propagated;
        std::chrono::microseconds processing_time;
    };

    ProcessingResult processEpoch(
        std::vector<CarrierPhaseMeasurement>& rover_measurements,
        const std::vector<CarrierPhaseMeasurement>& previous_rover_measurements,
        const std::vector<CarrierPhaseMeasurement>& base_measurements,
        const Eigen::Vector3d& base_position_ecef,
        double dt_seconds,
        Eigen::VectorXd& filter_state,
        Eigen::MatrixXd& filter_covariance);

    ProcessingResult processEpochWithExternalFloat(
        std::vector<CarrierPhaseMeasurement>& rover_measurements,
        const std::vector<CarrierPhaseMeasurement>& previous_rover_measurements,
        const std::vector<CarrierPhaseMeasurement>& base_measurements,
        const Eigen::Vector3d& base_position_ecef,
        const Eigen::VectorXd& external_float_ambiguities,
        const Eigen::MatrixXd& external_float_covariance,
        double dt_seconds,
        Eigen::VectorXd& filter_state,
        Eigen::MatrixXd& filter_covariance);

    void forceAmbiguityReset(uint8_t satellite_prn);
    void forceFullReset();

    CycleSlipDetector& getDetector();
    CycleSlipRepairPropagator& getPropagator();
    RTKPositioningEngine& getRTKEngine();
    LAMBDAAlgorithm& getLAMBDAAlgorithm();

    bool isHealthy() const;

    struct CertificationEvidence {
        std::string requirement_id;
        std::string test_description;
        bool passed;
        double measured_value;
        double required_value;
        std::chrono::steady_clock::time_point timestamp;
    };
    std::vector<CertificationEvidence> generateCertificationEvidence() const;

private:
    class Impl;
    std::unique_ptr<Impl> pImpl_;
};

} // namespace rtk
} // namespace sensors
} // namespace autopilot

#endif // RTK_AMBIGUITY_RESOLUTION_H
