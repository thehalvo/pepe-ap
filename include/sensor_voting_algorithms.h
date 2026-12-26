#ifndef SENSOR_VOTING_ALGORITHMS_H
#define SENSOR_VOTING_ALGORITHMS_H

#include "ap_types.h"
#include "sensor_redundancy.h"
#include "certification.h"
#include <vector>
#include <unordered_map>
#include <functional>
#include <memory>
#include <cmath>
#include <optional>

namespace ap {

/**
 * @brief Sophisticated voting algorithms for sensor redundancy management
 * 
 * Implements formal voting algorithms for safety-critical sensor systems
 * including simplex, duplex, triplex, and quadruplex configurations.
 * Compliant with DO-178C DAL A requirements for fault detection and isolation.
 * 
 * Reference: DO-178C Section 6.3.4f - Software verification of partitioning
 * Reference: ARP4754A - Guidelines for Development of Civil Aircraft Systems
 * 
 * DAL: A (catastrophic failure condition)
 */
class SensorVotingAlgorithms {
public:
    /**
     * @brief Voting result with detailed diagnostics
     */
    struct VotingResult {
        double voted_value;                    // Final voted/selected value
        double confidence;                     // Confidence in result (0.0-1.0)
        std::vector<std::string> valid_sensors; // Sensors that contributed
        std::vector<std::string> rejected_sensors; // Sensors that were rejected
        VotingAlgorithm algorithm_used;        // Which algorithm was applied
        std::string rejection_reason;          // Why sensors were rejected
        bool degraded_mode;                   // True if in degraded operation
        bool unresolved_disagreement{false};
        double uncertainty;                   // Measurement uncertainty
        std::chrono::steady_clock::time_point voting_time;
        double voting_duration_us;            // Time to compute vote
        
        VotingResult() : voted_value(0.0), confidence(0.0), 
                        degraded_mode(false), uncertainty(0.0),
                        voting_duration_us(0.0) {}
    };
    
    /**
     * @brief Advanced voting configuration
     */
    struct VotingConfiguration {
        double threshold_percent;             // Threshold for outlier detection (e.g., 5%)
        double noise_factor;                  // Expected noise level multiplier
        bool enable_adaptive_thresholds;      // Adapt thresholds based on conditions
        bool enable_fault_accommodation;      // Try to accommodate faulty sensors
        double min_confidence_required;       // Minimum confidence for valid output
        int min_valid_sensors;               // Minimum sensors for valid vote
        bool enable_analytical_backup;        // Use analytical models as backup
        double time_consistency_window_ms;    // Time window for consistency check
        
        VotingConfiguration() : 
            threshold_percent(5.0),
            noise_factor(2.0),
            enable_adaptive_thresholds(true),
            enable_fault_accommodation(true),
            min_confidence_required(0.7),
            min_valid_sensors(1),
            enable_analytical_backup(true),
            time_consistency_window_ms(100.0) {}
    };
    
    /**
     * @brief Statistical metrics for voting analysis
     */
    struct VotingStatistics {
        double mean;
        double median;
        double variance;
        double standard_deviation;
        double min_value;
        double max_value;
        double spread;                       // max - min
        double trimmed_mean;                // Mean after outlier removal
        int outlier_count;
        std::vector<double> residuals;       // Difference from voted value
    };
    
    SensorVotingAlgorithms();
    ~SensorVotingAlgorithms() = default;
    
    /**
     * @brief Initialize voting algorithms with configuration
     * @param config Voting configuration
     * @return Status code
     */
    StatusCode initialize(const VotingConfiguration& config);
    
    /**
     * @brief Simple average voting (for non-critical applications)
     * @param measurements Vector of sensor measurements
     * @return Voting result
     */
    VotingResult simpleAverageVoting(const std::vector<SensorMeasurement>& measurements);
    
    /**
     * @brief Weighted average based on sensor quality/health
     * @param measurements Vector of sensor measurements
     * @return Voting result
     */
    VotingResult weightedAverageVoting(const std::vector<SensorMeasurement>& measurements);
    
    /**
     * @brief Median select voting (requires 3+ sensors)
     * @param measurements Vector of sensor measurements
     * @return Voting result
     */
    VotingResult medianSelectVoting(const std::vector<SensorMeasurement>& measurements);
    
    /**
     * @brief Formal majority voting with Byzantine fault tolerance
     * @param measurements Vector of sensor measurements
     * @return Voting result
     */
    VotingResult majorityVoting(const std::vector<SensorMeasurement>& measurements);
    
    /**
     * @brief Mid-value select for triplex systems
     * @param measurements Vector of sensor measurements (exactly 3)
     * @return Voting result
     */
    VotingResult midValueSelect(const std::vector<SensorMeasurement>& measurements);
    
    /**
     * @brief Fault-tolerant average (removes outliers before averaging)
     * @param measurements Vector of sensor measurements
     * @return Voting result
     */
    VotingResult faultTolerantAverage(const std::vector<SensorMeasurement>& measurements);
    
    /**
     * @brief Byzantine fault-tolerant voting algorithm
     * @param measurements Vector of sensor measurements
     * @return Voting result
     */
    VotingResult byzantineVoting(const std::vector<SensorMeasurement>& measurements);
    
    /**
     * @brief Kalman filter-based fusion voting
     * @param measurements Vector of sensor measurements
     * @param state_estimate Previous state estimate
     * @return Voting result
     */
    VotingResult kalmanFusionVoting(const std::vector<SensorMeasurement>& measurements,
                                   const AircraftState& state_estimate);
    
    /**
     * @brief Maximum likelihood estimation voting
     * @param measurements Vector of sensor measurements
     * @return Voting result
     */
    VotingResult maximumLikelihoodVoting(const std::vector<SensorMeasurement>& measurements);
    
    /**
     * @brief Adaptive voting that selects algorithm based on conditions
     * @param measurements Vector of sensor measurements
     * @param redundancy_level Current redundancy level
     * @return Voting result
     */
    VotingResult adaptiveVoting(const std::vector<SensorMeasurement>& measurements,
                               RedundancyLevel redundancy_level,
                               std::optional<double> absolute_tolerance = std::nullopt);

    static bool measurementsAgreeWithinTolerance(
        double first, double second, double tolerance) noexcept;

    static bool angularMeasurementsAgreeWithinTolerance(
        double first, double second, double tolerance) noexcept;
    
    /**
     * @brief Analytical model-based voting with sensor fusion
     * @param measurements Vector of sensor measurements
     * @param analytical_estimate Estimate from analytical model
     * @return Voting result
     */
    VotingResult analyticalVoting(const std::vector<SensorMeasurement>& measurements,
                                 double analytical_estimate);
    
    /**
     * @brief Two-out-of-three (2oo3) voting for safety systems
     * @param measurements Vector of sensor measurements (exactly 3)
     * @return Voting result
     */
    VotingResult twoOutOfThreeVoting(const std::vector<SensorMeasurement>& measurements);
    
    /**
     * @brief Get voting statistics for analysis
     * @param measurements Vector of sensor measurements
     * @param voted_value The voted result
     * @return Statistical metrics
     */
    VotingStatistics computeVotingStatistics(const std::vector<SensorMeasurement>& measurements,
                                            double voted_value) const;
    
    /**
     * @brief Validate voting result against safety requirements
     * @param result Voting result to validate
     * @return True if result meets safety requirements
     */
    bool validateVotingResult(const VotingResult& result) const;
    
    /**
     * @brief Get recommended voting algorithm for given redundancy
     * @param redundancy_level System redundancy level
     * @param critical_phase True if in critical flight phase
     * @return Recommended voting algorithm
     */
    VotingAlgorithm getRecommendedAlgorithm(RedundancyLevel redundancy_level,
                                           bool critical_phase = false) const;
    
    /**
     * @brief Set custom outlier detection function
     * @param detector Function that returns true if value is outlier
     */
    void setOutlierDetector(std::function<bool(double, const std::vector<double>&)> detector);
    
    /**
     * @brief Get voting performance metrics
     * @return Map of performance metric names to values
     */
    std::unordered_map<std::string, double> getPerformanceMetrics() const;
    
private:
    /**
     * @brief Detect outliers using modified Z-score method
     */
    std::vector<size_t> detectOutliers(const std::vector<SensorMeasurement>& measurements) const;
    
    /**
     * @brief Check sensor measurement consistency
     */
    bool checkConsistency(const std::vector<SensorMeasurement>& measurements) const;
    
    /**
     * @brief Calculate measurement weights based on quality
     */
    std::vector<double> calculateWeights(const std::vector<SensorMeasurement>& measurements) const;
    
    /**
     * @brief Find sensor pairs that agree within threshold
     */
    std::vector<std::pair<size_t, size_t>> findAgreementPairs(
        const std::vector<SensorMeasurement>& measurements) const;
    
    /**
     * @brief Check if values agree within threshold
     */
    bool valuesAgree(double v1, double v2, double threshold_percent) const;
    
    /**
     * @brief Calculate confidence based on sensor agreement
     */
    double calculateConfidence(const std::vector<SensorMeasurement>& valid_measurements,
                             double voted_value, VotingAlgorithm algorithm) const;
    
    /**
     * @brief Apply time consistency check
     */
    std::vector<SensorMeasurement> applyTimeConsistencyCheck(
        const std::vector<SensorMeasurement>& measurements) const;
    
    /**
     * @brief Compute measurement uncertainty
     */
    double computeUncertainty(const std::vector<SensorMeasurement>& measurements,
                            double voted_value) const;
    
    /**
     * @brief Record voting metrics for performance monitoring
     */
    void recordVotingMetrics(const VotingResult& result, 
                           const std::vector<SensorMeasurement>& measurements);
    
    // Configuration
    VotingConfiguration config_;
    
    // Custom outlier detector
    std::function<bool(double, const std::vector<double>&)> outlier_detector_;
    
    // Performance metrics
    mutable std::unordered_map<std::string, double> performance_metrics_;
    
    // Historical data for adaptive algorithms
    std::vector<VotingResult> voting_history_;
    static constexpr size_t MAX_HISTORY_SIZE = 1000;
};

/**
 * @brief Specialized voting for specific sensor types
 */
class SpecializedSensorVoting {
public:
    /**
     * @brief Air data sensor voting with pressure altitude correlation
     */
    static SensorVotingAlgorithms::VotingResult airDataVoting(
        const std::vector<SensorMeasurement>& airspeed_measurements,
        const std::vector<SensorMeasurement>& altitude_measurements);

    /**
     * @brief Attitude sensor voting with quaternion consistency
     */
    static SensorVotingAlgorithms::VotingResult attitudeVoting(
        const std::vector<SensorMeasurement>& pitch_measurements,
        const std::vector<SensorMeasurement>& roll_measurements,
        const std::vector<SensorMeasurement>& yaw_measurements);

    /**
     * @brief GPS/INS voting with position/velocity consistency
     */
    static SensorVotingAlgorithms::VotingResult navigationVoting(
        const std::vector<SensorMeasurement>& gps_measurements,
        const std::vector<SensorMeasurement>& ins_measurements);

    /**
     * @brief AoA sensor voting with stall protection priority
     */
    static SensorVotingAlgorithms::VotingResult aoaVoting(
        const std::vector<SensorMeasurement>& aoa_measurements,
        bool near_stall_condition);
};

} // namespace ap

#endif // SENSOR_VOTING_ALGORITHMS_H