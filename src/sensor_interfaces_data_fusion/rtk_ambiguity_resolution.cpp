#include "../../include/sensors/rtk_ambiguity_resolution.h"
#include <cmath>
#include <algorithm>
#include <numeric>
#include <limits>
#include <queue>
#include <map>

namespace autopilot {
namespace sensors {
namespace rtk {

//=============================================================================
// Helper Functions Implementation
//=============================================================================

double ionosphereFreePhase(double l1_phase, double l2_phase) {
    // L_IF = (f1^2 * L1 - f2^2 * L2) / (f1^2 - f2^2)
    constexpr double f1_sq = 1575.42 * 1575.42;
    constexpr double f2_sq = 1227.60 * 1227.60;
    return (f1_sq * l1_phase * GPS_L1_WAVELENGTH_M -
            f2_sq * l2_phase * GPS_L2_WAVELENGTH_M) / (f1_sq - f2_sq);
}

double ionosphereFreeCode(double l1_code, double l2_code) {
    constexpr double f1_sq = 1575.42 * 1575.42;
    constexpr double f2_sq = 1227.60 * 1227.60;
    return (f1_sq * l1_code - f2_sq * l2_code) / (f1_sq - f2_sq);
}

double wideLanePhase(double l1_phase, double l2_phase) {
    // Wide lane: L_WL = L1 - L2 (in cycles, then convert to meters)
    return (l1_phase - l2_phase) * WIDE_LANE_WAVELENGTH_M;
}

double narrowLanePhase(double l1_phase, double l2_phase) {
    // Narrow lane: L_NL = L1 + L2 (scaled appropriately)
    return (l1_phase * GPS_L1_WAVELENGTH_M + l2_phase * GPS_L2_WAVELENGTH_M) /
           (GPS_L1_WAVELENGTH_M + GPS_L2_WAVELENGTH_M) * NARROW_LANE_WAVELENGTH_M;
}

double melbourneWubbena(
    double l1_phase, double l2_phase,
    double l1_code, double l2_code) {
    // Melbourne Wubbena: MW = (L1 - L2) - (f1*P1 + f2*P2)/(f1+f2)/lambda_WL
    constexpr double f1 = 1575.42e6;
    constexpr double f2 = 1227.60e6;

    double phase_wl = (l1_phase * GPS_L1_WAVELENGTH_M -
                       l2_phase * GPS_L2_WAVELENGTH_M) /
                      WIDE_LANE_WAVELENGTH_M;
    double code_nl = (f1 * l1_code + f2 * l2_code) / (f1 + f2);  // Narrow lane code
    double code_wl_cycles = code_nl / WIDE_LANE_WAVELENGTH_M;

    return phase_wl - code_wl_cycles;
}

double geometryFreePhase(double l1_phase, double l2_phase) {
    // Geometry free: L4 = L1 * lambda1 - L2 * lambda2
    return l1_phase * GPS_L1_WAVELENGTH_M - l2_phase * GPS_L2_WAVELENGTH_M;
}

uint8_t selectReferenceSatellite(
    const std::vector<CarrierPhaseMeasurement>& measurements) {
    // Select satellite with highest elevation (best CNR typically)
    uint8_t best_prn = 0;
    double best_cnr = -1.0;

    for (const auto& meas : measurements) {
        if (meas.l1_valid && meas.l2_valid) {
            double avg_cnr = (meas.l1_cnr_db_hz + meas.l2_cnr_db_hz) / 2.0;
            if (avg_cnr > best_cnr) {
                best_cnr = avg_cnr;
                best_prn = meas.satellite_prn;
            }
        }
    }

    return best_prn;
}

std::vector<DoubleDifference> formDoubleDifferences(
    const std::vector<CarrierPhaseMeasurement>& rover_measurements,
    const std::vector<CarrierPhaseMeasurement>& base_measurements,
    uint8_t reference_prn) {

    std::vector<DoubleDifference> dds;

    // Find reference satellite measurements
    const CarrierPhaseMeasurement* rover_ref = nullptr;
    const CarrierPhaseMeasurement* base_ref = nullptr;

    for (const auto& m : rover_measurements) {
        if (m.satellite_prn == reference_prn && m.l1_valid && m.l2_valid) {
            rover_ref = &m;
            break;
        }
    }

    for (const auto& m : base_measurements) {
        if (m.satellite_prn == reference_prn && m.l1_valid && m.l2_valid) {
            base_ref = &m;
            break;
        }
    }

    if (!rover_ref || !base_ref) {
        return dds;
    }

    // Form double differences for each non reference satellite
    for (const auto& rover_m : rover_measurements) {
        if (rover_m.satellite_prn == reference_prn) continue;
        if (!rover_m.l1_valid || !rover_m.l2_valid) continue;

        // Find matching base measurement
        const CarrierPhaseMeasurement* base_m = nullptr;
        for (const auto& m : base_measurements) {
            if (m.satellite_prn == rover_m.satellite_prn && m.l1_valid && m.l2_valid) {
                base_m = &m;
                break;
            }
        }

        if (!base_m) continue;

        DoubleDifference dd;
        dd.satellite_prn = rover_m.satellite_prn;
        dd.reference_prn = reference_prn;

        // Double difference = (rover_sat - rover_ref) - (base_sat - base_ref)
        dd.dd_l1_carrier_cycles =
            (rover_m.l1_carrier_phase_cycles - rover_ref->l1_carrier_phase_cycles) -
            (base_m->l1_carrier_phase_cycles - base_ref->l1_carrier_phase_cycles);

        dd.dd_l2_carrier_cycles =
            (rover_m.l2_carrier_phase_cycles - rover_ref->l2_carrier_phase_cycles) -
            (base_m->l2_carrier_phase_cycles - base_ref->l2_carrier_phase_cycles);

        dd.dd_l1_code_m =
            (rover_m.l1_pseudorange_m - rover_ref->l1_pseudorange_m) -
            (base_m->l1_pseudorange_m - base_ref->l1_pseudorange_m);

        dd.dd_l2_code_m =
            (rover_m.l2_pseudorange_m - rover_ref->l2_pseudorange_m) -
            (base_m->l2_pseudorange_m - base_ref->l2_pseudorange_m);

        // Geometry vector (difference of unit vectors)
        Eigen::Vector3d los_sat = rover_m.satellite_position_ecef_m.normalized();
        Eigen::Vector3d los_ref = rover_ref->satellite_position_ecef_m.normalized();
        dd.geometry_vector = los_sat - los_ref;

        // Variance (simplified, elevation dependent weighting would go here)
        dd.dd_variance = 0.01;  // 1cm^2 for carrier phase

        dd.valid = true;
        dds.push_back(dd);
    }

    return dds;
}

//=============================================================================
// Cycle Slip Detector Implementation
//=============================================================================

class CycleSlipDetector::Impl {
public:
    RTKConfig config_;
    bool initialized_ = false;

    // Per satellite state for cycle slip detection
    struct SatelliteState {
        double prev_l1_phase_cycles = 0.0;
        double prev_l2_phase_cycles = 0.0;
        double prev_geometry_free = 0.0;
        double prev_melbourne_wubbena = 0.0;
        double mw_filter = 0.0;          // Filtered MW value
        int mw_count = 0;                // MW filter sample count
        uint32_t prev_l1_lock_time = 0;
        uint32_t prev_l2_lock_time = 0;
        bool has_previous = false;
        std::chrono::steady_clock::time_point last_update;
    };

    std::array<SatelliteState, 256> satellite_states_;

    double computeMWThreshold(int count) const {
        // MW threshold decreases with more samples (better filtering)
        if (count < 5) return config_.melbourne_wubbena_threshold_cycles * 2.0;
        if (count < 20) return config_.melbourne_wubbena_threshold_cycles * 1.5;
        return config_.melbourne_wubbena_threshold_cycles;
    }
};

CycleSlipDetector::CycleSlipDetector() : pImpl_(std::make_unique<Impl>()) {}

CycleSlipDetector::~CycleSlipDetector() = default;

bool CycleSlipDetector::initialize(const RTKConfig& config) {
    pImpl_->config_ = config;
    pImpl_->initialized_ = true;
    reset();
    return true;
}

std::vector<CycleSlipResult> CycleSlipDetector::detect(
    const std::vector<CarrierPhaseMeasurement>& current_measurements,
    const std::vector<CarrierPhaseMeasurement>& previous_measurements,
    double dt_seconds) {

    std::vector<CycleSlipResult> results;

    if (!pImpl_->initialized_) return results;

    for (const auto& curr : current_measurements) {
        // Find matching previous measurement
        const CarrierPhaseMeasurement* prev = nullptr;
        for (const auto& p : previous_measurements) {
            if (p.satellite_prn == curr.satellite_prn) {
                prev = &p;
                break;
            }
        }

        if (!prev) {
            // New satellite, initialize state
            resetSatellite(curr.satellite_prn);
            continue;
        }

        // Run all detection methods
        std::vector<CycleSlipResult> sat_results;

        auto lol_result = detectLossOfLock(curr, *prev);
        if (lol_result.slip_type != CycleSlipType::NONE) {
            sat_results.push_back(lol_result);
        }

        if (curr.l1_valid && curr.l2_valid && prev->l1_valid && prev->l2_valid) {
            auto gf_result = detectGeometryFree(curr, *prev);
            if (gf_result.slip_type != CycleSlipType::NONE) {
                sat_results.push_back(gf_result);
            }

            auto mw_result = detectMelbourneWubbena(curr, *prev);
            if (mw_result.slip_type != CycleSlipType::NONE) {
                sat_results.push_back(mw_result);
            }
        }

        auto td_result = detectTimeDifference(curr, *prev, dt_seconds);
        if (td_result.slip_type != CycleSlipType::NONE) {
            sat_results.push_back(td_result);
        }

        auto dop_result = detectDopplerConsistency(curr, *prev, dt_seconds);
        if (dop_result.slip_type != CycleSlipType::NONE) {
            sat_results.push_back(dop_result);
        }

        // Combine results
        if (!sat_results.empty()) {
            CycleSlipResult combined;
            combined.satellite_prn = curr.satellite_prn;
            combined.detection_time = std::chrono::steady_clock::now();

            if (sat_results.size() > 1) {
                combined.slip_type = CycleSlipType::MULTIPLE_SOURCES;
                combined.detection_confidence = 0.99;
            } else {
                combined = sat_results[0];
            }

            // Attempt to estimate slip magnitude
            repairCycleSlip(combined, curr, *prev);

            results.push_back(combined);
        }

        // Update satellite state
        auto& state = pImpl_->satellite_states_[curr.satellite_prn];
        state.prev_l1_phase_cycles = curr.l1_carrier_phase_cycles;
        state.prev_l2_phase_cycles = curr.l2_carrier_phase_cycles;
        state.prev_l1_lock_time = curr.l1_lock_time_ms;
        state.prev_l2_lock_time = curr.l2_lock_time_ms;

        if (curr.l1_valid && curr.l2_valid) {
            double gf = geometryFreePhase(curr.l1_carrier_phase_cycles,
                                          curr.l2_carrier_phase_cycles);
            state.prev_geometry_free = gf;

            double mw = melbourneWubbena(
                curr.l1_carrier_phase_cycles, curr.l2_carrier_phase_cycles,
                curr.l1_pseudorange_m, curr.l2_pseudorange_m);

            // Update MW filter
            if (state.mw_count == 0) {
                state.mw_filter = mw;
            } else {
                double alpha = 1.0 / std::min(state.mw_count + 1, 100);
                state.mw_filter = alpha * mw + (1 - alpha) * state.mw_filter;
            }
            state.prev_melbourne_wubbena = mw;
            state.mw_count++;
        }

        state.has_previous = true;
        state.last_update = std::chrono::steady_clock::now();
    }

    return results;
}

CycleSlipResult CycleSlipDetector::detectGeometryFree(
    const CarrierPhaseMeasurement& current,
    const CarrierPhaseMeasurement& previous) {

    CycleSlipResult result;
    result.satellite_prn = current.satellite_prn;
    result.slip_type = CycleSlipType::NONE;
    result.detection_confidence = 0.0;

    if (!current.l1_valid || !current.l2_valid ||
        !previous.l1_valid || !previous.l2_valid) {
        return result;
    }

    auto& state = pImpl_->satellite_states_[current.satellite_prn];
    if (!state.has_previous) {
        return result;
    }

    // Geometry free combination removes geometry but keeps ionosphere
    // L4 = L1 * lambda1 - L2 * lambda2
    // Under normal conditions, ionosphere changes slowly
    double current_gf = geometryFreePhase(
        current.l1_carrier_phase_cycles,
        current.l2_carrier_phase_cycles);

    double gf_diff = current_gf - state.prev_geometry_free;

    // Convert to L1 cycles equivalent
    double gf_diff_cycles = gf_diff / GPS_L1_WAVELENGTH_M;

    result.geometry_free_jump = std::abs(gf_diff_cycles);

    if (std::abs(gf_diff_cycles) > pImpl_->config_.geometry_free_threshold_cycles) {
        result.slip_type = CycleSlipType::GEOMETRY_FREE_DETECTED;
        result.detection_confidence = std::min(1.0,
            std::abs(gf_diff_cycles) / (pImpl_->config_.geometry_free_threshold_cycles * 3.0));
        result.detection_time = std::chrono::steady_clock::now();
    }

    return result;
}

CycleSlipResult CycleSlipDetector::detectMelbourneWubbena(
    const CarrierPhaseMeasurement& current,
    const CarrierPhaseMeasurement& previous) {

    CycleSlipResult result;
    result.satellite_prn = current.satellite_prn;
    result.slip_type = CycleSlipType::NONE;
    result.detection_confidence = 0.0;

    if (!current.l1_valid || !current.l2_valid ||
        !previous.l1_valid || !previous.l2_valid) {
        return result;
    }

    auto& state = pImpl_->satellite_states_[current.satellite_prn];
    if (state.mw_count < 2) {
        return result;
    }

    double current_mw = melbourneWubbena(
        current.l1_carrier_phase_cycles, current.l2_carrier_phase_cycles,
        current.l1_pseudorange_m, current.l2_pseudorange_m);

    // Compare with filtered MW value
    double mw_diff = std::abs(current_mw - state.mw_filter);
    double threshold = pImpl_->computeMWThreshold(state.mw_count);

    result.melbourne_wubbena_jump = mw_diff;

    if (mw_diff > threshold) {
        result.slip_type = CycleSlipType::MELBOURNE_WUBBENA_DETECTED;
        result.detection_confidence = std::min(1.0, mw_diff / (threshold * 2.0));
        result.detection_time = std::chrono::steady_clock::now();

        // MW gives wide lane ambiguity directly
        result.estimated_l1_slip_cycles = static_cast<int32_t>(
            std::round(current_mw - state.mw_filter));
    }

    return result;
}

CycleSlipResult CycleSlipDetector::detectDopplerConsistency(
    const CarrierPhaseMeasurement& current,
    const CarrierPhaseMeasurement& previous,
    double dt_seconds) {

    CycleSlipResult result;
    result.satellite_prn = current.satellite_prn;
    result.slip_type = CycleSlipType::NONE;
    result.detection_confidence = 0.0;

    if (dt_seconds <= 0 || !current.l1_valid || !previous.l1_valid) {
        return result;
    }

    // Predict phase change from Doppler
    double predicted_phase_change = (previous.l1_doppler_hz + current.l1_doppler_hz) / 2.0 * dt_seconds;

    // Actual phase change
    double actual_phase_change = current.l1_carrier_phase_cycles - previous.l1_carrier_phase_cycles;

    double diff = std::abs(actual_phase_change - predicted_phase_change);
    result.doppler_predicted_vs_actual = diff;

    if (diff > pImpl_->config_.doppler_threshold_cycles) {
        result.slip_type = CycleSlipType::DOPPLER_INCONSISTENT;
        result.detection_confidence = std::min(1.0,
            diff / (pImpl_->config_.doppler_threshold_cycles * 3.0));
        result.detection_time = std::chrono::steady_clock::now();
        result.estimated_l1_slip_cycles = static_cast<int32_t>(
            std::round(actual_phase_change - predicted_phase_change));
    }

    return result;
}

CycleSlipResult CycleSlipDetector::detectTimeDifference(
    const CarrierPhaseMeasurement& current,
    const CarrierPhaseMeasurement& previous,
    double dt_seconds) {

    CycleSlipResult result;
    result.satellite_prn = current.satellite_prn;
    result.slip_type = CycleSlipType::NONE;

    // Time difference of geometry free combination
    // Detects slips through high order time derivatives
    auto& state = pImpl_->satellite_states_[current.satellite_prn];
    if (!state.has_previous || dt_seconds <= 0) {
        return result;
    }

    // Rate of change of L1 phase
    double l1_rate = (current.l1_carrier_phase_cycles - previous.l1_carrier_phase_cycles) / dt_seconds;

    // Expected rate from range rate
    double range_rate_hz = current.l1_doppler_hz;

    double diff = std::abs(l1_rate - range_rate_hz);

    if (diff > pImpl_->config_.time_diff_threshold_cycles / dt_seconds) {
        result.slip_type = CycleSlipType::TIME_DIFFERENCE_DETECTED;
        result.detection_confidence = std::min(1.0,
            diff * dt_seconds / (pImpl_->config_.time_diff_threshold_cycles * 2.0));
        result.detection_time = std::chrono::steady_clock::now();
    }

    return result;
}

CycleSlipResult CycleSlipDetector::detectLossOfLock(
    const CarrierPhaseMeasurement& current,
    const CarrierPhaseMeasurement& previous) {

    CycleSlipResult result;
    result.satellite_prn = current.satellite_prn;
    result.slip_type = CycleSlipType::NONE;

    // Check for lock time reset (indicates loss of lock)
    if (current.l1_lock_time_ms < previous.l1_lock_time_ms ||
        current.l2_lock_time_ms < previous.l2_lock_time_ms) {
        result.slip_type = CycleSlipType::LOSS_OF_LOCK;
        result.detection_confidence = 1.0;
        result.detection_time = std::chrono::steady_clock::now();
    }

    // Check for lock time below minimum threshold
    if (current.l1_lock_time_ms < pImpl_->config_.min_lock_time_ms ||
        current.l2_lock_time_ms < pImpl_->config_.min_lock_time_ms) {
        result.slip_type = CycleSlipType::LOSS_OF_LOCK;
        result.detection_confidence = 0.8;
        result.detection_time = std::chrono::steady_clock::now();
    }

    return result;
}

bool CycleSlipDetector::repairCycleSlip(
    CycleSlipResult& slip,
    const CarrierPhaseMeasurement& current,
    const CarrierPhaseMeasurement& previous) {

    if (slip.slip_type == CycleSlipType::NONE) {
        return true;
    }

    // Use Melbourne Wubbena for wide lane ambiguity
    if (current.l1_valid && current.l2_valid &&
        previous.l1_valid && previous.l2_valid) {

        double prev_mw = melbourneWubbena(
            previous.l1_carrier_phase_cycles, previous.l2_carrier_phase_cycles,
            previous.l1_pseudorange_m, previous.l2_pseudorange_m);

        double curr_mw = melbourneWubbena(
            current.l1_carrier_phase_cycles, current.l2_carrier_phase_cycles,
            current.l1_pseudorange_m, current.l2_pseudorange_m);

        // Wide lane slip (N1 - N2)
        int32_t wl_slip = static_cast<int32_t>(std::round(curr_mw - prev_mw));

        // Geometry free gives ionosphere change which should be small
        double prev_gf = geometryFreePhase(
            previous.l1_carrier_phase_cycles, previous.l2_carrier_phase_cycles);
        double curr_gf = geometryFreePhase(
            current.l1_carrier_phase_cycles, current.l2_carrier_phase_cycles);

        // L1 - (f1/f2)^2 * L2 slip
        double gf_slip_m = curr_gf - prev_gf;

        // Solve for individual L1 and L2 slips
        // N1 - N2 = wl_slip (wide lane)
        // lambda1*N1 - lambda2*N2 = gf_slip (geometry free)

        // Solving system:
        // N1 = (gf_slip + lambda2 * wl_slip) / (lambda1 - lambda2)
        // N2 = N1 - wl_slip

        double delta_lambda = GPS_L1_WAVELENGTH_M - GPS_L2_WAVELENGTH_M;
        double n1_est = (gf_slip_m + GPS_L2_WAVELENGTH_M * wl_slip) / delta_lambda;

        slip.estimated_l1_slip_cycles = static_cast<int32_t>(std::round(n1_est));
        slip.estimated_l2_slip_cycles = slip.estimated_l1_slip_cycles - wl_slip;

        return true;
    }

    return false;
}

void CycleSlipDetector::resetSatellite(uint8_t prn) {
    auto& state = pImpl_->satellite_states_[prn];
    state = Impl::SatelliteState();
}

void CycleSlipDetector::reset() {
    for (auto& state : pImpl_->satellite_states_) {
        state = Impl::SatelliteState();
    }
}

bool CycleSlipDetector::isHealthy() const {
    return pImpl_->initialized_;
}

//=============================================================================
// LAMBDA Algorithm Implementation
//=============================================================================

class LAMBDAAlgorithm::Impl {
public:
    RTKConfig config_;
    bool initialized_ = false;
    ProcessingStats stats_{};

    void recordResolution(LAMBDAResult& result, std::chrono::steady_clock::time_point start) {
        result.processing_time = std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now() - start);
        const double elapsed_ms = result.processing_time.count() / 1000.0;
        ++stats_.total_resolutions;
        stats_.average_processing_time_ms +=
            (elapsed_ms - stats_.average_processing_time_ms) / stats_.total_resolutions;
        stats_.success_rate =
            static_cast<double>(stats_.successful_fixes) / stats_.total_resolutions;
    }

    // LTDL decomposition with integer Gauss transforms
    void ltdl(const Eigen::MatrixXd& Q, Eigen::MatrixXd& L, Eigen::VectorXd& D) {
        int n = Q.rows();
        L = Eigen::MatrixXd::Identity(n, n);
        D = Eigen::VectorXd::Zero(n);

        Eigen::MatrixXd Q_work = Q;

        for (int i = n - 1; i >= 0; --i) {
            D(i) = Q_work(i, i);
            if (D(i) <= 0) {
                D(i) = 1e-10;  // Regularization for numerical stability
            }
            L.block(0, i, i, 1) = Q_work.block(0, i, i, 1) / D(i);

            for (int j = 0; j < i; ++j) {
                Q_work.block(0, j, j + 1, 1) -= L(j, i) * Q_work.block(0, i, j + 1, 1);
            }
        }

        L.transposeInPlace();
    }

    // Gauss transform to reduce off-diagonal elements
    void reduction(Eigen::MatrixXd& L, Eigen::VectorXd& D, Eigen::MatrixXi& Z,
                   Eigen::VectorXd& z_hat) {
        int n = L.rows();
        int k = n - 2;
        int sw = 0;

        while (k >= 0) {
            int k1 = k + 1;
            if (sw == 0) {
                // Integer Gauss transform
                for (int i = k1; i < n; ++i) {
                    double mu = std::round(L(i, k));
                    if (std::abs(mu) > 0) {
                        L.col(k).segment(i, n - i) -= mu * L.col(i).segment(i, n - i);
                        Z.col(k) -= static_cast<int>(mu) * Z.col(i);
                        z_hat(k) -= mu * z_hat(i);
                    }
                }
            }

            // Check if permutation needed
            double delta = D(k) + L(k1, k) * L(k1, k) * D(k1);
            if (delta < D(k1)) {
                // Permutation
                double lambda_k = D(k1) * L(k1, k) / delta;
                double eta = D(k) / delta;
                D(k) = eta * D(k1);
                D(k1) = delta;

                Eigen::VectorXd L_k = L.col(k).segment(k1 + 1, n - k1 - 1);
                Eigen::VectorXd L_k1 = L.col(k1).segment(k1 + 1, n - k1 - 1);

                L.col(k).segment(k1 + 1, n - k1 - 1) =
                    L_k1 - L(k1, k) * L_k;
                L.col(k1).segment(k1 + 1, n - k1 - 1) =
                    lambda_k * L.col(k).segment(k1 + 1, n - k1 - 1) + eta * L_k;

                L(k1, k) = lambda_k;

                // Swap columns in Z
                Z.col(k).swap(Z.col(k1));
                std::swap(z_hat(k), z_hat(k1));

                if (k < n - 2) {
                    sw = 1;
                }
                k = std::min(k + 1, n - 2);
            } else {
                sw = 0;
                k--;
            }
        }
    }

    // Search for integer candidates using modified Schnorr Euchner enumeration
    void search(const Eigen::VectorXd& z_hat, const Eigen::MatrixXd& L,
                const Eigen::VectorXd& D, int max_candidates,
                std::vector<AmbiguityCandidate>& candidates) {

        int n = z_hat.size();

        // Initialize search
        Eigen::VectorXd dist = Eigen::VectorXd::Zero(n);
        Eigen::VectorXd z_cond = z_hat;
        Eigen::VectorXi z_int = Eigen::VectorXi::Zero(n);
        Eigen::VectorXi step = Eigen::VectorXi::Ones(n);

        double chi2 = std::numeric_limits<double>::max();

        // Start from last ambiguity
        int k = n - 1;
        z_int(k) = static_cast<int>(std::round(z_cond(k)));
        double y = z_cond(k) - z_int(k);
        step(k) = (y > 0) ? 1 : -1;

        int count = 0;
        int max_iterations = 1000000;  // Prevent infinite loops

        while (count < max_iterations) {
            count++;

            double new_dist = dist(k) + y * y / D(k);

            if (new_dist < chi2) {
                if (k > 0) {
                    // Move down
                    k--;
                    dist(k) = new_dist;
                    z_cond(k) = z_hat(k);
                    for (int j = k + 1; j < n; ++j) {
                        z_cond(k) -= L(j, k) * (z_int(j) - z_hat(j));
                    }
                    z_int(k) = static_cast<int>(std::round(z_cond(k)));
                    y = z_cond(k) - z_int(k);
                    step(k) = (y > 0) ? 1 : -1;
                } else {
                    // Found a candidate
                    AmbiguityCandidate cand;
                    cand.ambiguities = z_int;
                    cand.squared_residual = new_dist;
                    candidates.push_back(cand);

                    // Update search bound
                    if (static_cast<int>(candidates.size()) >= max_candidates) {
                        std::sort(candidates.begin(), candidates.end(),
                            [](const AmbiguityCandidate& a, const AmbiguityCandidate& b) {
                                return a.squared_residual < b.squared_residual;
                            });
                        candidates.resize(max_candidates);
                        chi2 = candidates.back().squared_residual;
                    }

                    // Try next integer at level 0
                    z_int(k) += step(k);
                    y = z_cond(k) - z_int(k);
                    step(k) = -step(k) - ((step(k) > 0) ? 1 : -1);
                }
            } else {
                // Move up
                if (k == n - 1) {
                    break;  // Search complete
                }
                k++;
                z_int(k) += step(k);
                y = z_cond(k) - z_int(k);
                step(k) = -step(k) - ((step(k) > 0) ? 1 : -1);
            }
        }

        // Sort final candidates
        std::sort(candidates.begin(), candidates.end(),
            [](const AmbiguityCandidate& a, const AmbiguityCandidate& b) {
                return a.squared_residual < b.squared_residual;
            });
    }
};

LAMBDAAlgorithm::LAMBDAAlgorithm() : pImpl_(std::make_unique<Impl>()) {}

LAMBDAAlgorithm::~LAMBDAAlgorithm() = default;

bool LAMBDAAlgorithm::initialize(const RTKConfig& config) {
    pImpl_->config_ = config;
    pImpl_->initialized_ = true;
    pImpl_->stats_ = ProcessingStats{};
    return true;
}

bool LAMBDAAlgorithm::decorrelate(
    const Eigen::MatrixXd& Q_float,
    Eigen::MatrixXd& L,
    Eigen::MatrixXd& D_mat,
    Eigen::MatrixXi& Z) {

    int n = Q_float.rows();

    // Initialize Z transformation matrix to identity
    Z = Eigen::MatrixXi::Identity(n, n);

    // LTDL decomposition
    Eigen::VectorXd D;
    pImpl_->ltdl(Q_float, L, D);

    // Apply decorrelation (placeholder z_hat for interface)
    Eigen::VectorXd z_dummy = Eigen::VectorXd::Zero(n);
    pImpl_->reduction(L, D, Z, z_dummy);

    D_mat = D.asDiagonal();

    return true;
}

std::vector<AmbiguityCandidate> LAMBDAAlgorithm::searchIntegers(
    const Eigen::VectorXd& z_float,
    const Eigen::MatrixXd& L,
    const Eigen::VectorXd& D,
    int max_candidates) {

    std::vector<AmbiguityCandidate> candidates;
    pImpl_->search(z_float, L, D, max_candidates, candidates);
    return candidates;
}

void LAMBDAAlgorithm::inverseTransform(
    std::vector<AmbiguityCandidate>& candidates,
    const Eigen::MatrixXi& Z) {

    // Z^-T * z gives original ambiguities
    Eigen::MatrixXd Z_double = Z.cast<double>();
    Eigen::MatrixXd Z_inv_T = Z_double.inverse().transpose();

    for (auto& cand : candidates) {
        Eigen::VectorXd orig = Z_inv_T * cand.ambiguities.cast<double>();
        for (int i = 0; i < orig.size(); ++i) {
            cand.ambiguities(i) = static_cast<int>(std::round(orig(i)));
        }
    }
}

bool LAMBDAAlgorithm::validateSolution(
    const AmbiguityCandidate& best,
    const AmbiguityCandidate& second_best,
    double& ratio_test_value) {

    if (second_best.squared_residual < 1e-10) {
        ratio_test_value = std::numeric_limits<double>::max();
        return true;
    }

    ratio_test_value = second_best.squared_residual / best.squared_residual;
    return ratio_test_value >= pImpl_->config_.ratio_test_threshold;
}

double LAMBDAAlgorithm::computeSuccessRate(
    const Eigen::VectorXd& float_ambiguities,
    const Eigen::MatrixXd& float_covariance) {

    // Bootstrapping success rate estimation
    // P_s = prod_i P(z_i = round(z_hat_i | z_{i+1},...,z_n fixed))

    int n = float_ambiguities.size();
    if (n == 0) return 0.0;

    // LTDL decomposition
    Eigen::MatrixXd L;
    Eigen::VectorXd D;
    pImpl_->ltdl(float_covariance, L, D);

    double success_rate = 1.0;

    for (int i = 0; i < n; ++i) {
        // Conditional variance of ambiguity i
        double cond_var = D(i);
        if (cond_var <= 0) cond_var = 1e-10;

        double sigma = std::sqrt(cond_var);

        // Probability that rounding is correct
        // P = 2 * Phi(0.5/sigma) - 1
        // where Phi is standard normal CDF

        double x = 0.5 / sigma;
        double p = std::erf(x / std::sqrt(2.0));  // Approximation

        success_rate *= p;
    }

    return success_rate;
}

LAMBDAResult LAMBDAAlgorithm::resolve(
    const Eigen::VectorXd& float_ambiguities,
    const Eigen::MatrixXd& float_covariance,
    const std::vector<DoubleDifference>& observations,
    const Eigen::Vector3d& approximate_position) {

    auto start_time = std::chrono::steady_clock::now();

    LAMBDAResult result;
    result.float_ambiguities = float_ambiguities;
    result.float_covariance = float_covariance;
    result.status = RTKSolutionStatus::FLOAT_SOLUTION;

    int n = float_ambiguities.size();
    if (n == 0) {
        result.status = RTKSolutionStatus::NO_SOLUTION;
        pImpl_->recordResolution(result, start_time);
        return result;
    }

    // Step 1: Decorrelation
    Eigen::MatrixXd L, D_mat;
    Eigen::MatrixXi Z;
    if (!decorrelate(float_covariance, L, D_mat, Z)) {
        pImpl_->recordResolution(result, start_time);
        return result;
    }

    // Transform float ambiguities
    Eigen::VectorXd z_float = Z.transpose().cast<double>() * float_ambiguities;
    Eigen::VectorXd D = D_mat.diagonal();

    // Step 2: Integer search
    auto candidates = searchIntegers(z_float, L, D, pImpl_->config_.max_candidates);

    if (candidates.size() < 2) {
        pImpl_->recordResolution(result, start_time);
        return result;
    }

    // Step 3: Inverse transform
    inverseTransform(candidates, Z);

    Eigen::LDLT<Eigen::MatrixXd> covariance_factorization(float_covariance);
    for (auto& candidate : candidates) {
        Eigen::VectorXd difference =
            candidate.ambiguities.cast<double>() - float_ambiguities;
        Eigen::VectorXd weighted_difference = covariance_factorization.solve(difference);
        candidate.squared_residual = difference.dot(weighted_difference);
    }

    std::sort(candidates.begin(), candidates.end(),
        [](const AmbiguityCandidate& first, const AmbiguityCandidate& second) {
            return first.squared_residual < second.squared_residual;
        });

    result.candidates = candidates;

    // Step 4: Validation
    double ratio;
    bool validated = validateSolution(candidates[0], candidates[1], ratio);
    result.ratio_test_value = ratio;

    // Compute success rate
    result.bootstrapping_success_rate = computeSuccessRate(float_ambiguities, float_covariance);
    result.success_rate = result.bootstrapping_success_rate;

    if (validated && result.success_rate >= pImpl_->config_.success_rate_threshold) {
        result.fixed_ambiguities = candidates[0].ambiguities;
        result.status = RTKSolutionStatus::VALIDATED_FIXED;
        pImpl_->stats_.successful_fixes++;

        // Compute fixed position
        computeFixedPosition(result.fixed_ambiguities, observations,
                           approximate_position, result.position_ecef_m,
                           result.position_covariance);
    } else if (validated) {
        result.fixed_ambiguities = candidates[0].ambiguities;
        result.status = RTKSolutionStatus::FIXED_SOLUTION;
        pImpl_->stats_.successful_fixes++;

        computeFixedPosition(result.fixed_ambiguities, observations,
                           approximate_position, result.position_ecef_m,
                           result.position_covariance);
    }

    pImpl_->recordResolution(result, start_time);
    return result;
}

bool LAMBDAAlgorithm::computeFixedPosition(
    const Eigen::VectorXi& fixed_ambiguities,
    const std::vector<DoubleDifference>& observations,
    const Eigen::Vector3d& approximate_position,
    Eigen::Vector3d& fixed_position,
    Eigen::Matrix3d& position_covariance) {

    if (observations.empty()) {
        return false;
    }

    int num_obs = observations.size();
    Eigen::MatrixXd H(num_obs, 3);
    Eigen::VectorXd y(num_obs);
    Eigen::MatrixXd R = Eigen::MatrixXd::Identity(num_obs, num_obs);

    for (int i = 0; i < num_obs; ++i) {
        const auto& dd = observations[i];

        // Design matrix row (geometry vector)
        H.row(i) = dd.geometry_vector.transpose();

        // Observation residual (DD carrier phase - DD ambiguity)
        double dd_range_m = dd.dd_l1_carrier_cycles * GPS_L1_WAVELENGTH_M -
                           fixed_ambiguities(i) * GPS_L1_WAVELENGTH_M;
        y(i) = dd_range_m;

        // Measurement weight
        R(i, i) = dd.dd_variance;
    }

    // Least squares solution
    Eigen::MatrixXd HTR_inv = H.transpose() * R.inverse();
    Eigen::MatrixXd N = HTR_inv * H;

    if (N.determinant() < 1e-10) {
        return false;
    }

    Eigen::MatrixXd N_inv = N.inverse();
    Eigen::Vector3d delta_x = N_inv * HTR_inv * y;

    fixed_position = approximate_position + delta_x;
    position_covariance = N_inv;

    return true;
}

LAMBDAResult LAMBDAAlgorithm::resolvePartial(
    const Eigen::VectorXd& float_ambiguities,
    const Eigen::MatrixXd& float_covariance,
    const std::vector<IntegerConstraint>& constraints) {

    const auto start_time = std::chrono::steady_clock::now();
    LAMBDAResult result;
    result.float_ambiguities = float_ambiguities;
    result.float_covariance = float_covariance;

    // Identify free and constrained indices
    std::vector<int> free_indices;
    std::vector<int> fixed_indices;
    Eigen::VectorXi known_values = Eigen::VectorXi::Zero(float_ambiguities.size());

    for (int i = 0; i < static_cast<int>(float_ambiguities.size()); ++i) {
        bool is_fixed = false;
        for (const auto& c : constraints) {
            if (c.ambiguity_index == i && c.type == ConstraintType::FIXED_INTEGER) {
                fixed_indices.push_back(i);
                known_values(i) = c.fixed_value;
                is_fixed = true;
                break;
            }
        }
        if (!is_fixed) {
            free_indices.push_back(i);
        }
    }

    if (free_indices.empty()) {
        // All ambiguities are fixed
        result.fixed_ambiguities = known_values;
        if (known_values.size() != 0) {
            result.status = RTKSolutionStatus::VALIDATED_FIXED;
        }
        result.processing_time = std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now() - start_time);
        return result;
    }

    // Extract submatrices for free ambiguities
    int n_free = free_indices.size();
    Eigen::VectorXd free_float(n_free);
    Eigen::MatrixXd free_cov(n_free, n_free);

    for (int i = 0; i < n_free; ++i) {
        free_float(i) = float_ambiguities(free_indices[i]);
        for (int j = 0; j < n_free; ++j) {
            free_cov(i, j) = float_covariance(free_indices[i], free_indices[j]);
        }
    }

    // Condition on fixed ambiguities
    if (!fixed_indices.empty()) {
        int n_fixed = fixed_indices.size();
        Eigen::MatrixXd Q_ab(n_free, n_fixed);
        Eigen::MatrixXd Q_bb(n_fixed, n_fixed);
        Eigen::VectorXd fixed_float(n_fixed);
        Eigen::VectorXi fixed_int(n_fixed);

        for (int i = 0; i < n_fixed; ++i) {
            fixed_float(i) = float_ambiguities(fixed_indices[i]);
            fixed_int(i) = known_values(fixed_indices[i]);
            for (int j = 0; j < n_free; ++j) {
                Q_ab(j, i) = float_covariance(free_indices[j], fixed_indices[i]);
            }
            for (int j = 0; j < n_fixed; ++j) {
                Q_bb(i, j) = float_covariance(fixed_indices[i], fixed_indices[j]);
            }
        }

        // Conditional distribution
        Eigen::MatrixXd Q_bb_inv = Q_bb.inverse();
        free_float -= Q_ab * Q_bb_inv * (fixed_float - fixed_int.cast<double>());
        free_cov -= Q_ab * Q_bb_inv * Q_ab.transpose();
    }

    // Resolve free ambiguities
    std::vector<DoubleDifference> empty_obs;
    auto partial_result = resolve(free_float, free_cov, empty_obs, Eigen::Vector3d::Zero());

    // Combine results
    result.fixed_ambiguities = known_values;
    if (partial_result.status == RTKSolutionStatus::VALIDATED_FIXED ||
        partial_result.status == RTKSolutionStatus::FIXED_SOLUTION) {

        for (int i = 0; i < n_free; ++i) {
            result.fixed_ambiguities(free_indices[i]) = partial_result.fixed_ambiguities(i);
        }

        result.status = RTKSolutionStatus::PARTIAL_FIXED;
        pImpl_->stats_.partial_fixes++;
    } else {
        result.status = partial_result.status;
    }

    result.ratio_test_value = partial_result.ratio_test_value;
    result.success_rate = partial_result.success_rate;
    result.bootstrapping_success_rate = partial_result.bootstrapping_success_rate;
    result.processing_time = std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now() - start_time);

    return result;
}

LAMBDAAlgorithm::ProcessingStats LAMBDAAlgorithm::getStatistics() const {
    return pImpl_->stats_;
}

void LAMBDAAlgorithm::reset() {
    pImpl_->stats_ = ProcessingStats{};
}

//=============================================================================
// Integer Constraint Solver Implementation
//=============================================================================

class IntegerConstraintSolver::Impl {
public:
    RTKConfig config_;
    bool initialized_ = false;
    std::vector<IntegerConstraint> constraints_;
};

IntegerConstraintSolver::IntegerConstraintSolver() : pImpl_(std::make_unique<Impl>()) {}

IntegerConstraintSolver::~IntegerConstraintSolver() = default;

bool IntegerConstraintSolver::initialize(const RTKConfig& config) {
    pImpl_->config_ = config;
    pImpl_->initialized_ = true;
    pImpl_->constraints_.clear();
    return true;
}

bool IntegerConstraintSolver::solve(
    const Eigen::VectorXd& float_solution,
    const Eigen::MatrixXd& covariance,
    const std::vector<IntegerConstraint>& constraints,
    Eigen::VectorXi& integer_solution,
    double& residual) {

    int n = float_solution.size();
    integer_solution = Eigen::VectorXi::Zero(n);
    residual = 0.0;

    // Apply fixed constraints first
    std::vector<bool> is_fixed(n, false);
    for (const auto& c : constraints) {
        if (c.ambiguity_index >= 0 && c.ambiguity_index < n) {
            if (c.type == ConstraintType::FIXED_INTEGER) {
                integer_solution(c.ambiguity_index) = c.fixed_value;
                is_fixed[c.ambiguity_index] = true;
            }
        }
    }

    // For unconstrained variables, use rounding with conditional updates
    Eigen::VectorXd conditional = float_solution;

    // Update conditional estimates based on fixed values
    for (int i = 0; i < n; ++i) {
        if (is_fixed[i]) {
            double diff = integer_solution(i) - float_solution(i);
            for (int j = 0; j < n; ++j) {
                if (!is_fixed[j] && covariance(i, i) > 1e-10) {
                    conditional(j) += covariance(j, i) / covariance(i, i) * diff;
                }
            }
        }
    }

    // Round remaining ambiguities with bounded constraints
    for (int i = 0; i < n; ++i) {
        if (!is_fixed[i]) {
            int rounded = static_cast<int>(std::round(conditional(i)));

            // Apply bounds
            for (const auto& c : constraints) {
                if (c.ambiguity_index == i && c.type == ConstraintType::BOUNDED) {
                    rounded = std::max(c.lower_bound, std::min(c.upper_bound, rounded));
                }
            }

            integer_solution(i) = rounded;
        }
    }

    // Compute residual
    Eigen::VectorXd diff = integer_solution.cast<double>() - float_solution;
    Eigen::MatrixXd cov_inv = covariance.inverse();
    residual = diff.transpose() * cov_inv * diff;

    return true;
}

void IntegerConstraintSolver::addConstraint(const IntegerConstraint& constraint) {
    // Check if constraint already exists for this index
    for (auto& c : pImpl_->constraints_) {
        if (c.ambiguity_index == constraint.ambiguity_index) {
            c = constraint;
            return;
        }
    }
    pImpl_->constraints_.push_back(constraint);
}

void IntegerConstraintSolver::removeConstraint(int ambiguity_index) {
    pImpl_->constraints_.erase(
        std::remove_if(pImpl_->constraints_.begin(), pImpl_->constraints_.end(),
            [ambiguity_index](const IntegerConstraint& c) {
                return c.ambiguity_index == ambiguity_index;
            }),
        pImpl_->constraints_.end());
}

void IntegerConstraintSolver::clearConstraints() {
    pImpl_->constraints_.clear();
}

void IntegerConstraintSolver::propagateConstraints(
    const Eigen::MatrixXd& state_transition) {

    // For fixed integer constraints, they remain valid if the state transition
    // does not affect the ambiguity states (which is typically the case)
    // No action needed for typical INS/GPS integration
}

bool IntegerConstraintSolver::checkConsistency(
    const Eigen::VectorXd& float_solution,
    const std::vector<IntegerConstraint>& constraints,
    double threshold) {

    for (const auto& c : constraints) {
        if (c.ambiguity_index >= 0 &&
            c.ambiguity_index < static_cast<int>(float_solution.size())) {

            if (c.type == ConstraintType::FIXED_INTEGER) {
                double diff = std::abs(float_solution(c.ambiguity_index) - c.fixed_value);
                if (diff > threshold) {
                    return false;  // Constraint violated
                }
            }
        }
    }
    return true;
}

std::vector<IntegerConstraint> IntegerConstraintSolver::getConstraints() const {
    return pImpl_->constraints_;
}

//=============================================================================
// RTK Positioning Engine Implementation
//=============================================================================

class RTKPositioningEngine::Impl {
public:
    RTKConfig config_;
    bool initialized_ = false;

    CycleSlipDetector slip_detector_;
    LAMBDAAlgorithm lambda_algorithm_;
    IntegerConstraintSolver constraint_solver_;

    RTKSolutionStatus current_status_ = RTKSolutionStatus::NO_SOLUTION;
    Eigen::VectorXi current_fixed_ambiguities_;
    std::chrono::steady_clock::time_point last_fix_time_;
    double cumulative_success_rate_ = 0.0;
    int fix_count_ = 0;

    std::vector<CarrierPhaseMeasurement> previous_measurements_;

    // Evidence collection
    std::vector<RTKPositioningEngine::CertificationEvidence> evidence_;

    void recordTiming(LAMBDAResult& result, std::chrono::steady_clock::time_point start) {
        const auto end = std::chrono::steady_clock::now();
        result.processing_time = std::chrono::duration_cast<std::chrono::microseconds>(end - start);
        const double elapsed_ms = result.processing_time.count() / 1000.0;
        evidence_.push_back({"PR-FCC-01", "RTK processing time within cycle limit",
                             elapsed_ms <= RTKConfig::MAX_PROCESSING_TIME_MS, elapsed_ms,
                             RTKConfig::MAX_PROCESSING_TIME_MS, end});
    }
};

RTKPositioningEngine::RTKPositioningEngine() : pImpl_(std::make_unique<Impl>()) {}

RTKPositioningEngine::~RTKPositioningEngine() = default;

bool RTKPositioningEngine::initialize(const RTKConfig& config) {
    pImpl_->config_ = config;
    pImpl_->initialized_ = true;
    pImpl_->current_status_ = RTKSolutionStatus::NO_SOLUTION;
    pImpl_->fix_count_ = 0;
    pImpl_->cumulative_success_rate_ = 0.0;

    bool success = true;
    success &= pImpl_->slip_detector_.initialize(config);
    success &= pImpl_->lambda_algorithm_.initialize(config);
    success &= pImpl_->constraint_solver_.initialize(config);

    return success;
}

LAMBDAResult RTKPositioningEngine::process(
    const std::vector<CarrierPhaseMeasurement>& rover_measurements,
    const std::vector<CarrierPhaseMeasurement>& base_measurements,
    const Eigen::Vector3d& base_position_ecef) {

    LAMBDAResult result;
    result.status = RTKSolutionStatus::NO_SOLUTION;

    if (!pImpl_->initialized_) {
        return result;
    }

    auto start_time = std::chrono::steady_clock::now();

    // Detect cycle slips
    double dt = 0.1;  // Assume 10Hz for now
    bool cycle_slip_detected = false;
    if (!pImpl_->previous_measurements_.empty()) {
        auto slips = pImpl_->slip_detector_.detect(
            rover_measurements, pImpl_->previous_measurements_, dt);

        // Reset constraints for satellites with cycle slips
        for (const auto& slip : slips) {
            if (slip.slip_type != CycleSlipType::NONE) {
                cycle_slip_detected = true;
                pImpl_->constraint_solver_.removeConstraint(slip.satellite_prn);
            }
        }
    }

    // Select reference satellite
    uint8_t ref_prn = selectReferenceSatellite(rover_measurements);
    if (ref_prn == 0) {
        pImpl_->previous_measurements_ = rover_measurements;
        pImpl_->recordTiming(result, start_time);
        return result;
    }

    // Form double differences
    auto dds = formDoubleDifferences(rover_measurements, base_measurements, ref_prn);
    if (dds.size() < 4) {
        pImpl_->previous_measurements_ = rover_measurements;
        pImpl_->recordTiming(result, start_time);
        return result;
    }

    // Build float solution from double differences
    int n_amb = dds.size();
    Eigen::VectorXd float_amb(n_amb);
    Eigen::MatrixXd float_cov = Eigen::MatrixXd::Identity(n_amb, n_amb) * 0.01;

    for (int i = 0; i < n_amb; ++i) {
        // Float ambiguity from DD code/phase difference
        double dd_code_cycles = dds[i].dd_l1_code_m / GPS_L1_WAVELENGTH_M;
        float_amb(i) = dds[i].dd_l1_carrier_cycles - dd_code_cycles;
    }


    // Approximate rover position from code
    Eigen::Vector3d approx_pos = base_position_ecef;
    for (const auto& m : rover_measurements) {
        if (m.l1_valid) {
            approx_pos = m.satellite_position_ecef_m -
                        m.satellite_position_ecef_m.normalized() * m.l1_pseudorange_m;
            break;
        }
    }

    auto constraints = pImpl_->constraint_solver_.getConstraints();
    if (!constraints.empty() && !cycle_slip_detected) {
        result = pImpl_->lambda_algorithm_.resolvePartial(
            float_amb, float_cov, constraints);
    } else {
        result = pImpl_->lambda_algorithm_.resolve(
            float_amb, float_cov, dds, approx_pos);
    }

    // Update state
    if (result.status == RTKSolutionStatus::VALIDATED_FIXED ||
        result.status == RTKSolutionStatus::FIXED_SOLUTION ||
        result.status == RTKSolutionStatus::PARTIAL_FIXED) {

        pImpl_->current_status_ = result.status;
        pImpl_->current_fixed_ambiguities_ = result.fixed_ambiguities;
        pImpl_->last_fix_time_ = std::chrono::steady_clock::now();
        if (result.status != RTKSolutionStatus::PARTIAL_FIXED) {
            pImpl_->fix_count_++;
            pImpl_->cumulative_success_rate_ =
                (pImpl_->cumulative_success_rate_ * (pImpl_->fix_count_ - 1) +
                 result.success_rate) / pImpl_->fix_count_;
        }

        // Add constraints for fixed ambiguities
        for (int i = 0; i < result.fixed_ambiguities.size(); ++i) {
            IntegerConstraint c;
            c.ambiguity_index = i;
            c.type = ConstraintType::FIXED_INTEGER;
            c.fixed_value = result.fixed_ambiguities(i);
            pImpl_->constraint_solver_.addConstraint(c);
        }
    } else {
        pImpl_->current_status_ = RTKSolutionStatus::FLOAT_SOLUTION;
    }

    pImpl_->previous_measurements_ = rover_measurements;
    pImpl_->recordTiming(result, start_time);
    return result;
}

LAMBDAResult RTKPositioningEngine::processWithFloatSolution(
    const Eigen::VectorXd& float_ambiguities,
    const Eigen::MatrixXd& float_covariance,
    const std::vector<CarrierPhaseMeasurement>& rover_measurements,
    const std::vector<CarrierPhaseMeasurement>& base_measurements,
    const Eigen::Vector3d& base_position_ecef) {

    LAMBDAResult result;

    if (!pImpl_->initialized_) {
        result.status = RTKSolutionStatus::NO_SOLUTION;
        return result;
    }

    const auto start_time = std::chrono::steady_clock::now();
    // Form double differences for position computation
    uint8_t ref_prn = selectReferenceSatellite(rover_measurements);
    auto dds = formDoubleDifferences(rover_measurements, base_measurements, ref_prn);

    // Use existing constraints if available
    auto constraints = pImpl_->constraint_solver_.getConstraints();

    if (!constraints.empty()) {
        // Partial resolution with constraints
        result = pImpl_->lambda_algorithm_.resolvePartial(
            float_ambiguities, float_covariance, constraints);
    } else {
        // Full resolution
        result = pImpl_->lambda_algorithm_.resolve(
            float_ambiguities, float_covariance, dds, base_position_ecef);
    }

    if (result.status == RTKSolutionStatus::VALIDATED_FIXED ||
        result.status == RTKSolutionStatus::FIXED_SOLUTION) {

        pImpl_->current_status_ = result.status;
        pImpl_->current_fixed_ambiguities_ = result.fixed_ambiguities;
        pImpl_->last_fix_time_ = std::chrono::steady_clock::now();
    }

    pImpl_->recordTiming(result, start_time);
    return result;
}

RTKSolutionStatus RTKPositioningEngine::getStatus() const {
    return pImpl_->current_status_;
}

int RTKPositioningEngine::getNumFixedAmbiguities() const {
    return pImpl_->current_fixed_ambiguities_.size();
}

Eigen::VectorXi RTKPositioningEngine::getFixedAmbiguities() const {
    return pImpl_->current_fixed_ambiguities_;
}

void RTKPositioningEngine::resetToFloat() {
    pImpl_->current_status_ = RTKSolutionStatus::FLOAT_SOLUTION;
    pImpl_->constraint_solver_.clearConstraints();
}

void RTKPositioningEngine::reset() {
    pImpl_->current_status_ = RTKSolutionStatus::NO_SOLUTION;
    pImpl_->current_fixed_ambiguities_ = Eigen::VectorXi();
    pImpl_->constraint_solver_.clearConstraints();
    pImpl_->slip_detector_.reset();
    pImpl_->lambda_algorithm_.reset();
    pImpl_->previous_measurements_.clear();
    pImpl_->evidence_.clear();
    pImpl_->fix_count_ = 0;
    pImpl_->cumulative_success_rate_ = 0.0;
}

bool RTKPositioningEngine::isHealthy() const {
    return pImpl_->initialized_ && pImpl_->slip_detector_.isHealthy();
}

std::chrono::milliseconds RTKPositioningEngine::getTimeSinceLastFix() const {
    if (pImpl_->current_status_ == RTKSolutionStatus::NO_SOLUTION) {
        return std::chrono::milliseconds::max();
    }
    return std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - pImpl_->last_fix_time_);
}

double RTKPositioningEngine::getAverageSuccessRate() const {
    return pImpl_->cumulative_success_rate_;
}

std::vector<RTKPositioningEngine::CertificationEvidence>
RTKPositioningEngine::generateCertificationEvidence() const {
    return pImpl_->evidence_;
}

//=============================================================================
// Cycle Slip Repair Propagator Implementation
//=============================================================================

class CycleSlipRepairPropagator::Impl {
public:
    RepairPropagationConfig config_;
    bool initialized_ = false;

    std::vector<CycleSlipRepairState> active_repairs_;
    std::vector<AmbiguityRecoveryState> pending_recoveries_;
    std::deque<CycleSlipRepairState> repair_history_;
    static constexpr size_t MAX_HISTORY_SIZE = 100;

    PropagationStatistics stats_{};

    struct SatelliteRepairState {
        uint8_t prn = 0;
        int32_t cumulative_l1_repair = 0;
        int32_t cumulative_l2_repair = 0;
        int epochs_since_last_repair = 0;
        double last_repair_confidence = 0.0;
        bool repair_pending_validation = false;
        std::chrono::steady_clock::time_point last_repair_time;
    };

    std::array<SatelliteRepairState, 256> satellite_states_;

    double computeRepairResidual(
        const CarrierPhaseMeasurement& measurement,
        const std::vector<DoubleDifference>& dds,
        const Eigen::Vector3d& position_ecef,
        int32_t l1_repair,
        int32_t l2_repair) {

        double total_residual = 0.0;
        int count = 0;

        for (const auto& dd : dds) {
            if (dd.satellite_prn == measurement.satellite_prn && dd.valid) {
                double corrected_l1 = measurement.l1_carrier_phase_cycles - l1_repair;
                double predicted_range = dd.geometry_vector.dot(position_ecef);
                double residual = std::abs(corrected_l1 * GPS_L1_WAVELENGTH_M - predicted_range);
                total_residual += residual * residual;
                count++;
            }
        }

        return count > 0 ? std::sqrt(total_residual / count) : std::numeric_limits<double>::max();
    }

    int findAffectedAmbiguityIndex(uint8_t prn, const std::vector<DoubleDifference>& dds) {
        for (size_t i = 0; i < dds.size(); ++i) {
            if (dds[i].satellite_prn == prn) {
                return static_cast<int>(i);
            }
        }
        return -1;
    }
};

CycleSlipRepairPropagator::CycleSlipRepairPropagator() : pImpl_(std::make_unique<Impl>()) {}

CycleSlipRepairPropagator::~CycleSlipRepairPropagator() = default;

bool CycleSlipRepairPropagator::initialize(const RepairPropagationConfig& config) {
    pImpl_->config_ = config;
    pImpl_->initialized_ = true;
    pImpl_->stats_ = PropagationStatistics{};
    pImpl_->active_repairs_.clear();
    pImpl_->pending_recoveries_.clear();
    pImpl_->repair_history_.clear();

    for (auto& state : pImpl_->satellite_states_) {
        state = Impl::SatelliteRepairState{};
    }

    return true;
}

CycleSlipRepairState CycleSlipRepairPropagator::applyRepair(
    const CycleSlipResult& detected_slip,
    CarrierPhaseMeasurement& measurement,
    const CarrierPhaseMeasurement& previous_measurement) {

    auto start_time = std::chrono::steady_clock::now();

    CycleSlipRepairState repair_state;
    repair_state.satellite_prn = detected_slip.satellite_prn;
    repair_state.l1_repair_cycles = detected_slip.estimated_l1_slip_cycles;
    repair_state.l2_repair_cycles = detected_slip.estimated_l2_slip_cycles;
    repair_state.repair_confidence = detected_slip.detection_confidence;
    repair_state.validation_status = RepairValidationStatus::NOT_VALIDATED;
    repair_state.propagated_to_filter = false;
    repair_state.ambiguity_recovered = false;
    repair_state.repair_time = start_time;

    pImpl_->stats_.total_slips_detected++;

    if (detected_slip.slip_type == CycleSlipType::NONE) {
        return repair_state;
    }

    pImpl_->stats_.repairs_attempted++;

    if (repair_state.repair_confidence < pImpl_->config_.repair_confidence_threshold) {
        repair_state.validation_status = RepairValidationStatus::REPAIR_REJECTED;
        return repair_state;
    }

    double pre_repair_l1 = measurement.l1_carrier_phase_cycles;
    double pre_repair_l2 = measurement.l2_carrier_phase_cycles;

    measurement.l1_carrier_phase_cycles -= repair_state.l1_repair_cycles;
    if (measurement.l2_valid) {
        measurement.l2_carrier_phase_cycles -= repair_state.l2_repair_cycles;
    }

    double expected_l1_change = (previous_measurement.l1_doppler_hz + measurement.l1_doppler_hz) / 2.0 * 0.1;
    double actual_l1_change = measurement.l1_carrier_phase_cycles - previous_measurement.l1_carrier_phase_cycles;

    repair_state.pre_repair_residual = std::abs(
        (pre_repair_l1 - previous_measurement.l1_carrier_phase_cycles) - expected_l1_change);
    repair_state.post_repair_residual = std::abs(actual_l1_change - expected_l1_change);

    if (repair_state.pre_repair_residual > 1e-10) {
        repair_state.residual_improvement_ratio =
            repair_state.pre_repair_residual / std::max(repair_state.post_repair_residual, 1e-10);
    } else {
        repair_state.residual_improvement_ratio = 1.0;
    }

    auto& sat_state = pImpl_->satellite_states_[detected_slip.satellite_prn];
    sat_state.prn = detected_slip.satellite_prn;
    sat_state.cumulative_l1_repair += repair_state.l1_repair_cycles;
    sat_state.cumulative_l2_repair += repair_state.l2_repair_cycles;
    sat_state.epochs_since_last_repair = 0;
    sat_state.last_repair_confidence = repair_state.repair_confidence;
    sat_state.repair_pending_validation = true;
    sat_state.last_repair_time = start_time;

    pImpl_->active_repairs_.push_back(repair_state);

    pImpl_->stats_.average_repair_confidence =
        (pImpl_->stats_.average_repair_confidence *
         (pImpl_->stats_.repairs_attempted - 1) + repair_state.repair_confidence) /
        pImpl_->stats_.repairs_attempted;

    pImpl_->stats_.average_residual_improvement =
        (pImpl_->stats_.average_residual_improvement *
         (pImpl_->stats_.repairs_attempted - 1) + repair_state.residual_improvement_ratio) /
        pImpl_->stats_.repairs_attempted;

    return repair_state;
}

bool CycleSlipRepairPropagator::validateRepair(
    CycleSlipRepairState& repair_state,
    const std::vector<CarrierPhaseMeasurement>& current_measurements,
    const std::vector<DoubleDifference>& double_differences,
    const Eigen::Vector3d& current_position_ecef) {

    if (repair_state.validation_status == RepairValidationStatus::REPAIR_REJECTED) {
        return false;
    }

    const CarrierPhaseMeasurement* meas = nullptr;
    for (const auto& m : current_measurements) {
        if (m.satellite_prn == repair_state.satellite_prn) {
            meas = &m;
            break;
        }
    }

    if (!meas) {
        repair_state.validation_status = RepairValidationStatus::REPAIR_FAILED;
        return false;
    }

    double post_repair_residual = pImpl_->computeRepairResidual(
        *meas, double_differences, current_position_ecef,
        repair_state.l1_repair_cycles, repair_state.l2_repair_cycles);

    if (post_repair_residual < pImpl_->config_.max_repair_residual_threshold_m) {
        repair_state.validation_status = RepairValidationStatus::GEOMETRY_CONSISTENT;
        repair_state.validation_time = std::chrono::steady_clock::now();
        pImpl_->stats_.repairs_validated++;

        auto& sat_state = pImpl_->satellite_states_[repair_state.satellite_prn];
        sat_state.repair_pending_validation = false;

        return true;
    }

    if (repair_state.residual_improvement_ratio > 2.0 && pImpl_->config_.allow_partial_repair) {
        repair_state.validation_status = RepairValidationStatus::PARTIAL_RECOVERY;
        repair_state.validation_time = std::chrono::steady_clock::now();
        return true;
    }

    repair_state.validation_status = RepairValidationStatus::REPAIR_FAILED;
    return false;
}

FilterCorrectionVector CycleSlipRepairPropagator::computeFilterCorrection(
    const CycleSlipRepairState& repair_state,
    const Eigen::VectorXd& current_state,
    const Eigen::MatrixXd& current_covariance,
    const std::vector<DoubleDifference>& observations) {

    FilterCorrectionVector correction;
    correction.requires_reset = false;

    int n_pos = 3;
    int n_vel = 3;
    int n_amb = observations.size();

    correction.position_correction_m = Eigen::VectorXd::Zero(n_pos);
    correction.velocity_correction_ms = Eigen::VectorXd::Zero(n_vel);
    correction.ambiguity_correction_cycles = Eigen::VectorXd::Zero(n_amb);
    correction.covariance_adjustment = Eigen::MatrixXd::Identity(
        current_covariance.rows(), current_covariance.cols());

    int amb_index = pImpl_->findAffectedAmbiguityIndex(repair_state.satellite_prn, observations);

    if (amb_index >= 0 && amb_index < n_amb) {
        correction.ambiguity_correction_cycles(amb_index) =
            static_cast<double>(repair_state.l1_repair_cycles);

        double l1_correction_m = repair_state.l1_repair_cycles * GPS_L1_WAVELENGTH_M;
        double l2_correction_m = repair_state.l2_repair_cycles * GPS_L2_WAVELENGTH_M;

        correction.total_correction_magnitude_m = std::sqrt(
            l1_correction_m * l1_correction_m + l2_correction_m * l2_correction_m);

        if (correction.total_correction_magnitude_m > RepairPropagationConfig::MAX_POSITION_JUMP_M * 10) {
            correction.requires_reset = true;
            correction.correction_reason = "Repair magnitude exceeds threshold for incremental update";
        }

        int state_dim = current_covariance.rows();
        int amb_state_start = n_pos + n_vel;
        if (amb_state_start + amb_index < state_dim) {
            int full_index = amb_state_start + amb_index;
            correction.covariance_adjustment(full_index, full_index) =
                pImpl_->config_.covariance_inflation_factor;
        }
    }

    return correction;
}

AmbiguityRecoveryState CycleSlipRepairPropagator::initiateAmbiguityRecovery(
    uint8_t satellite_prn,
    const CycleSlipRepairState& repair_state,
    const Eigen::VectorXd& float_ambiguities,
    const Eigen::VectorXi& fixed_ambiguities,
    const Eigen::MatrixXd& ambiguity_covariance) {

    AmbiguityRecoveryState recovery;
    recovery.satellite_prn = satellite_prn;
    recovery.slip_time = repair_state.repair_time;
    recovery.epochs_since_slip = 0;
    recovery.epochs_to_refix = 0;
    recovery.refix_achieved = false;

    recovery.pre_slip_ambiguity_float = float_ambiguities;
    recovery.pre_slip_ambiguity_fixed = fixed_ambiguities;
    recovery.pre_slip_covariance = ambiguity_covariance;

    recovery.strategy_used = selectRecoveryStrategy(
        repair_state, CycleSlipType::GEOMETRY_FREE_DETECTED, repair_state.repair_confidence);

    recovery.covariance_inflation_factor = pImpl_->config_.covariance_inflation_factor;

    recovery.post_repair_ambiguity_float = float_ambiguities;
    recovery.post_repair_covariance = ambiguity_covariance;

    std::vector<int> affected_indices;
    for (int i = 0; i < static_cast<int>(float_ambiguities.size()); ++i) {
        affected_indices.push_back(i);
    }

    recovery.post_repair_covariance = computeCovarianceInflation(
        ambiguity_covariance, affected_indices, recovery.covariance_inflation_factor);

    pImpl_->pending_recoveries_.push_back(recovery);

    return recovery;
}

bool CycleSlipRepairPropagator::updateAmbiguityRecovery(
    AmbiguityRecoveryState& recovery_state,
    const LAMBDAResult& new_lambda_result) {

    recovery_state.epochs_since_slip++;

    if (new_lambda_result.status == RTKSolutionStatus::VALIDATED_FIXED ||
        new_lambda_result.status == RTKSolutionStatus::FIXED_SOLUTION) {

        recovery_state.post_repair_ambiguity_fixed = new_lambda_result.fixed_ambiguities;
        recovery_state.refix_achieved = true;
        recovery_state.epochs_to_refix = recovery_state.epochs_since_slip;
        recovery_state.recovery_time = std::chrono::steady_clock::now();

        pImpl_->stats_.ambiguities_recovered++;

        auto it = std::find_if(pImpl_->pending_recoveries_.begin(),
                               pImpl_->pending_recoveries_.end(),
                               [&](const AmbiguityRecoveryState& r) {
                                   return r.satellite_prn == recovery_state.satellite_prn;
                               });
        if (it != pImpl_->pending_recoveries_.end()) {
            pImpl_->pending_recoveries_.erase(it);
        }

        pImpl_->stats_.average_epochs_to_recovery =
            (pImpl_->stats_.average_epochs_to_recovery *
             (pImpl_->stats_.ambiguities_recovered - 1) +
             recovery_state.epochs_to_refix) / pImpl_->stats_.ambiguities_recovered;

        return true;
    }

    recovery_state.post_repair_ambiguity_float = new_lambda_result.float_ambiguities;
    recovery_state.post_repair_covariance = new_lambda_result.float_covariance;

    if (recovery_state.epochs_since_slip > pImpl_->config_.max_epochs_without_refix) {
        pImpl_->stats_.recovery_failures++;
        return false;
    }

    return true;
}

AmbiguityRecoveryStrategy CycleSlipRepairPropagator::selectRecoveryStrategy(
    const CycleSlipRepairState& repair_state,
    const CycleSlipType slip_type,
    double repair_confidence) {

    if (slip_type == CycleSlipType::LOSS_OF_LOCK) {
        return AmbiguityRecoveryStrategy::FULL_REINITIALIZE;
    }

    if (repair_confidence >= 0.95 &&
        repair_state.validation_status == RepairValidationStatus::GEOMETRY_CONSISTENT) {
        return AmbiguityRecoveryStrategy::INCREMENTAL_UPDATE;
    }

    if (repair_confidence >= 0.8) {
        return AmbiguityRecoveryStrategy::CONSTRAINED_SEARCH;
    }

    if (repair_confidence >= 0.5) {
        return AmbiguityRecoveryStrategy::PARTIAL_REINITIALIZE;
    }

    return AmbiguityRecoveryStrategy::FULL_REINITIALIZE;
}

Eigen::MatrixXd CycleSlipRepairPropagator::computeCovarianceInflation(
    const Eigen::MatrixXd& pre_slip_covariance,
    const std::vector<int>& affected_indices,
    double inflation_factor) {

    Eigen::MatrixXd inflated = pre_slip_covariance;

    for (int idx : affected_indices) {
        if (idx >= 0 && idx < inflated.rows()) {
            inflated(idx, idx) *= inflation_factor;

            for (int j = 0; j < inflated.cols(); ++j) {
                if (j != idx) {
                    double correlation_factor = std::sqrt(inflation_factor);
                    inflated(idx, j) *= correlation_factor;
                    inflated(j, idx) *= correlation_factor;
                }
            }
        }
    }

    return inflated;
}

bool CycleSlipRepairPropagator::propagateRepairToIntegratedFilter(
    const CycleSlipRepairState& repair_state,
    const FilterCorrectionVector& correction,
    Eigen::VectorXd& filter_state,
    Eigen::MatrixXd& filter_covariance) {

    auto start_time = std::chrono::steady_clock::now();

    if (correction.requires_reset) {
        pImpl_->stats_.repairs_propagated++;
        return false;
    }

    int n_pos = 3;
    int n_vel = 3;

    if (filter_state.size() >= n_pos) {
        filter_state.head(n_pos) += correction.position_correction_m;
    }

    if (filter_state.size() >= n_pos + n_vel) {
        filter_state.segment(n_pos, n_vel) += correction.velocity_correction_ms;
    }

    int amb_start = n_pos + n_vel;
    int n_amb = correction.ambiguity_correction_cycles.size();
    if (filter_state.size() >= amb_start + n_amb) {
        filter_state.segment(amb_start, n_amb) += correction.ambiguity_correction_cycles;
    }

    if (filter_covariance.rows() == correction.covariance_adjustment.rows() &&
        filter_covariance.cols() == correction.covariance_adjustment.cols()) {

        Eigen::MatrixXd adjustment_sqrt = correction.covariance_adjustment.array().sqrt().matrix();
        filter_covariance = adjustment_sqrt * filter_covariance * adjustment_sqrt.transpose();
    }

    for (auto& repair : pImpl_->active_repairs_) {
        if (repair.satellite_prn == repair_state.satellite_prn) {
            repair.propagated_to_filter = true;
            break;
        }
    }

    pImpl_->stats_.repairs_propagated++;

    auto end_time = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time);
    pImpl_->stats_.average_propagation_time = std::chrono::microseconds(
        (pImpl_->stats_.average_propagation_time.count() *
         (pImpl_->stats_.repairs_propagated - 1) + duration.count()) /
        pImpl_->stats_.repairs_propagated);

    return true;
}

std::vector<IntegerConstraint> CycleSlipRepairPropagator::generatePostRepairConstraints(
    const AmbiguityRecoveryState& recovery_state,
    const std::vector<int>& unaffected_satellite_indices) {

    std::vector<IntegerConstraint> constraints;

    for (int idx : unaffected_satellite_indices) {
        if (idx >= 0 && idx < recovery_state.pre_slip_ambiguity_fixed.size()) {
            IntegerConstraint constraint;
            constraint.ambiguity_index = idx;
            constraint.type = ConstraintType::FIXED_INTEGER;
            constraint.fixed_value = recovery_state.pre_slip_ambiguity_fixed(idx);
            constraints.push_back(constraint);
        }
    }

    return constraints;
}

bool CycleSlipRepairPropagator::checkRepairConsistency(
    const CycleSlipRepairState& repair_state,
    const std::vector<CycleSlipRepairState>& recent_repairs,
    int consistency_window_epochs) {

    int same_sat_repairs = 0;
    double total_confidence = 0.0;

    for (const auto& recent : recent_repairs) {
        if (recent.satellite_prn == repair_state.satellite_prn) {
            same_sat_repairs++;
            total_confidence += recent.repair_confidence;
        }
    }

    if (same_sat_repairs > consistency_window_epochs / 2) {
        return false;
    }

    if (same_sat_repairs > 0) {
        double avg_confidence = total_confidence / same_sat_repairs;
        if (avg_confidence < 0.5) {
            return false;
        }
    }

    return true;
}

std::vector<CycleSlipRepairState> CycleSlipRepairPropagator::getActiveRepairs() const {
    return pImpl_->active_repairs_;
}

std::vector<AmbiguityRecoveryState> CycleSlipRepairPropagator::getPendingRecoveries() const {
    return pImpl_->pending_recoveries_;
}

CycleSlipRepairPropagator::PropagationStatistics CycleSlipRepairPropagator::getStatistics() const {
    return pImpl_->stats_;
}

void CycleSlipRepairPropagator::reset() {
    pImpl_->active_repairs_.clear();
    pImpl_->pending_recoveries_.clear();
    pImpl_->repair_history_.clear();
    pImpl_->stats_ = PropagationStatistics{};

    for (auto& state : pImpl_->satellite_states_) {
        state = Impl::SatelliteRepairState{};
    }
}

//=============================================================================
// Integrated Cycle Slip Manager Implementation
//=============================================================================

class IntegratedCycleSlipManager::Impl {
public:
    RTKConfig rtk_config_;
    RepairPropagationConfig propagation_config_;
    bool initialized_ = false;

    CycleSlipDetector detector_;
    CycleSlipRepairPropagator propagator_;
    RTKPositioningEngine rtk_engine_;
    LAMBDAAlgorithm lambda_algorithm_;
    IntegerConstraintSolver constraint_solver_;

    std::vector<CarrierPhaseMeasurement> previous_measurements_;
    std::vector<CertificationEvidence> evidence_;

    std::map<uint8_t, AmbiguityRecoveryState> active_recoveries_;
};

IntegratedCycleSlipManager::IntegratedCycleSlipManager() : pImpl_(std::make_unique<Impl>()) {}

IntegratedCycleSlipManager::~IntegratedCycleSlipManager() = default;

bool IntegratedCycleSlipManager::initialize(
    const RTKConfig& rtk_config,
    const RepairPropagationConfig& propagation_config) {

    pImpl_->rtk_config_ = rtk_config;
    pImpl_->propagation_config_ = propagation_config;

    bool success = true;
    success &= pImpl_->detector_.initialize(rtk_config);
    success &= pImpl_->propagator_.initialize(propagation_config);
    success &= pImpl_->rtk_engine_.initialize(rtk_config);
    success &= pImpl_->lambda_algorithm_.initialize(rtk_config);
    success &= pImpl_->constraint_solver_.initialize(rtk_config);

    pImpl_->initialized_ = success;
    return success;
}

IntegratedCycleSlipManager::ProcessingResult IntegratedCycleSlipManager::processEpoch(
    std::vector<CarrierPhaseMeasurement>& rover_measurements,
    const std::vector<CarrierPhaseMeasurement>& previous_rover_measurements,
    const std::vector<CarrierPhaseMeasurement>& base_measurements,
    const Eigen::Vector3d& base_position_ecef,
    double dt_seconds,
    Eigen::VectorXd& filter_state,
    Eigen::MatrixXd& filter_covariance) {

    auto start_time = std::chrono::steady_clock::now();

    ProcessingResult result;
    result.repairs_propagated = false;
    result.rtk_status = RTKSolutionStatus::NO_SOLUTION;

    if (!pImpl_->initialized_) {
        result.processing_time = std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now() - start_time);
        return result;
    }

    result.detected_slips = pImpl_->detector_.detect(
        rover_measurements, previous_rover_measurements, dt_seconds);

    for (const auto& slip : result.detected_slips) {
        if (slip.slip_type == CycleSlipType::NONE) {
            continue;
        }

        CarrierPhaseMeasurement* meas = nullptr;
        const CarrierPhaseMeasurement* prev_meas = nullptr;

        for (auto& m : rover_measurements) {
            if (m.satellite_prn == slip.satellite_prn) {
                meas = &m;
                break;
            }
        }

        for (const auto& m : previous_rover_measurements) {
            if (m.satellite_prn == slip.satellite_prn) {
                prev_meas = &m;
                break;
            }
        }

        if (meas && prev_meas) {
            auto repair_state = pImpl_->propagator_.applyRepair(slip, *meas, *prev_meas);
            result.applied_repairs.push_back(repair_state);
        }
    }

    uint8_t ref_prn = selectReferenceSatellite(rover_measurements);
    auto dds = formDoubleDifferences(rover_measurements, base_measurements, ref_prn);

    Eigen::Vector3d current_position = base_position_ecef;
    if (filter_state.size() >= 3) {
        current_position = filter_state.head(3);
    }

    for (auto& repair_state : result.applied_repairs) {
        pImpl_->propagator_.validateRepair(repair_state, rover_measurements, dds, current_position);
    }

    auto lambda_result = pImpl_->rtk_engine_.process(
        rover_measurements, base_measurements, base_position_ecef);
    result.rtk_status = lambda_result.status;

    for (auto& repair_state : result.applied_repairs) {
        if (repair_state.validation_status == RepairValidationStatus::GEOMETRY_CONSISTENT ||
            repair_state.validation_status == RepairValidationStatus::PARTIAL_RECOVERY) {

            auto correction = pImpl_->propagator_.computeFilterCorrection(
                repair_state, filter_state, filter_covariance, dds);

            if (pImpl_->propagation_config_.propagate_to_filter_immediately || !correction.requires_reset) {
                bool propagated = pImpl_->propagator_.propagateRepairToIntegratedFilter(
                    repair_state, correction, filter_state, filter_covariance);

                if (propagated) {
                    result.repairs_propagated = true;
                    result.filter_correction = correction;
                }
            }

            if (lambda_result.float_ambiguities.size() > 0) {
                auto recovery = pImpl_->propagator_.initiateAmbiguityRecovery(
                    repair_state.satellite_prn,
                    repair_state,
                    lambda_result.float_ambiguities,
                    lambda_result.fixed_ambiguities,
                    lambda_result.float_covariance);

                pImpl_->active_recoveries_[repair_state.satellite_prn] = recovery;
                result.recovery_states.push_back(recovery);
            }
        }
    }

    for (auto& [prn, recovery] : pImpl_->active_recoveries_) {
        if (!recovery.refix_achieved) {
            pImpl_->propagator_.updateAmbiguityRecovery(recovery, lambda_result);
        }
    }

    auto end_time = std::chrono::steady_clock::now();
    result.processing_time = std::chrono::duration_cast<std::chrono::microseconds>(
        end_time - start_time);

    CertificationEvidence timing_evidence;
    timing_evidence.requirement_id = "PR-FCC-01";
    timing_evidence.test_description = "Cycle slip repair propagation within timing budget";
    timing_evidence.measured_value = result.processing_time.count() / 1000.0;
    timing_evidence.required_value = RepairPropagationConfig::MAX_PROPAGATION_TIME_MS;
    timing_evidence.passed = result.processing_time.count() <=
        RepairPropagationConfig::MAX_PROPAGATION_TIME_MS * 1000;
    timing_evidence.timestamp = end_time;
    pImpl_->evidence_.push_back(timing_evidence);

    pImpl_->previous_measurements_ = rover_measurements;

    return result;
}

IntegratedCycleSlipManager::ProcessingResult IntegratedCycleSlipManager::processEpochWithExternalFloat(
    std::vector<CarrierPhaseMeasurement>& rover_measurements,
    const std::vector<CarrierPhaseMeasurement>& previous_rover_measurements,
    const std::vector<CarrierPhaseMeasurement>& base_measurements,
    const Eigen::Vector3d& base_position_ecef,
    const Eigen::VectorXd& external_float_ambiguities,
    const Eigen::MatrixXd& external_float_covariance,
    double dt_seconds,
    Eigen::VectorXd& filter_state,
    Eigen::MatrixXd& filter_covariance) {

    auto start_time = std::chrono::steady_clock::now();

    ProcessingResult result;
    result.repairs_propagated = false;
    result.rtk_status = RTKSolutionStatus::NO_SOLUTION;

    if (!pImpl_->initialized_) {
        result.processing_time = std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now() - start_time);
        return result;
    }

    result.detected_slips = pImpl_->detector_.detect(
        rover_measurements, previous_rover_measurements, dt_seconds);

    for (const auto& slip : result.detected_slips) {
        if (slip.slip_type == CycleSlipType::NONE) {
            continue;
        }

        CarrierPhaseMeasurement* meas = nullptr;
        const CarrierPhaseMeasurement* prev_meas = nullptr;

        for (auto& m : rover_measurements) {
            if (m.satellite_prn == slip.satellite_prn) {
                meas = &m;
                break;
            }
        }

        for (const auto& m : previous_rover_measurements) {
            if (m.satellite_prn == slip.satellite_prn) {
                prev_meas = &m;
                break;
            }
        }

        if (meas && prev_meas) {
            auto repair_state = pImpl_->propagator_.applyRepair(slip, *meas, *prev_meas);
            result.applied_repairs.push_back(repair_state);
        }
    }

    uint8_t ref_prn = selectReferenceSatellite(rover_measurements);
    auto dds = formDoubleDifferences(rover_measurements, base_measurements, ref_prn);

    Eigen::Vector3d current_position = base_position_ecef;
    if (filter_state.size() >= 3) {
        current_position = filter_state.head(3);
    }

    for (auto& repair_state : result.applied_repairs) {
        pImpl_->propagator_.validateRepair(repair_state, rover_measurements, dds, current_position);
    }

    auto lambda_result = pImpl_->rtk_engine_.processWithFloatSolution(
        external_float_ambiguities,
        external_float_covariance,
        rover_measurements,
        base_measurements,
        base_position_ecef);
    result.rtk_status = lambda_result.status;

    for (auto& repair_state : result.applied_repairs) {
        if (repair_state.validation_status == RepairValidationStatus::GEOMETRY_CONSISTENT ||
            repair_state.validation_status == RepairValidationStatus::PARTIAL_RECOVERY) {

            auto correction = pImpl_->propagator_.computeFilterCorrection(
                repair_state, filter_state, filter_covariance, dds);

            if (pImpl_->propagation_config_.propagate_to_filter_immediately || !correction.requires_reset) {
                bool propagated = pImpl_->propagator_.propagateRepairToIntegratedFilter(
                    repair_state, correction, filter_state, filter_covariance);

                if (propagated) {
                    result.repairs_propagated = true;
                    result.filter_correction = correction;
                }
            }

            if (external_float_ambiguities.size() > 0) {
                auto recovery = pImpl_->propagator_.initiateAmbiguityRecovery(
                    repair_state.satellite_prn,
                    repair_state,
                    external_float_ambiguities,
                    lambda_result.fixed_ambiguities,
                    external_float_covariance);

                pImpl_->active_recoveries_[repair_state.satellite_prn] = recovery;
                result.recovery_states.push_back(recovery);
            }
        }
    }

    for (auto& [prn, recovery] : pImpl_->active_recoveries_) {
        if (!recovery.refix_achieved) {
            pImpl_->propagator_.updateAmbiguityRecovery(recovery, lambda_result);
        }
    }

    auto end_time = std::chrono::steady_clock::now();
    result.processing_time = std::chrono::duration_cast<std::chrono::microseconds>(
        end_time - start_time);

    pImpl_->previous_measurements_ = rover_measurements;

    return result;
}

void IntegratedCycleSlipManager::forceAmbiguityReset(uint8_t satellite_prn) {
    pImpl_->constraint_solver_.removeConstraint(satellite_prn);
    pImpl_->active_recoveries_.erase(satellite_prn);
    pImpl_->detector_.resetSatellite(satellite_prn);
}

void IntegratedCycleSlipManager::forceFullReset() {
    pImpl_->detector_.reset();
    pImpl_->propagator_.reset();
    pImpl_->rtk_engine_.reset();
    pImpl_->lambda_algorithm_.reset();
    pImpl_->constraint_solver_.clearConstraints();
    pImpl_->active_recoveries_.clear();
    pImpl_->previous_measurements_.clear();
    pImpl_->evidence_.clear();
}

CycleSlipDetector& IntegratedCycleSlipManager::getDetector() {
    return pImpl_->detector_;
}

CycleSlipRepairPropagator& IntegratedCycleSlipManager::getPropagator() {
    return pImpl_->propagator_;
}

RTKPositioningEngine& IntegratedCycleSlipManager::getRTKEngine() {
    return pImpl_->rtk_engine_;
}

LAMBDAAlgorithm& IntegratedCycleSlipManager::getLAMBDAAlgorithm() {
    return pImpl_->lambda_algorithm_;
}

bool IntegratedCycleSlipManager::isHealthy() const {
    return pImpl_->initialized_ &&
           pImpl_->detector_.isHealthy() &&
           pImpl_->rtk_engine_.isHealthy();
}

std::vector<IntegratedCycleSlipManager::CertificationEvidence>
IntegratedCycleSlipManager::generateCertificationEvidence() const {
    return pImpl_->evidence_;
}

} // namespace rtk
} // namespace sensors
} // namespace autopilot
