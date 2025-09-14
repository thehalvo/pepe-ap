#include "stall_protection.h"
#include "logger.h"
#include "subsystem_errors.h"
#include <cmath>
#include <algorithm>
#include <numeric>
#include <deque>

namespace ap {

/**
 * @brief Nuisance activation prevention system for stall protection
 *
 * This class implements sophisticated filtering and hysteresis logic to
 * prevent false stall warnings and stick pusher activations while maintaining
 * safety-critical response times.
 *
 * Features:
 * - Multi-stage digital filtering
 * - Adaptive hysteresis based on flight conditions
 * - Turbulence detection and compensation
 * - Maneuver recognition
 * - Rate limiting and debouncing
 * - Confidence-based activation thresholds
 * - False positive tracking and adaptation
 *
 * DAL: A (catastrophic failure condition)
 */
class NuisancePreventionSystem {
public:
    /**
     * @brief Filter configuration parameters
     */
    struct FilterConfig {
        // Time constants (seconds)
        double aoa_filter_tau = 0.5;
        double airspeed_filter_tau = 1.0;
        double pitch_rate_filter_tau = 0.3;

        // Hysteresis parameters
        double aoa_hysteresis_deg = 1.0;
        double speed_hysteresis_knots = 3.0;
        double activation_delay_sec = 0.5;
        double deactivation_delay_sec = 1.0;

        // Turbulence adaptation
        double turbulence_filter_factor = 2.0;
        double turbulence_hysteresis_factor = 1.5;
        double turbulence_confidence_penalty = 0.2;

        // Rate limits
        double max_aoa_rate_deg_sec = 10.0;
        double max_speed_rate_knots_sec = 20.0;
        double max_activation_rate = 0.5; // per second

        // Confidence thresholds
        double min_activation_confidence = 0.8;
        double min_warning_confidence = 0.6;

        // Maneuver detection
        double maneuver_g_threshold = 1.5;
        double maneuver_roll_rate_threshold = 30.0; // deg/sec
        double maneuver_suppression_time = 2.0; // seconds
    };

    /**
     * @brief Filtered stall protection state
     */
    struct FilteredState {
        // Filtered values
        double filtered_aoa;
        double filtered_aoa_rate;
        double filtered_airspeed;
        double filtered_speed_rate;
        double filtered_pitch_rate;
        double filtered_load_factor;

        // Confidence metrics
        double aoa_confidence;
        double speed_confidence;
        double overall_confidence;

        // Detection flags
        bool turbulence_detected;
        bool maneuver_detected;
        bool rapid_change_detected;

        // Recommended state
        StallProtectionState recommended_state;
        bool allow_stick_shaker;
        bool allow_stick_pusher;
        double activation_strength; // 0.0 to 1.0
    };

    NuisancePreventionSystem()
        : initialized_(false),
          current_raw_state_(StallProtectionState::NORMAL),
          current_filtered_state_(StallProtectionState::NORMAL),
          last_update_time_(std::chrono::steady_clock::now()),
          false_positive_count_(0),
          true_positive_count_(0),
          total_activations_(0) {

        // Initialize configuration
        config_ = FilterConfig();

        // Initialize filters
        initializeFilters();

        // Initialize state tracking
        state_history_.clear();
        activation_history_.clear();

        // Initialize metrics
        metrics_.total_suppressions = 0;
        metrics_.turbulence_suppressions = 0;
        metrics_.maneuver_suppressions = 0;
        metrics_.rate_limit_suppressions = 0;
        metrics_.confidence_suppressions = 0;
    }

    /**
     * @brief Process raw stall protection state through filters
     * @param raw_state Raw stall protection state
     * @param aircraft_state Current aircraft state
     * @param atmospheric Atmospheric conditions
     * @return Filtered state with recommendations
     */
    FilteredState processState(
        StallProtectionState raw_state,
        const AircraftState& aircraft_state,
        const AtmosphericConditions& atmospheric) {

        auto now = std::chrono::steady_clock::now();
        double dt = std::chrono::duration<double>(now - last_update_time_).count();
        last_update_time_ = now;

        // Update state history
        updateStateHistory(aircraft_state, raw_state, now);

        // Apply digital filters
        applyFilters(aircraft_state, dt);

        // Detect conditions
        bool turbulence = detectTurbulence(aircraft_state, atmospheric);
        bool maneuver = detectManeuver(aircraft_state);
        bool rapid_change = detectRapidChanges(aircraft_state);

        // Calculate confidences
        double aoa_conf = calculateAoAConfidence(aircraft_state, turbulence);
        double speed_conf = calculateSpeedConfidence(aircraft_state, turbulence);
        double overall_conf = calculateOverallConfidence(
            aoa_conf, speed_conf, turbulence, maneuver);

        // Apply hysteresis logic
        StallProtectionState filtered_state = applyHysteresis(
            raw_state, aircraft_state, overall_conf);

        // Determine activation permissions
        bool allow_shaker = shouldAllowStickShaker(
            filtered_state, overall_conf, turbulence, maneuver);
        bool allow_pusher = shouldAllowStickPusher(
            filtered_state, overall_conf, turbulence, maneuver, rapid_change);

        // Calculate activation strength
        double strength = calculateActivationStrength(
            filtered_state, overall_conf, aircraft_state);

        // Update metrics
        updateMetrics(raw_state, filtered_state, turbulence, maneuver, overall_conf);

        // Prepare result
        FilteredState result;
        result.filtered_aoa = filtered_aoa_;
        result.filtered_aoa_rate = filtered_aoa_rate_;
        result.filtered_airspeed = filtered_airspeed_;
        result.filtered_speed_rate = filtered_speed_rate_;
        result.filtered_pitch_rate = filtered_pitch_rate_;
        result.filtered_load_factor = filtered_load_factor_;
        result.aoa_confidence = aoa_conf;
        result.speed_confidence = speed_conf;
        result.overall_confidence = overall_conf;
        result.turbulence_detected = turbulence;
        result.maneuver_detected = maneuver;
        result.rapid_change_detected = rapid_change;
        result.recommended_state = filtered_state;
        result.allow_stick_shaker = allow_shaker;
        result.allow_stick_pusher = allow_pusher;
        result.activation_strength = strength;

        // Log significant changes
        if (filtered_state != current_filtered_state_) {
            logStateChange(current_filtered_state_, filtered_state, result);
        }

        // Update current states
        current_raw_state_ = raw_state;
        current_filtered_state_ = filtered_state;

        return result;
    }

    /**
     * @brief Update with actual stall occurrence for learning
     * @param actual_stall Whether a stall actually occurred
     */
    void updateWithActualStall(bool actual_stall) {
        if (activation_history_.empty()) {
            return;
        }

        // Check recent activations
        auto now = std::chrono::steady_clock::now();
        for (auto& activation : activation_history_) {
            double elapsed = std::chrono::duration<double>(
                now - activation.timestamp).count();

            if (elapsed < 10.0) { // Within 10 seconds
                if (actual_stall && activation.was_activated) {
                    true_positive_count_++;
                    activation.was_correct = true;
                } else if (!actual_stall && activation.was_activated) {
                    false_positive_count_++;
                    activation.was_correct = false;
                    adaptFilters(false); // Make filters more conservative
                } else if (actual_stall && !activation.was_activated) {
                    // False negative - make filters less conservative
                    adaptFilters(true);
                }
            }
        }

        // Clean old history
        cleanActivationHistory();
    }

    /**
     * @brief Get nuisance prevention metrics
     * @return Performance metrics
     */
    struct Metrics {
        int total_suppressions;
        int turbulence_suppressions;
        int maneuver_suppressions;
        int rate_limit_suppressions;
        int confidence_suppressions;
        double suppression_rate;
        double false_positive_rate;
        double filter_effectiveness;
    };

    Metrics getMetrics() const {
        Metrics m = metrics_;

        if (total_activations_ > 0) {
            m.suppression_rate = static_cast<double>(metrics_.total_suppressions) /
                               (total_activations_ + metrics_.total_suppressions);
            m.false_positive_rate = static_cast<double>(false_positive_count_) /
                                  total_activations_;
        }

        if (true_positive_count_ + false_positive_count_ > 0) {
            m.filter_effectiveness = static_cast<double>(true_positive_count_) /
                                   (true_positive_count_ + false_positive_count_);
        }

        return m;
    }

    /**
     * @brief Set filter configuration
     * @param config New filter configuration
     */
    void setFilterConfig(const FilterConfig& config) {
        config_ = config;
        initializeFilters(); // Reinitialize with new parameters
    }

private:
    // Digital filter implementation
    class LowPassFilter {
    public:
        LowPassFilter(double time_constant) : tau_(time_constant), value_(0.0), initialized_(false) {}

        double update(double input, double dt) {
            if (!initialized_) {
                value_ = input;
                initialized_ = true;
                return value_;
            }

            double alpha = dt / (tau_ + dt);
            value_ = value_ * (1.0 - alpha) + input * alpha;
            return value_;
        }

        void setTimeConstant(double tau) { tau_ = tau; }
        double getValue() const { return value_; }
        void reset() { initialized_ = false; }

    private:
        double tau_;
        double value_;
        bool initialized_;
    };

    // Rate limiter implementation
    class RateLimiter {
    public:
        RateLimiter(double max_rate) : max_rate_(max_rate), last_value_(0.0), initialized_(false) {}

        double update(double input, double dt) {
            if (!initialized_) {
                last_value_ = input;
                initialized_ = true;
                return input;
            }

            double max_change = max_rate_ * dt;
            double change = input - last_value_;

            if (std::abs(change) > max_change) {
                change = std::sign(change) * max_change;
            }

            last_value_ += change;
            return last_value_;
        }

        void setMaxRate(double rate) { max_rate_ = rate; }
        void reset() { initialized_ = false; }

    private:
        double max_rate_;
        double last_value_;
        bool initialized_;
    };

    // Hysteresis logic implementation
    class HysteresisLogic {
    public:
        HysteresisLogic(double on_threshold, double off_threshold, double on_delay, double off_delay)
            : on_threshold_(on_threshold),
              off_threshold_(off_threshold),
              on_delay_(on_delay),
              off_delay_(off_delay),
              state_(false),
              transition_time_(std::chrono::steady_clock::now()) {}

        bool update(double value, double confidence = 1.0) {
            auto now = std::chrono::steady_clock::now();
            double elapsed = std::chrono::duration<double>(now - transition_time_).count();

            if (!state_) {
                // Currently OFF, check for ON condition
                if (value > on_threshold_ && confidence > 0.5) {
                    if (elapsed > on_delay_) {
                        state_ = true;
                        transition_time_ = now;
                    }
                } else {
                    transition_time_ = now; // Reset timer
                }
            } else {
                // Currently ON, check for OFF condition
                if (value < off_threshold_ || confidence < 0.3) {
                    if (elapsed > off_delay_) {
                        state_ = false;
                        transition_time_ = now;
                    }
                } else {
                    transition_time_ = now; // Reset timer
                }
            }

            return state_;
        }

        bool getState() const { return state_; }
        void setState(bool state) { state_ = state; }

    private:
        double on_threshold_;
        double off_threshold_;
        double on_delay_;
        double off_delay_;
        bool state_;
        std::chrono::steady_clock::time_point transition_time_;
    };

    // State history entry
    struct StateHistoryEntry {
        std::chrono::steady_clock::time_point timestamp;
        AircraftState aircraft_state;
        StallProtectionState raw_state;
        double filtered_aoa;
        double filtered_airspeed;
    };

    // Activation history entry
    struct ActivationHistoryEntry {
        std::chrono::steady_clock::time_point timestamp;
        bool was_activated;
        bool was_correct;
        double confidence;
        std::string reason;
    };

    void initializeFilters() {
        // Initialize low-pass filters
        aoa_filter_ = std::make_unique<LowPassFilter>(config_.aoa_filter_tau);
        airspeed_filter_ = std::make_unique<LowPassFilter>(config_.airspeed_filter_tau);
        pitch_rate_filter_ = std::make_unique<LowPassFilter>(config_.pitch_rate_filter_tau);
        load_factor_filter_ = std::make_unique<LowPassFilter>(0.2);

        // Initialize rate limiters
        aoa_rate_limiter_ = std::make_unique<RateLimiter>(config_.max_aoa_rate_deg_sec);
        speed_rate_limiter_ = std::make_unique<RateLimiter>(config_.max_speed_rate_knots_sec);

        // Initialize hysteresis logic
        warning_hysteresis_ = std::make_unique<HysteresisLogic>(
            0.8, 0.6, config_.activation_delay_sec, config_.deactivation_delay_sec);
        pusher_hysteresis_ = std::make_unique<HysteresisLogic>(
            0.9, 0.7, config_.activation_delay_sec * 2, config_.deactivation_delay_sec * 2);

        initialized_ = true;
    }

    void applyFilters(const AircraftState& state, double dt) {
        if (dt <= 0 || dt > 1.0) {
            dt = 0.02; // Default 50Hz
        }

        // Apply low-pass filters
        filtered_aoa_ = aoa_filter_->update(state.angle_of_attack, dt);
        filtered_airspeed_ = airspeed_filter_->update(state.airspeed, dt);
        filtered_pitch_rate_ = pitch_rate_filter_->update(state.pitch_rate, dt);
        filtered_load_factor_ = load_factor_filter_->update(state.load_factor, dt);

        // Apply rate limiters
        double limited_aoa = aoa_rate_limiter_->update(filtered_aoa_, dt);
        double limited_speed = speed_rate_limiter_->update(filtered_airspeed_, dt);

        // Calculate rates
        if (!state_history_.empty()) {
            auto& prev = state_history_.back();
            double prev_dt = std::chrono::duration<double>(
                std::chrono::steady_clock::now() - prev.timestamp).count();

            if (prev_dt > 0 && prev_dt < 1.0) {
                filtered_aoa_rate_ = (filtered_aoa_ - prev.filtered_aoa) / prev_dt;
                filtered_speed_rate_ = (filtered_airspeed_ - prev.filtered_airspeed) / prev_dt;
            }
        }

        // Use rate-limited values if significantly different
        if (std::abs(limited_aoa - filtered_aoa_) > 0.5) {
            filtered_aoa_ = limited_aoa;
        }
        if (std::abs(limited_speed - filtered_airspeed_) > 2.0) {
            filtered_airspeed_ = limited_speed;
        }
    }

    bool detectTurbulence(const AircraftState& state, const AtmosphericConditions& atmospheric) {
        // Atmospheric turbulence indication
        bool atmospheric_turb = (atmospheric.conditions.turbulence ==
                               EnvironmentalCondition::MODERATE_TURBULENCE ||
                               atmospheric.conditions.turbulence ==
                               EnvironmentalCondition::SEVERE_TURBULENCE);

        // Load factor variation detection
        if (state_history_.size() >= 10) {
            std::vector<double> recent_loads;
            for (size_t i = state_history_.size() - 10; i < state_history_.size(); ++i) {
                recent_loads.push_back(state_history_[i].aircraft_state.load_factor);
            }

            double mean_load = std::accumulate(recent_loads.begin(), recent_loads.end(), 0.0) /
                             recent_loads.size();
            double variance = 0.0;
            for (double load : recent_loads) {
                variance += (load - mean_load) * (load - mean_load);
            }
            variance /= recent_loads.size();

            // High load factor variance indicates turbulence
            if (variance > 0.1) {
                return true;
            }
        }

        // Rapid pitch rate oscillations
        if (std::abs(filtered_pitch_rate_) > 5.0 && state_history_.size() >= 5) {
            int sign_changes = 0;
            for (size_t i = 1; i < 5 && i < state_history_.size(); ++i) {
                double prev_rate = state_history_[state_history_.size() - i - 1].aircraft_state.pitch_rate;
                double curr_rate = state_history_[state_history_.size() - i].aircraft_state.pitch_rate;
                if (prev_rate * curr_rate < 0) {
                    sign_changes++;
                }
            }
            if (sign_changes >= 2) {
                return true;
            }
        }

        return atmospheric_turb;
    }

    bool detectManeuver(const AircraftState& state) {
        // High g-load maneuver
        if (std::abs(filtered_load_factor_ - 1.0) > config_.maneuver_g_threshold) {
            maneuver_detected_time_ = std::chrono::steady_clock::now();
            return true;
        }

        // Rapid roll rate
        if (std::abs(state.roll_rate) > config_.maneuver_roll_rate_threshold) {
            maneuver_detected_time_ = std::chrono::steady_clock::now();
            return true;
        }

        // Check if still in maneuver suppression period
        if (maneuver_detected_time_.time_since_epoch().count() > 0) {
            double elapsed = std::chrono::duration<double>(
                std::chrono::steady_clock::now() - maneuver_detected_time_).count();
            return elapsed < config_.maneuver_suppression_time;
        }

        return false;
    }

    bool detectRapidChanges(const AircraftState& state) {
        // Check for rapid AoA changes
        if (std::abs(filtered_aoa_rate_) > config_.max_aoa_rate_deg_sec) {
            return true;
        }

        // Check for rapid speed changes
        if (std::abs(filtered_speed_rate_) > config_.max_speed_rate_knots_sec) {
            return true;
        }

        // Check for control surface transients
        if (state_history_.size() >= 2) {
            auto& prev = state_history_[state_history_.size() - 2].aircraft_state;
            double elevator_rate = std::abs(state.elevator_position - prev.elevator_position) / 0.02;
            if (elevator_rate > 0.5) { // 50% per second
                return true;
            }
        }

        return false;
    }

    double calculateAoAConfidence(const AircraftState& state, bool turbulence) {
        double confidence = 1.0;

        // Reduce confidence for high AoA rates
        double rate_factor = std::abs(filtered_aoa_rate_) / config_.max_aoa_rate_deg_sec;
        confidence *= (1.0 - 0.3 * std::min(1.0, rate_factor));

        // Reduce confidence in turbulence
        if (turbulence) {
            confidence *= (1.0 - config_.turbulence_confidence_penalty);
        }

        // Reduce confidence for sensor disagreement (if available)
        // This would check multiple AoA sources in a real system

        // Reduce confidence near stall
        double aoa_margin = 16.0 - filtered_aoa_; // Assume 16 deg stall AoA
        if (aoa_margin < 3.0) {
            confidence *= (0.7 + 0.1 * aoa_margin);
        }

        return std::max(0.0, std::min(1.0, confidence));
    }

    double calculateSpeedConfidence(const AircraftState& state, bool turbulence) {
        double confidence = 1.0;

        // Reduce confidence for high speed rates
        double rate_factor = std::abs(filtered_speed_rate_) / config_.max_speed_rate_knots_sec;
        confidence *= (1.0 - 0.3 * std::min(1.0, rate_factor));

        // Reduce confidence in turbulence
        if (turbulence) {
            confidence *= (1.0 - config_.turbulence_confidence_penalty * 0.5);
        }

        // Reduce confidence at very low speeds
        if (filtered_airspeed_ < 80.0) {
            confidence *= (filtered_airspeed_ / 80.0);
        }

        return std::max(0.0, std::min(1.0, confidence));
    }

    double calculateOverallConfidence(double aoa_conf, double speed_conf,
                                    bool turbulence, bool maneuver) {
        // Weighted combination
        double confidence = 0.6 * aoa_conf + 0.4 * speed_conf;

        // Additional penalties
        if (turbulence) {
            confidence *= 0.85;
        }
        if (maneuver) {
            confidence *= 0.7;
        }

        // Boost confidence if both parameters agree
        if (aoa_conf > 0.8 && speed_conf > 0.8) {
            confidence = std::min(1.0, confidence * 1.1);
        }

        return confidence;
    }

    StallProtectionState applyHysteresis(StallProtectionState raw_state,
                                        const AircraftState& state,
                                        double confidence) {
        // Calculate normalized stall proximity (0 = safe, 1 = stalled)
        double aoa_proximity = filtered_aoa_ / 16.0; // Assume 16 deg stall
        double speed_proximity = 1.0 - (filtered_airspeed_ / 150.0); // Assume 150kt safe
        double proximity = std::max(aoa_proximity, speed_proximity);

        // Adjust hysteresis thresholds based on confidence
        double adj_warning_threshold = 0.8 - (1.0 - confidence) * 0.2;
        double adj_pusher_threshold = 0.9 - (1.0 - confidence) * 0.1;

        // Update hysteresis states
        bool warning_active = warning_hysteresis_->update(proximity, confidence);
        bool pusher_active = pusher_hysteresis_->update(proximity, confidence);

        // Determine filtered state
        if (pusher_active && raw_state >= StallProtectionState::STALL_PROTECTION) {
            return StallProtectionState::STALL_PROTECTION;
        } else if (warning_active && raw_state >= StallProtectionState::STALL_WARNING) {
            return StallProtectionState::STALL_WARNING;
        } else if (raw_state == StallProtectionState::APPROACHING_STALL &&
                   proximity > 0.6) {
            return StallProtectionState::APPROACHING_STALL;
        } else {
            return StallProtectionState::NORMAL;
        }
    }

    bool shouldAllowStickShaker(StallProtectionState state, double confidence,
                               bool turbulence, bool maneuver) {
        // Always allow in actual stall
        if (state >= StallProtectionState::STALLED) {
            return true;
        }

        // Check confidence threshold
        if (confidence < config_.min_warning_confidence) {
            return false;
        }

        // Suppress during certain maneuvers
        if (maneuver && confidence < 0.9) {
            return false;
        }

        // Allow with reduced sensitivity in turbulence
        if (turbulence) {
            return state >= StallProtectionState::STALL_WARNING &&
                   confidence > config_.min_warning_confidence * 1.2;
        }

        return state >= StallProtectionState::STALL_WARNING;
    }

    bool shouldAllowStickPusher(StallProtectionState state, double confidence,
                               bool turbulence, bool maneuver, bool rapid_change) {
        // Always allow in actual stall
        if (state >= StallProtectionState::STALLED) {
            return true;
        }

        // Never allow with low confidence
        if (confidence < config_.min_activation_confidence) {
            return false;
        }

        // Suppress during maneuvers unless very high confidence
        if (maneuver && confidence < 0.95) {
            return false;
        }

        // Suppress during rapid transients
        if (rapid_change && confidence < 0.9) {
            return false;
        }

        // Require higher confidence in turbulence
        if (turbulence) {
            return state >= StallProtectionState::STALL_PROTECTION &&
                   confidence > config_.min_activation_confidence * 1.2;
        }

        return state >= StallProtectionState::STALL_PROTECTION;
    }

    double calculateActivationStrength(StallProtectionState state, double confidence,
                                     const AircraftState& aircraft_state) {
        if (state == StallProtectionState::NORMAL) {
            return 0.0;
        }

        // Base strength from state
        double base_strength = 0.0;
        switch (state) {
            case StallProtectionState::APPROACHING_STALL:
                base_strength = 0.3;
                break;
            case StallProtectionState::STALL_WARNING:
                base_strength = 0.6;
                break;
            case StallProtectionState::STALL_PROTECTION:
                base_strength = 0.9;
                break;
            case StallProtectionState::STALLED:
                base_strength = 1.0;
                break;
            default:
                break;
        }

        // Modulate by confidence
        double strength = base_strength * confidence;

        // Boost for critical conditions
        double aoa_margin = 16.0 - filtered_aoa_;
        if (aoa_margin < 2.0) {
            strength = std::min(1.0, strength * 1.5);
        }

        return strength;
    }

    void updateStateHistory(const AircraftState& state, StallProtectionState raw_state,
                           const std::chrono::steady_clock::time_point& timestamp) {
        StateHistoryEntry entry;
        entry.timestamp = timestamp;
        entry.aircraft_state = state;
        entry.raw_state = raw_state;
        entry.filtered_aoa = filtered_aoa_;
        entry.filtered_airspeed = filtered_airspeed_;

        state_history_.push_back(entry);

        // Limit history size
        if (state_history_.size() > 100) {
            state_history_.pop_front();
        }
    }

    void updateMetrics(StallProtectionState raw_state, StallProtectionState filtered_state,
                      bool turbulence, bool maneuver, double confidence) {
        // Track suppressions
        if (raw_state > filtered_state) {
            metrics_.total_suppressions++;

            if (turbulence) {
                metrics_.turbulence_suppressions++;
            }
            if (maneuver) {
                metrics_.maneuver_suppressions++;
            }
            if (confidence < config_.min_activation_confidence) {
                metrics_.confidence_suppressions++;
            }
        }

        // Track activations
        if (filtered_state >= StallProtectionState::STALL_WARNING) {
            total_activations_++;

            ActivationHistoryEntry activation;
            activation.timestamp = std::chrono::steady_clock::now();
            activation.was_activated = true;
            activation.confidence = confidence;
            activation.reason = getActivationReason(filtered_state, turbulence, maneuver);
            activation_history_.push_back(activation);
        }
    }

    void adaptFilters(bool make_less_conservative) {
        if (make_less_conservative) {
            // Reduce filter time constants
            config_.aoa_filter_tau = std::max(0.3, config_.aoa_filter_tau * 0.9);
            config_.activation_delay_sec = std::max(0.3, config_.activation_delay_sec * 0.9);
        } else {
            // Increase filter time constants
            config_.aoa_filter_tau = std::min(2.0, config_.aoa_filter_tau * 1.1);
            config_.activation_delay_sec = std::min(2.0, config_.activation_delay_sec * 1.1);
        }

        // Reinitialize filters with new parameters
        initializeFilters();
    }

    void cleanActivationHistory() {
        auto now = std::chrono::steady_clock::now();

        activation_history_.erase(
            std::remove_if(activation_history_.begin(), activation_history_.end(),
                [now](const ActivationHistoryEntry& entry) {
                    double elapsed = std::chrono::duration<double>(
                        now - entry.timestamp).count();
                    return elapsed > 60.0; // Remove entries older than 1 minute
                }),
            activation_history_.end()
        );
    }

    std::string getActivationReason(StallProtectionState state, bool turbulence, bool maneuver) {
        std::string reason = "Stall protection activated: ";

        switch (state) {
            case StallProtectionState::STALL_WARNING:
                reason += "Stall warning";
                break;
            case StallProtectionState::STALL_PROTECTION:
                reason += "Stick pusher";
                break;
            case StallProtectionState::STALLED:
                reason += "Stalled";
                break;
            default:
                reason += "Unknown";
        }

        if (turbulence) {
            reason += " (turbulence detected)";
        }
        if (maneuver) {
            reason += " (maneuver detected)";
        }

        return reason;
    }

    void logStateChange(StallProtectionState from, StallProtectionState to,
                       const FilteredState& filtered) {
        std::string message = "Nuisance prevention: State change from " +
                            stateToString(from) + " to " + stateToString(to) +
                            " (confidence: " + std::to_string(filtered.overall_confidence * 100) + "%)";

        if (filtered.turbulence_detected) {
            message += " [TURBULENCE]";
        }
        if (filtered.maneuver_detected) {
            message += " [MANEUVER]";
        }
        if (!filtered.allow_stick_pusher && to >= StallProtectionState::STALL_PROTECTION) {
            message += " [PUSHER SUPPRESSED]";
        }

        AP_LOG_INFO(Subsystem::STALL_PROTECTION, message);
    }

    std::string stateToString(StallProtectionState state) {
        switch (state) {
            case StallProtectionState::NORMAL: return "NORMAL";
            case StallProtectionState::APPROACHING_STALL: return "APPROACHING";
            case StallProtectionState::STALL_WARNING: return "WARNING";
            case StallProtectionState::STALL_PROTECTION: return "PROTECTION";
            case StallProtectionState::STALLED: return "STALLED";
            default: return "UNKNOWN";
        }
    }

    // Configuration
    FilterConfig config_;

    // Filters
    std::unique_ptr<LowPassFilter> aoa_filter_;
    std::unique_ptr<LowPassFilter> airspeed_filter_;
    std::unique_ptr<LowPassFilter> pitch_rate_filter_;
    std::unique_ptr<LowPassFilter> load_factor_filter_;
    std::unique_ptr<RateLimiter> aoa_rate_limiter_;
    std::unique_ptr<RateLimiter> speed_rate_limiter_;
    std::unique_ptr<HysteresisLogic> warning_hysteresis_;
    std::unique_ptr<HysteresisLogic> pusher_hysteresis_;

    // Filtered values
    double filtered_aoa_;
    double filtered_aoa_rate_;
    double filtered_airspeed_;
    double filtered_speed_rate_;
    double filtered_pitch_rate_;
    double filtered_load_factor_;

    // State tracking
    bool initialized_;
    StallProtectionState current_raw_state_;
    StallProtectionState current_filtered_state_;
    std::chrono::steady_clock::time_point last_update_time_;
    std::chrono::steady_clock::time_point maneuver_detected_time_;

    // History
    std::deque<StateHistoryEntry> state_history_;
    std::vector<ActivationHistoryEntry> activation_history_;

    // Metrics
    int false_positive_count_;
    int true_positive_count_;
    int total_activations_;
    Metrics metrics_;
};

// Factory function
std::unique_ptr<NuisancePreventionSystem> createNuisancePreventionSystem() {
    return std::make_unique<NuisancePreventionSystem>();
}

} // namespace ap