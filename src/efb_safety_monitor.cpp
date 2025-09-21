#include "efb_interface.h"
#include <algorithm>
#include <cmath>
#include <sstream>

namespace avionics {

EFBSafetyMonitor::EFBSafetyMonitor(const SafetyConfig& config)
    : config_(config) {
}

EFBSafetyMonitor::SafetyStatus EFBSafetyMonitor::validate_efb_data(
    const EFBInterface& efb) const {

    SafetyStatus status;
    status.last_validation = std::chrono::system_clock::now();

    // Check connection status
    if (!efb.is_connected()) {
        status.warnings.push_back("EFB disconnected");
        return status;
    }

    // Check data age
    auto stats = efb.get_statistics();
    auto data_age = std::chrono::system_clock::now() - stats.last_sync_time;
    if (data_age > config_.max_data_age) {
        status.warnings.push_back("EFB data stale - last sync: " +
            std::to_string(std::chrono::duration_cast<std::chrono::minutes>(data_age).count()) +
            " minutes ago");
        status.data_current = false;
    } else {
        status.data_current = true;
    }

    // Validate weight and balance if available
    if (auto wb = efb.get_weight_balance()) {
        if (config_.require_weight_balance_validation) {
            status.weight_balance_valid = validate_weight_balance_limits(*wb);
            if (!status.weight_balance_valid) {
                status.warnings.push_back("Weight and balance validation failed");
            }
        }
    }

    // Validate performance data if available
    if (auto perf = efb.get_performance_data()) {
        if (config_.require_performance_crosscheck) {
            status.performance_valid = validate_performance_limits(*perf);
            if (!status.performance_valid) {
                status.warnings.push_back("Performance data validation failed");
            }
        }
    }

    // Check sync status
    auto sync_status = efb.get_sync_status();
    if (sync_status == EFBSyncStatus::ERROR) {
        status.warnings.push_back("EFB synchronization error");
    } else if (sync_status == EFBSyncStatus::PARTIAL_SYNC) {
        status.cautions.push_back("EFB partial synchronization");
    }

    // Check sync success rate
    if (stats.sync_success_rate < 0.9) {
        status.warnings.push_back("Low EFB sync success rate: " +
            std::to_string(static_cast<int>(stats.sync_success_rate * 100)) + "%");
    }

    current_status_ = status;
    return status;
}

bool EFBSafetyMonitor::validate_flight_plan_consistency(
    const FlightPlan& efb_plan,
    const FlightPlan& fms_plan) const {

    // Check critical fields match
    if (efb_plan.departure_airport != fms_plan.departure_airport) {
        active_warnings_.push_back("EFB/FMS departure airport mismatch");
        return false;
    }

    if (efb_plan.destination_airport != fms_plan.destination_airport) {
        active_warnings_.push_back("EFB/FMS destination airport mismatch");
        return false;
    }

    // Check waypoint count
    if (efb_plan.waypoints.size() != fms_plan.waypoints.size()) {
        active_warnings_.push_back("EFB/FMS waypoint count mismatch");
        return false;
    }

    // Check each waypoint
    for (size_t i = 0; i < efb_plan.waypoints.size(); i++) {
        const auto& efb_wp = efb_plan.waypoints[i];
        const auto& fms_wp = fms_plan.waypoints[i];

        if (efb_wp.id != fms_wp.id) {
            active_warnings_.push_back("Waypoint mismatch at position " +
                std::to_string(i + 1) + ": EFB=" + efb_wp.id + " FMS=" + fms_wp.id);
            return false;
        }

        // Check position consistency if both have lat/lon
        if (efb_wp.latitude != 0 && efb_wp.longitude != 0 &&
            fms_wp.latitude != 0 && fms_wp.longitude != 0) {

            double distance = calculate_distance(efb_wp.latitude, efb_wp.longitude,
                                               fms_wp.latitude, fms_wp.longitude);

            if (distance > 0.1) {  // 0.1 nm tolerance
                active_warnings_.push_back("Waypoint position mismatch for " + efb_wp.id);
                return false;
            }
        }

        // Check altitude constraints
        if (efb_wp.altitude_constraint && fms_wp.altitude_constraint) {
            if (std::abs(efb_wp.altitude_constraint->min_altitude_ft -
                        fms_wp.altitude_constraint->min_altitude_ft) > 100) {
                active_warnings_.push_back("Altitude constraint mismatch for " + efb_wp.id);
                return false;
            }
        }
    }

    // Check performance parameters
    if (std::abs(efb_plan.cruise_altitude_ft - fms_plan.cruise_altitude_ft) > 1000) {
        active_warnings_.push_back("Cruise altitude mismatch");
        return false;
    }

    return true;
}

bool EFBSafetyMonitor::validate_chart_currency(const ChartData& chart) const {
    auto now = std::chrono::system_clock::now();

    // Check if chart is expired
    if (chart.expiration_date < now) {
        active_warnings_.push_back("Chart " + chart.chart_id + " is expired");
        return false;
    }

    // Check if chart is not yet effective
    if (chart.effective_date > now) {
        active_warnings_.push_back("Chart " + chart.chart_id + " is not yet effective");
        return false;
    }

    // Warn if chart expires soon (within 30 days)
    auto time_to_expiry = chart.expiration_date - now;
    auto days_to_expiry = std::chrono::duration_cast<std::chrono::hours>(time_to_expiry).count() / 24;

    if (days_to_expiry < 30) {
        std::stringstream ss;
        ss << "Chart " << chart.chart_id << " expires in " << days_to_expiry << " days";
        const_cast<std::vector<std::string>&>(active_warnings_).push_back(ss.str());
    }

    return config_.require_chart_currency ? (chart.expiration_date > now) : true;
}

bool EFBSafetyMonitor::validate_weight_balance(const WeightBalanceData& wb,
                                              const WeightBalanceData& calculated) const {

    // Check weight consistency
    double weight_error = std::abs(wb.takeoff_weight_kg - calculated.takeoff_weight_kg);
    if (weight_error > config_.max_weight_deviation_kg) {
        std::stringstream ss;
        ss << "Weight discrepancy: " << std::fixed << std::setprecision(0)
           << weight_error << " kg";
        const_cast<std::vector<std::string>&>(active_warnings_).push_back(ss.str());
        return false;
    }

    // Check CG consistency
    double cg_error = std::abs(wb.current_cg_percent - calculated.current_cg_percent);
    if (cg_error > config_.max_cg_deviation_percent) {
        std::stringstream ss;
        ss << "CG discrepancy: " << std::fixed << std::setprecision(1)
           << cg_error << "%";
        const_cast<std::vector<std::string>&>(active_warnings_).push_back(ss.str());
        return false;
    }

    // Validate against limits
    if (wb.takeoff_weight_kg > wb.max_takeoff_weight_kg) {
        active_warnings_.push_back("Takeoff weight exceeds maximum");
        return false;
    }

    if (wb.landing_weight_kg > wb.max_landing_weight_kg) {
        active_warnings_.push_back("Landing weight exceeds maximum");
        return false;
    }

    if (wb.zero_fuel_weight_kg > wb.max_zero_fuel_weight_kg) {
        active_warnings_.push_back("Zero fuel weight exceeds maximum");
        return false;
    }

    // Check CG within envelope
    bool cg_valid = validate_cg_envelope(wb.takeoff_weight_kg,
                                        wb.current_cg_percent,
                                        wb.cg_envelope);
    if (!cg_valid) {
        active_warnings_.push_back("CG outside allowable envelope");
        return false;
    }

    return true;
}

bool EFBSafetyMonitor::validate_performance(const PerformanceData& efb_perf,
                                          const PerformanceData& calculated) const {

    // Validate V-speeds
    if (std::abs(efb_perf.takeoff.v1_speed_kts - calculated.takeoff.v1_speed_kts) >
        config_.max_speed_deviation_kts) {
        std::stringstream ss;
        ss << "V1 speed mismatch: EFB=" << efb_perf.takeoff.v1_speed_kts
           << " Calculated=" << calculated.takeoff.v1_speed_kts;
        const_cast<std::vector<std::string>&>(active_warnings_).push_back(ss.str());
        return false;
    }

    if (std::abs(efb_perf.takeoff.vr_speed_kts - calculated.takeoff.vr_speed_kts) >
        config_.max_speed_deviation_kts) {
        active_warnings_.push_back("VR speed mismatch");
        return false;
    }

    if (std::abs(efb_perf.takeoff.v2_speed_kts - calculated.takeoff.v2_speed_kts) >
        config_.max_speed_deviation_kts) {
        active_warnings_.push_back("V2 speed mismatch");
        return false;
    }

    // Validate takeoff distance (allow 10% tolerance)
    double tod_error = std::abs(efb_perf.takeoff.takeoff_distance_m -
                               calculated.takeoff.takeoff_distance_m);
    double tod_tolerance = calculated.takeoff.takeoff_distance_m * 0.1;

    if (tod_error > tod_tolerance) {
        std::stringstream ss;
        ss << "Takeoff distance mismatch: " << std::fixed << std::setprecision(0)
           << tod_error << "m";
        const_cast<std::vector<std::string>&>(active_warnings_).push_back(ss.str());
        return false;
    }

    // Validate landing speeds
    if (std::abs(efb_perf.landing.vref_speed_kts - calculated.landing.vref_speed_kts) >
        config_.max_speed_deviation_kts) {
        active_warnings_.push_back("VREF speed mismatch");
        return false;
    }

    // Check for reasonable values
    if (efb_perf.takeoff.v1_speed_kts < 80 || efb_perf.takeoff.v1_speed_kts > 200) {
        active_warnings_.push_back("V1 speed outside reasonable range");
        return false;
    }

    if (efb_perf.takeoff.takeoff_distance_m < 500 ||
        efb_perf.takeoff.takeoff_distance_m > 5000) {
        active_warnings_.push_back("Takeoff distance outside reasonable range");
        return false;
    }

    return true;
}

void EFBSafetyMonitor::monitor_data_age(const EFBInterface& efb) {
    auto stats = efb.get_statistics();
    auto age = std::chrono::system_clock::now() - stats.last_sync_time;

    if (age > config_.max_data_age) {
        std::stringstream ss;
        ss << "EFB data age exceeds limit: "
           << std::chrono::duration_cast<std::chrono::minutes>(age).count()
           << " minutes";
        active_warnings_.push_back(ss.str());
    } else if (age > config_.max_data_age / 2) {
        std::stringstream ss;
        ss << "EFB data becoming stale: "
           << std::chrono::duration_cast<std::chrono::minutes>(age).count()
           << " minutes old";
        const_cast<SafetyStatus&>(current_status_).cautions.push_back(ss.str());
    }
}

void EFBSafetyMonitor::monitor_sync_status(const EFBInterface& efb) {
    auto status = efb.get_sync_status();
    auto stats = efb.get_statistics();

    switch (status) {
        case EFBSyncStatus::DISCONNECTED:
            active_warnings_.push_back("EFB disconnected - no data synchronization");
            break;

        case EFBSyncStatus::ERROR:
            active_warnings_.push_back("EFB synchronization error");
            break;

        case EFBSyncStatus::PARTIAL_SYNC:
            const_cast<SafetyStatus&>(current_status_).cautions.push_back(
                "EFB partial synchronization - some data may be outdated");
            break;

        case EFBSyncStatus::SYNCING:
            // Normal state during sync
            break;

        case EFBSyncStatus::SYNCHRONIZED:
            // Check sync quality
            if (stats.sync_success_rate < 0.95) {
                std::stringstream ss;
                ss << "EFB sync reliability degraded: "
                   << std::fixed << std::setprecision(1)
                   << (stats.sync_success_rate * 100) << "% success rate";
                const_cast<SafetyStatus&>(current_status_).cautions.push_back(ss.str());
            }
            break;
    }

    // Check for excessive sync failures
    if (stats.sync_failures > 10) {
        std::stringstream ss;
        ss << "Excessive EFB sync failures: " << stats.sync_failures;
        active_warnings_.push_back(ss.str());
    }
}

std::vector<std::string> EFBSafetyMonitor::get_active_warnings() const {
    return active_warnings_;
}

bool EFBSafetyMonitor::validate_weight_balance_limits(const WeightBalanceData& wb) const {
    // Basic limit checks
    if (wb.takeoff_weight_kg <= 0 || wb.takeoff_weight_kg > 1000000) {
        return false;  // Unreasonable weight
    }

    if (wb.current_cg_percent < 0 || wb.current_cg_percent > 100) {
        return false;  // Invalid CG percentage
    }

    // Check weight relationships
    if (wb.zero_fuel_weight_kg > wb.takeoff_weight_kg) {
        return false;  // ZFW cannot exceed TOW
    }

    if (wb.landing_weight_kg > wb.takeoff_weight_kg) {
        return false;  // LW cannot exceed TOW (without refueling)
    }

    if (wb.basic_empty_weight_kg > wb.zero_fuel_weight_kg) {
        return false;  // BEW cannot exceed ZFW
    }

    // Validate max weights are reasonable
    if (wb.max_takeoff_weight_kg < wb.basic_empty_weight_kg) {
        return false;  // MTOW must be greater than BEW
    }

    return true;
}

bool EFBSafetyMonitor::validate_performance_limits(const PerformanceData& perf) const {
    // Validate speed relationships
    if (perf.takeoff.v1_speed_kts >= perf.takeoff.vr_speed_kts) {
        return false;  // V1 must be less than VR
    }

    if (perf.takeoff.vr_speed_kts >= perf.takeoff.v2_speed_kts) {
        return false;  // VR must be less than V2
    }

    // Validate reasonable ranges
    if (perf.takeoff.takeoff_distance_m < 100 || perf.takeoff.takeoff_distance_m > 10000) {
        return false;  // Unreasonable takeoff distance
    }

    if (perf.landing.landing_distance_m < 100 || perf.landing.landing_distance_m > 10000) {
        return false;  // Unreasonable landing distance
    }

    if (perf.cruise.fuel_burn_kg_per_hr < 100 || perf.cruise.fuel_burn_kg_per_hr > 50000) {
        return false;  // Unreasonable fuel burn
    }

    return true;
}

bool EFBSafetyMonitor::validate_cg_envelope(double weight_kg,
                                           double cg_percent,
                                           const WeightBalanceData::CGEnvelope& envelope) const {
    // Find CG limits for current weight by interpolation
    double forward_limit = interpolate_cg_limit(weight_kg, envelope.forward_limit);
    double aft_limit = interpolate_cg_limit(weight_kg, envelope.aft_limit);

    if (forward_limit < 0 || aft_limit < 0) {
        return false;  // Could not determine limits
    }

    return cg_percent >= forward_limit && cg_percent <= aft_limit;
}

double EFBSafetyMonitor::interpolate_cg_limit(double weight_kg,
                                             const std::vector<std::pair<double, double>>& limits) const {
    if (limits.empty()) return -1;

    // Find bracketing points
    for (size_t i = 1; i < limits.size(); i++) {
        if (weight_kg <= limits[i].first) {
            // Interpolate between i-1 and i
            double w1 = limits[i-1].first;
            double cg1 = limits[i-1].second;
            double w2 = limits[i].first;
            double cg2 = limits[i].second;

            double fraction = (weight_kg - w1) / (w2 - w1);
            return cg1 + fraction * (cg2 - cg1);
        }
    }

    // Weight is beyond the envelope
    return limits.back().second;
}

double EFBSafetyMonitor::calculate_distance(double lat1, double lon1,
                                          double lat2, double lon2) const {
    // Haversine formula for great circle distance
    const double R = 3440.065;  // Earth radius in nautical miles
    const double deg_to_rad = M_PI / 180.0;

    double dlat = (lat2 - lat1) * deg_to_rad;
    double dlon = (lon2 - lon1) * deg_to_rad;

    double a = std::sin(dlat/2) * std::sin(dlat/2) +
               std::cos(lat1 * deg_to_rad) * std::cos(lat2 * deg_to_rad) *
               std::sin(dlon/2) * std::sin(dlon/2);

    double c = 2 * std::atan2(std::sqrt(a), std::sqrt(1-a));

    return R * c;
}

}  // namespace avionics