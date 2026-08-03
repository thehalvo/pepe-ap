#include "rnp_rnav_approach_system.h"
#include <cmath>
#include <algorithm>
#include <sstream>
#include <iomanip>

namespace ap {

namespace {
    // Constants for RNP calculations
    constexpr double METERS_TO_NM = 0.000539957;
    constexpr double NM_TO_METERS = 1852.0;
    constexpr double FT_TO_METERS = 0.3048;
    constexpr double METERS_TO_FT = 3.28084;
    
    // RNP value mappings
    double getRNPValueNM(RNPValue rnp) {
        switch (rnp) {
            case RNPValue::RNP_10: return 10.0;
            case RNPValue::RNP_4: return 4.0;
            case RNPValue::RNP_2: return 2.0;
            case RNPValue::RNP_1: return 1.0;
            case RNPValue::RNP_0_3: return 0.3;
            case RNPValue::RNP_0_1: return 0.1;
            default: return 1.0;
        }
    }
    
    double calculateDistanceInternal(double lat1_deg, double lon1_deg, double lat2_deg, double lon2_deg) {
        const double R = 3440.065;
        double lat1 = lat1_deg * M_PI / 180.0;
        double lat2 = lat2_deg * M_PI / 180.0;
        double dlat = lat2 - lat1;
        double dlon = (lon2_deg - lon1_deg) * M_PI / 180.0;

        double a = sin(dlat/2) * sin(dlat/2) +
                   cos(lat1) * cos(lat2) * sin(dlon/2) * sin(dlon/2);
        double c = 2 * atan2(sqrt(a), sqrt(1-a));
        return R * c;
    }

    double calculateBearingInternal(double lat1_deg, double lon1_deg, double lat2_deg, double lon2_deg) {
        double lat1 = lat1_deg * M_PI / 180.0;
        double lat2 = lat2_deg * M_PI / 180.0;
        double dlon = (lon2_deg - lon1_deg) * M_PI / 180.0;

        double y = sin(dlon) * cos(lat2);
        double x = cos(lat1) * sin(lat2) - sin(lat1) * cos(lat2) * cos(dlon);
        double bearing = atan2(y, x) * 180.0 / M_PI;

        return fmod(bearing + 360.0, 360.0);
    }

    double calculateDistance(const GeoPosition& pos1, const GeoPosition& pos2) {
        return calculateDistanceInternal(pos1.latitude, pos1.longitude, pos2.latitude, pos2.longitude);
    }

    double calculateDistance(const Position& pos1, const Position& pos2) {
        return calculateDistanceInternal(pos1.latitude_degrees, pos1.longitude_degrees,
                                        pos2.latitude_degrees, pos2.longitude_degrees);
    }

    double calculateDistance(const GeoPosition& pos1, const Position& pos2) {
        return calculateDistanceInternal(pos1.latitude, pos1.longitude,
                                        pos2.latitude_degrees, pos2.longitude_degrees);
    }

    double calculateBearing(const GeoPosition& pos1, const GeoPosition& pos2) {
        return calculateBearingInternal(pos1.latitude, pos1.longitude, pos2.latitude, pos2.longitude);
    }

    double calculateBearing(const Position& pos1, const Position& pos2) {
        return calculateBearingInternal(pos1.latitude_degrees, pos1.longitude_degrees,
                                       pos2.latitude_degrees, pos2.longitude_degrees);
    }

    double calculateBearing(const GeoPosition& pos1, const Position& pos2) {
        return calculateBearingInternal(pos1.latitude, pos1.longitude,
                                       pos2.latitude_degrees, pos2.longitude_degrees);
    }

    double calculateCrossTrackError(const GeoPosition& current,
                                   const Position& start,
                                   const Position& end) {
        GeoPosition gstart{start.latitude_degrees, start.longitude_degrees, 0.0};
        GeoPosition gend{end.latitude_degrees, end.longitude_degrees, 0.0};
        double d13 = calculateDistance(gstart, current);
        double bearing13 = calculateBearing(gstart, current) * M_PI / 180.0;
        double bearing12 = calculateBearing(gstart, gend) * M_PI / 180.0;

        double xtk = asin(sin(d13/3440.065) * sin(bearing12 - bearing13)) * 3440.065;
        return xtk;
    }
}

//=============================================================================
// RNPRNAVApproachSystem Implementation
//=============================================================================

RNPRNAVApproachSystem::RNPRNAVApproachSystem(const RNPApproachConfig& config)
    : config_(config) {
    performance_history_.reserve(300); // 5 minutes at 1Hz
}

RNPRNAVApproachSystem::~RNPRNAVApproachSystem() = default;

StatusCode RNPRNAVApproachSystem::initialize(
    std::shared_ptr<NavigationDatabaseManager> nav_database,
    std::shared_ptr<FMSInterface> fms_interface,
    std::shared_ptr<autopilot::sensors::GPSINSTightlyCoupledIntegration> gps_ins) {
    
    if (!nav_database || !fms_interface || !gps_ins) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    nav_database_ = nav_database;
    fms_interface_ = fms_interface;
    gps_ins_ = gps_ins;
    
    // Initialize performance monitoring
    current_performance_ = NavigationPerformance{};
    current_performance_.required_rnp_nm = 1.0; // Default RNP 1
    current_performance_.rnp_level = RNPValue::RNP_1;
    current_performance_.containment_status = RNPContainmentStatus::NOT_MONITORED;
    
    // Initialize guidance
    current_guidance_ = RNPApproachGuidance{};
    current_guidance_.current_phase = RNPApproachPhase::INACTIVE;
    
    // Perform self-test
    auto test_result = performBuiltInTest();
    if (test_result != StatusCode::SUCCESS) {
        return test_result;
    }
    
    certification_log_.push_back("RNP/RNAV Approach System initialized successfully");
    
    return StatusCode::SUCCESS;
}

StatusCode RNPRNAVApproachSystem::loadApproachProcedure(
    const RNPApproachProcedure& procedure) {
    
    // Validate procedure
    auto validation_result = validateProcedure(procedure);
    if (validation_result != StatusCode::SUCCESS) {
        return validation_result;
    }
    
    // Check aircraft capability
    if (procedure.authorization_required && !config_.rf_leg_capable) {
        certification_log_.push_back("RNP AR approach requires RF leg capability");
        return StatusCode::ERROR_NOT_SUPPORTED;
    }
    
    if (procedure.approach_type == RNAVApproachType::LNAV_VNAV && !config_.vnav_capable) {
        certification_log_.push_back("LNAV/VNAV approach requires VNAV capability");
        return StatusCode::ERROR_NOT_SUPPORTED;
    }
    
    if (procedure.approach_type == RNAVApproachType::LPV && !config_.sbas_capable) {
        certification_log_.push_back("LPV approach requires SBAS capability");
        return StatusCode::ERROR_NOT_SUPPORTED;
    }
    
    // Load procedure
    loaded_procedure_ = procedure;
    active_segment_index_ = 0;
    active_waypoint_index_ = 0;
    
    // Log for certification
    std::stringstream log_entry;
    log_entry << "Loaded approach procedure: " << procedure.procedure_id
              << " Type: " << static_cast<int>(procedure.approach_type)
              << " RNP AR: " << (procedure.authorization_required ? "Yes" : "No");
    certification_log_.push_back(log_entry.str());
    
    return StatusCode::SUCCESS;
}

StatusCode RNPRNAVApproachSystem::armApproach(RNAVApproachType approach_type) {
    if (!loaded_procedure_.has_value()) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    
    if (loaded_procedure_->approach_type != approach_type) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    approach_armed_ = true;
    current_phase_ = RNPApproachPhase::ARMED;
    
    certification_log_.push_back("RNP/RNAV approach armed");
    event_counters_["approach_armed"]++;
    
    return StatusCode::SUCCESS;
}

StatusCode RNPRNAVApproachSystem::activateApproach() {
    if (!approach_armed_ || !loaded_procedure_.has_value()) {
        return StatusCode::ERROR_INVALID_MODE;
    }
    
    approach_active_ = true;
    current_phase_ = RNPApproachPhase::INITIAL_APPROACH;
    
    // Initialize performance monitoring
    current_performance_.containment_status = RNPContainmentStatus::NORMAL;
    last_performance_update_ = std::chrono::steady_clock::now();
    
    certification_log_.push_back("RNP/RNAV approach activated");
    event_counters_["approach_activated"]++;
    
    return StatusCode::SUCCESS;
}

StatusCode RNPRNAVApproachSystem::updateGuidance(const AircraftState& state) {
    auto start_time = std::chrono::steady_clock::now();
    
    if (!approach_active_ || !loaded_procedure_.has_value()) {
        return StatusCode::ERROR_INVALID_MODE;
    }
    
    // Update approach phase
    updateApproachPhase(state);
    
    // Calculate ANP and monitor containment
    double anp = calculateANP(state);
    current_performance_.horizontal_anp_nm = anp;
    
    // Get current RNP requirement
    if (active_segment_index_ < loaded_procedure_->segments.size()) {
        const auto& segment = loaded_procedure_->segments[active_segment_index_];
        current_performance_.rnp_level = segment.required_rnp;
        current_performance_.required_rnp_nm = (segment.required_rnp == RNPValue::RNP_CUSTOM) 
            ? segment.custom_rnp_value 
            : getRNPValueNM(segment.required_rnp);
    }
    
    // Monitor RNP containment
    monitorRNPContainment(anp, current_performance_.required_rnp_nm);
    
    // Calculate guidance
    RNPApproachGuidance new_guidance;
    new_guidance.current_phase = current_phase_;
    new_guidance.timestamp = std::chrono::steady_clock::now();
    
    // Calculate lateral guidance
    auto lateral_result = calculateLateralGuidance(state, new_guidance);
    if (lateral_result != StatusCode::SUCCESS) {
        new_guidance.lateral_guidance_valid = false;
    }
    
    // Calculate vertical guidance if available
    if (loaded_procedure_->approach_type == RNAVApproachType::LNAV_VNAV ||
        loaded_procedure_->approach_type == RNAVApproachType::LPV) {
        auto vertical_result = calculateVerticalGuidance(state, new_guidance);
        new_guidance.vertical_guidance_available = (vertical_result == StatusCode::SUCCESS);
    }
    
    // Update guidance with mutex protection
    {
        std::lock_guard<std::mutex> lock(guidance_mutex_);
        current_guidance_ = new_guidance;
    }
    
    // Log performance
    logPerformanceData(current_performance_);
    
    // Update timing metrics
    auto end_time = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time);
    timing_metrics_["guidance_update_us"] = duration.count();
    
    return StatusCode::SUCCESS;
}

RNPApproachGuidance RNPRNAVApproachSystem::getGuidance() const {
    std::lock_guard<std::mutex> lock(guidance_mutex_);
    return current_guidance_;
}

NavigationPerformance RNPRNAVApproachSystem::getPerformanceMetrics() const {
    return current_performance_;
}

bool RNPRNAVApproachSystem::isApproachActive() const {
    return approach_active_.load();
}

RNPApproachPhase RNPRNAVApproachSystem::getCurrentPhase() const {
    return current_phase_.load();
}

StatusCode RNPRNAVApproachSystem::executeMissedApproach() {
    if (!approach_active_) {
        return StatusCode::ERROR_INVALID_MODE;
    }
    
    current_phase_ = RNPApproachPhase::MISSED_APPROACH;
    
    // Find missed approach segment
    if (loaded_procedure_.has_value()) {
        for (size_t i = 0; i < loaded_procedure_->segments.size(); ++i) {
            if (loaded_procedure_->segments[i].segment_name == "MISSED") {
                active_segment_index_ = i;
                active_waypoint_index_ = 0;
                break;
            }
        }
    }
    
    certification_log_.push_back("Missed approach executed");
    event_counters_["missed_approach_executed"]++;
    
    return StatusCode::SUCCESS;
}

std::optional<RNPApproachProcedure> RNPRNAVApproachSystem::getLoadedProcedure() const {
    return loaded_procedure_;
}

StatusCode RNPRNAVApproachSystem::coupleToAutopilot(AutopilotFlightDirector& autopilot) {
    if (!approach_active_) {
        return StatusCode::ERROR_INVALID_MODE;
    }
    
    // Set autopilot to appropriate approach mode
    AutopilotMode ap_mode;
    switch (loaded_procedure_->approach_type) {
        case RNAVApproachType::LNAV:
            ap_mode = AutopilotMode::APPROACH_LNAV;
            break;
        case RNAVApproachType::LNAV_VNAV:
        case RNAVApproachType::LPV:
            ap_mode = AutopilotMode::APPROACH_VNAV;
            break;
        default:
            ap_mode = AutopilotMode::APPROACH;
    }
    
    auto result = autopilot.engageMode(ap_mode);
    if (result == StatusCode::SUCCESS) {
        coupled_to_autopilot_ = true;
        current_guidance_.guidance_coupled_to_autopilot = true;
    }
    
    return result;
}

StatusCode RNPRNAVApproachSystem::decoupleFromAutopilot() {
    coupled_to_autopilot_ = false;
    current_guidance_.guidance_coupled_to_autopilot = false;
    return StatusCode::SUCCESS;
}

bool RNPRNAVApproachSystem::isRFLegRequired() const {
    if (!loaded_procedure_.has_value() || 
        active_segment_index_ >= loaded_procedure_->segments.size()) {
        return false;
    }
    
    const auto& segment = loaded_procedure_->segments[active_segment_index_];
    return segment.rf_leg_required;
}

StatusCode RNPRNAVApproachSystem::getDeviationDisplay(
    double& lateral_deviation, 
    double& vertical_deviation) const {
    
    if (!approach_active_) {
        return StatusCode::ERROR_INVALID_MODE;
    }
    
    std::lock_guard<std::mutex> lock(guidance_mutex_);
    
    // Scale lateral deviation to CDI dots (-2 to +2)
    // Full scale deflection based on phase
    double fsd_nm = config_.max_allowed_fsd_nm;
    if (current_phase_ == RNPApproachPhase::FINAL_APPROACH) {
        fsd_nm = std::min(fsd_nm, current_performance_.required_rnp_nm);
    }
    
    lateral_deviation = std::clamp(
        current_guidance_.cross_track_error_nm / fsd_nm * 2.0,
        -2.0, 2.0);
    
    // Scale vertical deviation to VDI dots (-2 to +2)
    if (current_guidance_.vertical_guidance_available) {
        const double fsd_ft = 150.0; // Standard VDI scaling
        vertical_deviation = std::clamp(
            current_guidance_.vertical_deviation_ft / fsd_ft * 2.0,
            -2.0, 2.0);
    } else {
        vertical_deviation = 0.0;
    }
    
    return StatusCode::SUCCESS;
}

StatusCode RNPRNAVApproachSystem::performBuiltInTest() {
    // Test navigation database connectivity
    if (!nav_database_->isDatabaseCurrent()) {
        return StatusCode::ERROR_SELF_TEST_FAILURE;
    }
    
    // Test GPS/INS health
    if (!gps_ins_->isHealthy()) {
        return StatusCode::ERROR_SELF_TEST_FAILURE;
    }
    
    // Test FMS interface
    if (fms_interface_->getFMSStatus().system_operational == false) {
        return StatusCode::ERROR_SELF_TEST_FAILURE;
    }
    
    certification_log_.push_back("Built-in test passed");
    return StatusCode::SUCCESS;
}

std::map<std::string, std::string> RNPRNAVApproachSystem::getCertificationEvidence() const {
    std::map<std::string, std::string> evidence;
    
    // Timing metrics
    for (const auto& [key, value] : timing_metrics_) {
        evidence["timing_" + key] = std::to_string(value);
    }
    
    // Event counters
    for (const auto& [key, count] : event_counters_) {
        evidence["event_" + key] = std::to_string(count);
    }
    
    // Performance statistics
    if (!performance_history_.empty()) {
        double max_anp = 0.0;
        double avg_anp = 0.0;
        for (const auto& perf : performance_history_) {
            max_anp = std::max(max_anp, perf.horizontal_anp_nm);
            avg_anp += perf.horizontal_anp_nm;
        }
        avg_anp /= performance_history_.size();
        
        evidence["max_anp_nm"] = std::to_string(max_anp);
        evidence["avg_anp_nm"] = std::to_string(avg_anp);
        evidence["performance_samples"] = std::to_string(performance_history_.size());
    }
    
    // Certification log
    std::stringstream log_summary;
    for (const auto& entry : certification_log_) {
        log_summary << entry << "\n";
    }
    evidence["certification_log"] = log_summary.str();
    
    return evidence;
}

double RNPRNAVApproachSystem::calculateANP(const AircraftState& state) {
    // Get navigation solution from GPS/INS
    auto nav_solution = gps_ins_->getNavigationSolution();
    
    // Calculate components of Total System Error (TSE)
    
    // Navigation System Error (NSE) - from GPS/INS uncertainty
    double nse_nm = nav_solution.position_uncertainty_m.head<2>().norm() * METERS_TO_NM;
    current_performance_.navigation_system_error_nm = nse_nm;
    
    // Path Definition Error (PDE) - database and computation error
    // Simplified: use fixed value based on database quality
    double pde_nm = 0.05; // 50m typical database error
    current_performance_.path_definition_error_nm = pde_nm;
    
    // Flight Technical Error (FTE) - path following error
    double fte_nm = 0.0;
    if (current_guidance_.lateral_guidance_valid) {
        fte_nm = std::abs(current_guidance_.cross_track_error_nm);
    }
    current_performance_.flight_technical_error_nm = fte_nm;
    
    // Total System Error (TSE)
    double tse_nm = sqrt(nse_nm * nse_nm + pde_nm * pde_nm + fte_nm * fte_nm);
    current_performance_.total_system_error_nm = tse_nm;
    
    // ANP calculation (95% containment)
    // Simplified: use 2-sigma bound
    double anp_nm = 2.0 * nse_nm + pde_nm;
    
    // Update integrity parameters
    current_performance_.horizontal_protection_level_nm = 
        nav_solution.position_uncertainty_m.head<2>().norm() * METERS_TO_NM * 5.33; // 99.99%
    current_performance_.vertical_protection_level_ft = 
        nav_solution.position_uncertainty_m.z() * METERS_TO_FT * 5.33;
    current_performance_.integrity_available = nav_solution.solution_valid;
    
    return anp_nm;
}

void RNPRNAVApproachSystem::monitorRNPContainment(double anp, double rnp) {
    double ratio = anp / rnp;
    current_performance_.containment_ratio = ratio;
    
    RNPContainmentStatus new_status;
    if (ratio > 1.0) {
        new_status = RNPContainmentStatus::EXCEEDED;
        consecutive_rnp_exceedances_++;
    } else if (ratio > config_.rnp_alert_threshold) {
        new_status = RNPContainmentStatus::WARNING;
        consecutive_rnp_exceedances_ = 0;
    } else if (ratio > config_.rnp_caution_threshold) {
        new_status = RNPContainmentStatus::CAUTION;
        consecutive_rnp_exceedances_ = 0;
    } else {
        new_status = RNPContainmentStatus::NORMAL;
        consecutive_rnp_exceedances_ = 0;
    }
    
    // Update containment status
    if (new_status != containment_status_) {
        containment_status_ = new_status;
        last_rnp_alert_ = std::chrono::steady_clock::now();
        
        // Log status change
        std::stringstream log_entry;
        log_entry << "RNP containment status changed to: " 
                  << static_cast<int>(new_status)
                  << " (ANP/RNP = " << ratio << ")";
        certification_log_.push_back(log_entry.str());
    }
    
    current_performance_.containment_status = new_status;
    
    // Calculate time to alert
    if (ratio < 1.0 && performance_history_.size() > 2) {
        // Simple linear prediction based on recent trend
        double prev_ratio = performance_history_.back().containment_ratio;
        double rate = (ratio - prev_ratio) / config_.performance_update_rate_hz;
        if (rate > 0) {
            current_performance_.time_to_alert_seconds = (1.0 - ratio) / rate;
        } else {
            current_performance_.time_to_alert_seconds = 999.0;
        }
    }
}

void RNPRNAVApproachSystem::updateApproachPhase(const AircraftState& state) {
    if (!loaded_procedure_.has_value()) {
        return;
    }
    
    GeoPosition current_pos{
        state.position.latitude,
        state.position.longitude,
        state.altitude
    };

    double dist_to_faf = calculateDistance(current_pos, loaded_procedure_->final_approach_point);
    double dist_to_map = calculateDistance(current_pos, loaded_procedure_->missed_approach_point);
    
    RNPApproachPhase new_phase = current_phase_;
    
    switch (current_phase_.load()) {
        case RNPApproachPhase::INITIAL_APPROACH:
            if (dist_to_faf < 2.0) { // Within 2nm of FAF
                new_phase = RNPApproachPhase::INTERMEDIATE_APPROACH;
            }
            break;
            
        case RNPApproachPhase::INTERMEDIATE_APPROACH:
            if (dist_to_faf < 0.5) { // Within 0.5nm of FAF
                new_phase = RNPApproachPhase::FINAL_APPROACH;
            }
            break;
            
        case RNPApproachPhase::FINAL_APPROACH:
            if (dist_to_map < 0.1 || // Within 0.1nm of MAP
                state.altitude < loaded_procedure_->decision_altitude) {
                // Would transition to missed or complete based on pilot action
            }
            break;
            
        default:
            break;
    }
    
    if (new_phase != current_phase_) {
        current_phase_ = new_phase;
        
        // Update active segment based on phase
        if (loaded_procedure_.has_value()) {
            for (size_t i = 0; i < loaded_procedure_->segments.size(); ++i) {
                const auto& segment = loaded_procedure_->segments[i];
                if ((new_phase == RNPApproachPhase::INITIAL_APPROACH && 
                     segment.segment_name.find("INITIAL") != std::string::npos) ||
                    (new_phase == RNPApproachPhase::INTERMEDIATE_APPROACH && 
                     segment.segment_name.find("INTERMEDIATE") != std::string::npos) ||
                    (new_phase == RNPApproachPhase::FINAL_APPROACH && 
                     segment.segment_name.find("FINAL") != std::string::npos)) {
                    active_segment_index_ = i;
                    active_waypoint_index_ = 0;
                    break;
                }
            }
        }
    }
}

StatusCode RNPRNAVApproachSystem::calculateLateralGuidance(
    const AircraftState& state,
    RNPApproachGuidance& guidance) {
    
    if (!loaded_procedure_.has_value() || 
        active_segment_index_ >= loaded_procedure_->segments.size()) {
        return StatusCode::ERROR_INVALID_MODE;
    }
    
    const auto& segment = loaded_procedure_->segments[active_segment_index_];
    if (active_waypoint_index_ >= segment.waypoints.size()) {
        return StatusCode::ERROR_INVALID_MODE;
    }
    
    const auto& waypoint = segment.waypoints[active_waypoint_index_];
    GeoPosition current_pos{
        state.position.latitude,
        state.position.longitude,
        state.altitude
    };

    if (waypoint.leg_type == LegType::RADIUS_TO_FIX && config_.rf_leg_capable) {
        return calculateRFLegGuidance(state, waypoint, guidance);
    }

    GeoPosition waypoint_geo{
        waypoint.position.latitude_degrees,
        waypoint.position.longitude_degrees,
        waypoint.position.altitude_msl
    };

    GeoPosition prev_geo = current_pos;
    if (active_waypoint_index_ > 0) {
        const auto& prev_waypoint = segment.waypoints[active_waypoint_index_ - 1];
        prev_geo = GeoPosition{
            prev_waypoint.position.latitude_degrees,
            prev_waypoint.position.longitude_degrees,
            prev_waypoint.position.altitude_msl
        };
    }

    guidance.desired_track = calculateBearing(prev_geo, waypoint_geo);
    guidance.active_waypoint_id = waypoint.identifier;

    GeoPosition path_start = prev_geo;
    GeoPosition path_end = waypoint_geo;
    if (active_waypoint_index_ == 0 && segment.waypoints.size() > 1) {
        const auto& next_waypoint = segment.waypoints[1];
        path_start = waypoint_geo;
        path_end = GeoPosition{
            next_waypoint.position.latitude_degrees,
            next_waypoint.position.longitude_degrees,
            next_waypoint.position.altitude_msl
        };
    }

    double d13 = calculateDistance(path_start, current_pos);
    double bearing13 = calculateBearing(path_start, current_pos) * M_PI / 180.0;
    double bearing12 = calculateBearing(path_start, path_end) * M_PI / 180.0;
    guidance.cross_track_error_nm = asin(sin(d13/3440.065) * sin(bearing12 - bearing13)) * 3440.065;
    
    // Calculate track angle error
    double current_track = state.track;
    guidance.track_angle_error_deg = guidance.desired_track - current_track;
    while (guidance.track_angle_error_deg > 180.0) guidance.track_angle_error_deg -= 360.0;
    while (guidance.track_angle_error_deg < -180.0) guidance.track_angle_error_deg += 360.0;
    
    // Calculate command heading with cross track correction
    double xtk_correction = std::clamp(guidance.cross_track_error_nm * 30.0, -45.0, 45.0);
    guidance.command_heading = guidance.desired_track - xtk_correction;
    while (guidance.command_heading < 0.0) guidance.command_heading += 360.0;
    while (guidance.command_heading >= 360.0) guidance.command_heading -= 360.0;
    
    // Calculate distance to waypoint
    guidance.distance_to_waypoint_nm = calculateDistance(current_pos, waypoint_geo);
    guidance.time_to_waypoint_sec = guidance.distance_to_waypoint_nm / 
                                   (state.ground_speed / 3600.0); // Convert knots to nm/s
    
    // Distance to threshold
    guidance.distance_to_threshold_nm = calculateDistance(
        current_pos, loaded_procedure_->missed_approach_point);
    
    guidance.lateral_guidance_valid = true;
    
    // Check waypoint sequencing
    if (guidance.distance_to_waypoint_nm < 0.5) { // Within 0.5nm
        active_waypoint_index_++;
        if (active_waypoint_index_ >= segment.waypoints.size()) {
            // Move to next segment
            active_segment_index_++;
            active_waypoint_index_ = 0;
        }
    }
    
    return StatusCode::SUCCESS;
}

StatusCode RNPRNAVApproachSystem::calculateVerticalGuidance(
    const AircraftState& state,
    RNPApproachGuidance& guidance) {
    
    if (!loaded_procedure_.has_value()) {
        return StatusCode::ERROR_INVALID_MODE;
    }
    
    // Only provide vertical guidance in appropriate phases
    if (current_phase_ != RNPApproachPhase::INTERMEDIATE_APPROACH &&
        current_phase_ != RNPApproachPhase::FINAL_APPROACH) {
        guidance.vertical_guidance_available = false;
        return StatusCode::SUCCESS;
    }
    
    GeoPosition current_pos{
        state.position.latitude,
        state.position.longitude,
        state.altitude
    };

    double dist_to_threshold = calculateDistance(
        current_pos, loaded_procedure_->missed_approach_point);
    
    // Calculate desired altitude based on VPA
    double vpa_rad = loaded_procedure_->vertical_path_angle * M_PI / 180.0;
    double desired_altitude_ft = loaded_procedure_->threshold_crossing_height +
                                dist_to_threshold * 6076.0 * tan(vpa_rad);
    
    // Add segment minimum altitude constraint
    if (active_segment_index_ < loaded_procedure_->segments.size()) {
        const auto& segment = loaded_procedure_->segments[active_segment_index_];
        desired_altitude_ft = std::max(desired_altitude_ft, 
                                      static_cast<double>(segment.minimum_altitude));
    }
    
    guidance.target_altitude = desired_altitude_ft;
    guidance.vertical_deviation_ft = state.altitude - desired_altitude_ft;
    guidance.vertical_path_angle_deg = loaded_procedure_->vertical_path_angle;
    
    // Calculate required sink rate
    if (state.ground_speed > 0) {
        double ground_speed_fps = state.ground_speed * 1.68781; // knots to fps
        guidance.sink_rate_fpm = -ground_speed_fps * tan(vpa_rad) * 60.0;
    } else {
        guidance.sink_rate_fpm = 0.0;
    }
    
    guidance.vertical_guidance_available = true;
    
    // Update performance metrics
    current_performance_.max_vertical_deviation_ft = std::max(
        current_performance_.max_vertical_deviation_ft,
        std::abs(guidance.vertical_deviation_ft));
    
    return StatusCode::SUCCESS;
}

StatusCode RNPRNAVApproachSystem::calculateRFLegGuidance(
    const AircraftState& state,
    const Waypoint& rf_waypoint,
    RNPApproachGuidance& guidance) {
    
    // RF leg requires specific center point and radius
    // This is a simplified implementation
    // Full implementation would use the RF leg center point from database
    
    GeoPosition current_pos{
        state.position.latitude,
        state.position.longitude,
        state.altitude
    };

    GeoPosition waypoint_geo{
        rf_waypoint.position.latitude_degrees,
        rf_waypoint.position.longitude_degrees,
        rf_waypoint.position.altitude_msl
    };
    
    // For now, provide standard guidance
    // Full RF implementation would calculate arc intercept and follow circular path
    guidance.desired_track = calculateBearing(current_pos, waypoint_geo);
    guidance.cross_track_error_nm = 0.0; // Simplified
    guidance.turn_radius_nm = 5.0; // Example fixed radius
    guidance.command_heading = guidance.desired_track;
    guidance.distance_to_waypoint_nm = calculateDistance(current_pos, waypoint_geo);
    guidance.lateral_guidance_valid = true;
    
    certification_log_.push_back("RF leg guidance provided (simplified)");
    
    return StatusCode::SUCCESS;
}

StatusCode RNPRNAVApproachSystem::validateProcedure(const RNPApproachProcedure& procedure) {
    // Validate procedure ID
    if (procedure.procedure_id.empty() || procedure.procedure_id.length() > 7) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    // Validate airport and runway
    if (procedure.airport_icao.length() != 4 || procedure.runway_id.empty()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    // Validate segments
    if (procedure.segments.empty()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    bool has_final = false;
    for (const auto& segment : procedure.segments) {
        if (segment.waypoints.empty()) {
            return StatusCode::ERROR_INVALID_PARAMETER;
        }
        if (segment.segment_name.find("FINAL") != std::string::npos) {
            has_final = true;
        }
    }
    
    if (!has_final) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    // Validate approach points
    if (procedure.final_approach_point.latitude == 0.0 ||
        procedure.missed_approach_point.latitude == 0.0) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    // Validate vertical parameters
    if (procedure.vertical_path_angle < 2.5 || procedure.vertical_path_angle > 6.5) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    // Check database validity
    auto now = std::chrono::steady_clock::now();
    if (now < procedure.effective_date || now > procedure.expiry_date) {
        certification_log_.push_back("Approach procedure database expired");
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    return StatusCode::SUCCESS;
}

void RNPRNAVApproachSystem::logPerformanceData(const NavigationPerformance& performance) {
    // Add to history
    performance_history_.push_back(performance);
    if (performance_history_.size() > 300) {
        performance_history_.erase(performance_history_.begin());
    }
    
    // Update max deviations
    current_performance_.max_lateral_deviation_nm = std::max(
        current_performance_.max_lateral_deviation_nm,
        std::abs(current_guidance_.cross_track_error_nm));
    
    // Log containment events
    static RNPContainmentStatus last_logged_status = RNPContainmentStatus::NOT_MONITORED;
    if (performance.containment_status != last_logged_status &&
        performance.containment_status >= RNPContainmentStatus::WARNING) {
        
        std::stringstream log_entry;
        log_entry << "RNP containment event: Status=" 
                  << static_cast<int>(performance.containment_status)
                  << " ANP=" << std::fixed << std::setprecision(3) 
                  << performance.horizontal_anp_nm
                  << " RNP=" << performance.required_rnp_nm
                  << " Ratio=" << performance.containment_ratio;
        certification_log_.push_back(log_entry.str());
        
        event_counters_["rnp_containment_events"]++;
        last_logged_status = performance.containment_status;
    }
}

//=============================================================================
// RNPMonitoringSystem Implementation
//=============================================================================

RNPMonitoringSystem::RNPMonitoringSystem(const AlertThresholds& thresholds)
    : thresholds_(thresholds),
      current_status_(RNPContainmentStatus::NOT_MONITORED) {
    anp_history_.clear();
}

RNPContainmentStatus RNPMonitoringSystem::updateMonitoring(
    const NavigationPerformance& performance) {
    
    auto now = std::chrono::steady_clock::now();
    
    // Add to history
    anp_history_.push_back({performance.horizontal_anp_nm, now});
    
    // Keep only recent history (last 30 seconds)
    while (!anp_history_.empty() && 
           std::chrono::duration_cast<std::chrono::seconds>(
               now - anp_history_.front().second).count() > 30) {
        anp_history_.pop_front();
    }
    
    // Determine status based on containment ratio
    double ratio = performance.containment_ratio;
    
    if (ratio >= thresholds_.alert_ratio) {
        current_status_ = RNPContainmentStatus::EXCEEDED;
    } else if (ratio >= thresholds_.warning_ratio) {
        current_status_ = RNPContainmentStatus::WARNING;
    } else if (ratio >= thresholds_.caution_ratio) {
        current_status_ = RNPContainmentStatus::CAUTION;
    } else {
        current_status_ = RNPContainmentStatus::NORMAL;
    }
    
    status_timestamp_ = now;
    
    return current_status_;
}

double RNPMonitoringSystem::predictTimeToExceedance(
    double current_anp,
    double anp_rate,
    double rnp_limit) const {
    
    if (anp_rate <= 0 || current_anp >= rnp_limit) {
        return 0.0;
    }
    
    return (rnp_limit - current_anp) / anp_rate;
}

bool RNPMonitoringSystem::isAlertRequired() const {
    return current_status_ >= RNPContainmentStatus::WARNING;
}

std::string RNPMonitoringSystem::getAlertMessage() const {
    switch (current_status_) {
        case RNPContainmentStatus::EXCEEDED:
            return "RNP EXCEEDED - EXECUTE MISSED APPROACH";
        case RNPContainmentStatus::WARNING:
            return "RNP WARNING - MONITOR NAVIGATION PERFORMANCE";
        case RNPContainmentStatus::CAUTION:
            return "RNP CAUTION - APPROACHING LIMITS";
        default:
            return "";
    }
}

} // namespace ap
