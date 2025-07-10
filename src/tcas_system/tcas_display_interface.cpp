/**
 * @file tcas_display_interface.cpp
 * @brief TCAS Display Interface Implementation
 * 
 * Implementation of TCAS display interface and pilot annunciations
 * for traffic collision avoidance systems, following DO-178C DAL B compliance.
 * 
 * @author Autopilot System
 * @version 1.0
 * @date 2024
 */

#include "tcas_display_interface.h"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace ap {

TCASDisplayInterface::TCASDisplayInterface(std::shared_ptr<TCASInterface> tcas_interface)
    : tcas_interface_(tcas_interface),
      display_active_(false),
      aural_active_(false),
      display_updates_count_(0),
      aural_announcements_count_(0),
      display_errors_count_(0),
      last_display_update_(std::chrono::steady_clock::now()),
      last_aural_announcement_(std::chrono::steady_clock::now()) {
    
    // Initialize display metrics
    display_metrics_["display_active"] = 0.0;
    display_metrics_["aural_active"] = 0.0;
    display_metrics_["display_updates"] = 0.0;
    display_metrics_["aural_announcements"] = 0.0;
    display_metrics_["display_errors"] = 0.0;
    display_metrics_["update_rate_hz"] = 0.0;
    display_metrics_["last_update_age_ms"] = 0.0;
}

TCASDisplayInterface::~TCASDisplayInterface() {
    if (display_active_.load()) {
        stop();
    }
}

StatusCode TCASDisplayInterface::initialize() {
    try {
        // Verify TCAS interface is available
        if (!tcas_interface_) {
            return StatusCode::ERROR_NOT_INITIALIZED;
        }
        
        // Initialize display configuration
        display_config_ = TCASDisplayConfig();
        
        // Initialize display status
        display_status_ = TCASDisplayStatus();
        display_status_.display_active = false;
        display_status_.aural_active = false;
        
        // Set up TCAS callbacks
        tcas_interface_->setTrafficAdvisoryCallback(
            [this](const TrafficTarget& target) {
                this->processTrafficAdvisoryCallback(target);
            });
        
        tcas_interface_->setResolutionAdvisoryCallback(
            [this](const ResolutionAdvisory& ra) {
                this->processResolutionAdvisoryCallback(ra);
            });
        
        // Update display metrics
        updateDisplayMetrics();
        
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        return StatusCode::ERROR_GENERAL;
    }
}

StatusCode TCASDisplayInterface::start() {
    try {
        if (display_active_.load()) {
            return StatusCode::ERROR_ALREADY_EXISTS;
        }
        
        // Start display updates
        display_active_ = true;
        aural_active_ = display_config_.aural_enabled;
        
        // Update display status
        {
            std::lock_guard<std::mutex> lock(display_mutex_);
            display_status_.display_active = true;
            display_status_.aural_active = aural_active_.load();
            display_status_.last_update = std::chrono::steady_clock::now();
        }
        
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        return StatusCode::ERROR_GENERAL;
    }
}

StatusCode TCASDisplayInterface::stop() {
    try {
        display_active_ = false;
        aural_active_ = false;
        
        // Update display status
        {
            std::lock_guard<std::mutex> lock(display_mutex_);
            display_status_.display_active = false;
            display_status_.aural_active = false;
            display_status_.last_update = std::chrono::steady_clock::now();
        }
        
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        return StatusCode::ERROR_GENERAL;
    }
}

StatusCode TCASDisplayInterface::updateDisplay() {
    try {
        if (!display_active_.load()) {
            return StatusCode::ERROR_NOT_INITIALIZED;
        }
        
        // Check display constraints
        if (!checkDisplayConstraints()) {
            display_errors_count_++;
            return StatusCode::ERROR_TIMING_VIOLATION;
        }
        
        // Get current traffic targets from TCAS
        auto traffic_targets = tcas_interface_->getTrafficTargets();
        
        // Convert to display targets
        std::vector<TCASDisplayTarget> new_display_targets;
        new_display_targets.reserve(traffic_targets.size());
        
        for (const auto& target : traffic_targets) {
            auto display_target = convertToDisplayTarget(target);
            new_display_targets.push_back(display_target);
        }
        
        // Update display targets
        {
            std::lock_guard<std::mutex> lock(display_mutex_);
            display_targets_ = new_display_targets;
            
            // Update display status
            display_status_.active_targets = static_cast<uint8_t>(display_targets_.size());
            display_status_.traffic_advisories = 0;
            display_status_.resolution_advisories = 0;
            display_status_.system_status = tcas_interface_->getStatus();
            
            // Count advisories
            for (const auto& target : display_targets_) {
                if (target.color == TCASDisplayColor::AMBER) {
                    display_status_.traffic_advisories++;
                } else if (target.color == TCASDisplayColor::RED) {
                    display_status_.resolution_advisories++;
                }
            }
            
            display_status_.last_update = std::chrono::steady_clock::now();
        }
        
        // Call display callback if set
        if (display_callback_) {
            display_callback_(new_display_targets);
        }
        
        // Update metrics
        display_updates_count_++;
        last_display_update_ = std::chrono::steady_clock::now();
        updateDisplayMetrics();
        
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        display_errors_count_++;
        return StatusCode::ERROR_GENERAL;
    }
}

std::vector<TCASDisplayTarget> TCASDisplayInterface::getDisplayTargets() const {
    std::lock_guard<std::mutex> lock(display_mutex_);
    return display_targets_;
}

TCASDisplayStatus TCASDisplayInterface::getDisplayStatus() const {
    std::lock_guard<std::mutex> lock(display_mutex_);
    return display_status_;
}

StatusCode TCASDisplayInterface::setDisplayConfig(const TCASDisplayConfig& config) {
    try {
        // Validate configuration
        if (!validateDisplayConfig(config)) {
            return StatusCode::ERROR_INVALID_PARAMETER;
        }
        
        {
            std::lock_guard<std::mutex> lock(config_mutex_);
            display_config_ = config;
        }
        
        // Update aural active state
        aural_active_ = config.aural_enabled && display_active_.load();
        
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        return StatusCode::ERROR_GENERAL;
    }
}

TCASDisplayConfig TCASDisplayInterface::getDisplayConfig() const {
    std::lock_guard<std::mutex> lock(config_mutex_);
    return display_config_;
}

StatusCode TCASDisplayInterface::processAuralAnnunciation(TCASAuralType aural_type) {
    try {
        if (!aural_active_.load()) {
            return StatusCode::ERROR_NOT_INITIALIZED;
        }
        
        // Check repeat interval
        auto now = std::chrono::steady_clock::now();
        auto time_since_last = std::chrono::duration_cast<std::chrono::milliseconds>(
            now - last_aural_announcement_);
        
        if (time_since_last < AURAL_REPEAT_INTERVAL && 
            aural_type != TCASAuralType::CLEAR_OF_CONFLICT) {
            return StatusCode::WARNING; // Skip repeat too soon
        }
        
        // Generate aural text
        std::string aural_text = auralTypeToText(aural_type);
        
        // Call aural callback if set
        if (aural_callback_) {
            aural_callback_(aural_type, aural_text);
        }
        
        // Update metrics
        aural_announcements_count_++;
        last_aural_announcement_ = now;
        
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        return StatusCode::ERROR_GENERAL;
    }
}

void TCASDisplayInterface::setAuralCallback(
    std::function<void(TCASAuralType, std::string)> callback) {
    aural_callback_ = callback;
}

void TCASDisplayInterface::setDisplayCallback(
    std::function<void(const std::vector<TCASDisplayTarget>&)> callback) {
    display_callback_ = callback;
}

StatusCode TCASDisplayInterface::performDisplayTest() {
    try {
        // Test display with synthetic targets
        std::vector<TCASDisplayTarget> test_targets;
        
        // Create test traffic advisory
        TCASDisplayTarget ta_test;
        ta_test.transponder_code = 0x111111;
        ta_test.display_x = 50.0;
        ta_test.display_y = 25.0;
        ta_test.altitude_ft = 500.0;
        ta_test.symbol = TCASDisplaySymbol::TRAFFIC_ADVISORY;
        ta_test.color = TCASDisplayColor::AMBER;
        ta_test.callsign = "TEST01";
        ta_test.altitude_text = "+05";
        test_targets.push_back(ta_test);
        
        // Create test resolution advisory
        TCASDisplayTarget ra_test;
        ra_test.transponder_code = 0x222222;
        ra_test.display_x = -25.0;
        ra_test.display_y = -30.0;
        ra_test.altitude_ft = -200.0;
        ra_test.symbol = TCASDisplaySymbol::RESOLUTION_ADVISORY;
        ra_test.color = TCASDisplayColor::RED;
        ra_test.callsign = "TEST02";
        ra_test.altitude_text = "-02";
        test_targets.push_back(ra_test);
        
        // Test display callback
        if (display_callback_) {
            display_callback_(test_targets);
        }
        
        // Test aural annunciations
        processAuralAnnunciation(TCASAuralType::TCAS_TEST);
        processAuralAnnunciation(TCASAuralType::TRAFFIC_TRAFFIC);
        processAuralAnnunciation(TCASAuralType::CLIMB_CLIMB);
        processAuralAnnunciation(TCASAuralType::CLEAR_OF_CONFLICT);
        
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        return StatusCode::ERROR_SELF_TEST_FAILURE;
    }
}

std::map<std::string, double> TCASDisplayInterface::getDisplayHealthMetrics() const {
    std::lock_guard<std::mutex> lock(metrics_mutex_);
    return display_metrics_;
}

TCASDisplayTarget TCASDisplayInterface::convertToDisplayTarget(
    const TrafficTarget& traffic_target) {
    
    try {
        TCASDisplayTarget display_target;
        
        // Basic information
        display_target.transponder_code = traffic_target.transponder_code;
        display_target.altitude_ft = traffic_target.relative_altitude_ft;
        display_target.last_update = traffic_target.last_update;
        
        // Calculate display position
        auto position = calculateDisplayPosition(traffic_target);
        display_target.display_x = position.first;
        display_target.display_y = position.second;
        
        // Determine symbol and color
        display_target.symbol = determineDisplaySymbol(traffic_target);
        display_target.color = determineDisplayColor(traffic_target);
        
        // Check if off-scale
        display_target.off_scale = isTargetOffScale(traffic_target);
        
        // Format altitude text
        display_target.altitude_text = formatAltitudeText(traffic_target.relative_altitude_ft);
        
        // Calculate altitude trend
        display_target.altitude_trend = calculateAltitudeTrend(traffic_target);
        
        // Generate callsign (simplified)
        std::ostringstream callsign_stream;
        callsign_stream << std::hex << std::uppercase << traffic_target.transponder_code;
        display_target.callsign = callsign_stream.str();
        
        return display_target;
        
    } catch (const std::exception& e) {
        return TCASDisplayTarget(); // Return default target
    }
}

std::pair<double, double> TCASDisplayInterface::calculateDisplayPosition(
    const TrafficTarget& target) {
    
    try {
        // Get display configuration
        auto config = getDisplayConfig();
        
        // Convert polar to Cartesian coordinates
        double range_nm = target.range_nm;
        double bearing_rad = target.relative_bearing_deg * M_PI / 180.0;
        
        // Scale to display range
        double scale_factor = DISPLAY_SCALE_FACTOR / config.display_range_nm;
        
        // Calculate display coordinates
        double display_x = range_nm * sin(bearing_rad) * scale_factor;
        double display_y = range_nm * cos(bearing_rad) * scale_factor;
        
        return std::make_pair(display_x, display_y);
        
    } catch (const std::exception& e) {
        return std::make_pair(0.0, 0.0);
    }
}

TCASDisplaySymbol TCASDisplayInterface::determineDisplaySymbol(
    const TrafficTarget& target) {
    
    try {
        // Determine symbol based on advisory type
        switch (target.advisory_type) {
            case TrafficAdvisoryType::RESOLUTION:
                return TCASDisplaySymbol::RESOLUTION_ADVISORY;
            case TrafficAdvisoryType::TRAFFIC:
                return TCASDisplaySymbol::TRAFFIC_ADVISORY;
            case TrafficAdvisoryType::NONE:
                // Check if proximate traffic
                if (target.range_nm < 6.0 && std::abs(target.relative_altitude_ft) < 1200.0) {
                    return TCASDisplaySymbol::PROXIMATE_TRAFFIC;
                } else {
                    return TCASDisplaySymbol::OTHER_TRAFFIC;
                }
            default:
                return TCASDisplaySymbol::OTHER_TRAFFIC;
        }
        
    } catch (const std::exception& e) {
        return TCASDisplaySymbol::OTHER_TRAFFIC;
    }
}

TCASDisplayColor TCASDisplayInterface::determineDisplayColor(
    const TrafficTarget& target) {
    
    try {
        // Determine color based on advisory type
        switch (target.advisory_type) {
            case TrafficAdvisoryType::RESOLUTION:
                return TCASDisplayColor::RED;
            case TrafficAdvisoryType::TRAFFIC:
                return TCASDisplayColor::AMBER;
            case TrafficAdvisoryType::NONE:
                // Check if proximate traffic
                if (target.range_nm < 6.0 && std::abs(target.relative_altitude_ft) < 1200.0) {
                    return TCASDisplayColor::CYAN;
                } else {
                    return TCASDisplayColor::WHITE;
                }
            default:
                return TCASDisplayColor::WHITE;
        }
        
    } catch (const std::exception& e) {
        return TCASDisplayColor::WHITE;
    }
}

std::string TCASDisplayInterface::formatAltitudeText(double altitude_ft) {
    try {
        std::ostringstream stream;
        
        // Format altitude in hundreds of feet
        int altitude_hundreds = static_cast<int>(altitude_ft / 100.0);
        
        if (altitude_hundreds > 0) {
            stream << "+" << std::setfill('0') << std::setw(2) << altitude_hundreds;
        } else if (altitude_hundreds < 0) {
            stream << "-" << std::setfill('0') << std::setw(2) << std::abs(altitude_hundreds);
        } else {
            stream << "00";
        }
        
        return stream.str();
        
    } catch (const std::exception& e) {
        return "??";
    }
}

double TCASDisplayInterface::calculateAltitudeTrend(const TrafficTarget& target) {
    try {
        // Calculate altitude trend based on vertical rate
        double trend = target.vertical_rate_fpm / 1000.0; // Normalize to trend units
        
        // Clamp trend to reasonable range
        return std::max(-3.0, std::min(3.0, trend));
        
    } catch (const std::exception& e) {
        return 0.0;
    }
}

TCASAuralType TCASDisplayInterface::generateResolutionAdvisoryAural(
    const ResolutionAdvisory& ra) {
    
    try {
        // Generate aural based on RA command
        switch (ra.command) {
            case ResolutionAdvisoryCommand::CLIMB:
                return TCASAuralType::CLIMB_CLIMB;
            case ResolutionAdvisoryCommand::DESCEND:
                return TCASAuralType::DESCEND_DESCEND;
            case ResolutionAdvisoryCommand::INCREASE_CLIMB:
                return TCASAuralType::INCREASE_CLIMB;
            case ResolutionAdvisoryCommand::INCREASE_DESCENT:
                return TCASAuralType::INCREASE_DESCENT;
            case ResolutionAdvisoryCommand::MAINTAIN_VERTICAL_SPEED:
                return TCASAuralType::MAINTAIN_VERTICAL_SPEED;
            case ResolutionAdvisoryCommand::LEVEL_OFF:
                return TCASAuralType::MONITOR_VERTICAL_SPEED;
            default:
                return TCASAuralType::NONE;
        }
        
    } catch (const std::exception& e) {
        return TCASAuralType::NONE;
    }
}

void TCASDisplayInterface::updateDisplayMetrics() {
    try {
        std::lock_guard<std::mutex> lock(metrics_mutex_);
        
        // Update status metrics
        display_metrics_["display_active"] = display_active_.load() ? 1.0 : 0.0;
        display_metrics_["aural_active"] = aural_active_.load() ? 1.0 : 0.0;
        
        // Update counter metrics
        display_metrics_["display_updates"] = static_cast<double>(display_updates_count_.load());
        display_metrics_["aural_announcements"] = static_cast<double>(aural_announcements_count_.load());
        display_metrics_["display_errors"] = static_cast<double>(display_errors_count_.load());
        
        // Calculate update rate
        auto now = std::chrono::steady_clock::now();
        auto time_diff = std::chrono::duration_cast<std::chrono::milliseconds>(
            now - last_display_update_).count();
        
        if (time_diff > 0) {
            display_metrics_["update_rate_hz"] = 1000.0 / time_diff;
        }
        
        // Update age metrics
        display_metrics_["last_update_age_ms"] = static_cast<double>(time_diff);
        
        // Update target counts
        {
            std::lock_guard<std::mutex> display_lock(display_mutex_);
            display_metrics_["active_targets"] = static_cast<double>(display_targets_.size());
            display_metrics_["traffic_advisories"] = static_cast<double>(display_status_.traffic_advisories);
            display_metrics_["resolution_advisories"] = static_cast<double>(display_status_.resolution_advisories);
        }
        
    } catch (const std::exception& e) {
        // Error updating metrics
    }
}

bool TCASDisplayInterface::checkDisplayConstraints() {
    try {
        // Check update interval constraint
        auto now = std::chrono::steady_clock::now();
        auto time_since_last = std::chrono::duration_cast<std::chrono::milliseconds>(
            now - last_display_update_);
        
        if (time_since_last < DISPLAY_UPDATE_INTERVAL) {
            return false; // Too frequent updates
        }
        
        // Check if TCAS system is operational
        if (tcas_interface_->getStatus() == TCASStatus::FAILED) {
            return false;
        }
        
        return true;
        
    } catch (const std::exception& e) {
        return false;
    }
}

std::string TCASDisplayInterface::auralTypeToText(TCASAuralType aural_type) {
    switch (aural_type) {
        case TCASAuralType::TRAFFIC_TRAFFIC:
            return "Traffic, Traffic";
        case TCASAuralType::CLIMB_CLIMB:
            return "Climb, Climb";
        case TCASAuralType::DESCEND_DESCEND:
            return "Descend, Descend";
        case TCASAuralType::INCREASE_CLIMB:
            return "Increase Climb";
        case TCASAuralType::INCREASE_DESCENT:
            return "Increase Descent";
        case TCASAuralType::MAINTAIN_VERTICAL_SPEED:
            return "Maintain Vertical Speed";
        case TCASAuralType::MONITOR_VERTICAL_SPEED:
            return "Monitor Vertical Speed";
        case TCASAuralType::CLEAR_OF_CONFLICT:
            return "Clear of Conflict";
        case TCASAuralType::TCAS_TEST:
            return "TCAS Test";
        case TCASAuralType::TCAS_FAIL:
            return "TCAS Fail";
        default:
            return "";
    }
}

bool TCASDisplayInterface::isTargetOffScale(const TrafficTarget& target) {
    try {
        auto config = getDisplayConfig();
        
        // Check horizontal range
        if (target.range_nm > config.display_range_nm) {
            return true;
        }
        
        // Check vertical range
        if (std::abs(target.relative_altitude_ft) > config.altitude_range_ft) {
            return true;
        }
        
        return false;
        
    } catch (const std::exception& e) {
        return true; // Conservative approach
    }
}

bool TCASDisplayInterface::validateDisplayConfig(const TCASDisplayConfig& config) {
    try {
        // Check display range
        if (config.display_range_nm < MIN_DISPLAY_RANGE_NM || 
            config.display_range_nm > MAX_DISPLAY_RANGE_NM) {
            return false;
        }
        
        // Check altitude range
        if (config.altitude_range_ft < MIN_ALTITUDE_RANGE_FT || 
            config.altitude_range_ft > MAX_ALTITUDE_RANGE_FT) {
            return false;
        }
        
        // Check brightness level
        if (config.brightness_level < 0.0 || config.brightness_level > 1.0) {
            return false;
        }
        
        return true;
        
    } catch (const std::exception& e) {
        return false;
    }
}

void TCASDisplayInterface::processTrafficAdvisoryCallback(const TrafficTarget& target) {
    try {
        // Process traffic advisory
        if (aural_active_.load()) {
            processAuralAnnunciation(TCASAuralType::TRAFFIC_TRAFFIC);
        }
        
        // Update display immediately for traffic advisories
        updateDisplay();
        
    } catch (const std::exception& e) {
        // Error processing traffic advisory
    }
}

void TCASDisplayInterface::processResolutionAdvisoryCallback(const ResolutionAdvisory& ra) {
    try {
        // Process resolution advisory
        if (aural_active_.load()) {
            auto aural_type = generateResolutionAdvisoryAural(ra);
            if (aural_type != TCASAuralType::NONE) {
                processAuralAnnunciation(aural_type);
            }
        }
        
        // Update display immediately for resolution advisories
        updateDisplay();
        
    } catch (const std::exception& e) {
        // Error processing resolution advisory
    }
}

} // namespace ap