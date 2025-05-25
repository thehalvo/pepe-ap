#include "autopilot_flight_director.h"
#include <algorithm>
#include <iostream>
#include <sstream>
#include <iomanip>

namespace ap {

ModeAnnunciationManager::ModeAnnunciationManager()
    : sequence_counter_(0) {
    
    // Initialize timing metrics
    timing_metrics_["average_annunciation_time_ms"] = 0.0;
    timing_metrics_["max_annunciation_time_ms"] = 0.0;
    timing_metrics_["min_annunciation_time_ms"] = 0.0;
    timing_metrics_["total_annunciations"] = 0.0;
    timing_metrics_["timing_violations_count"] = 0.0;
    timing_metrics_["critical_timing_violations"] = 0.0;
}

StatusCode ModeAnnunciationManager::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Initialize default configurations for all autopilot modes
    initializeDefaultConfigurations();
    
    // Initialize annunciation state for each mode
    for (const auto& config_pair : mode_configs_) {
        AutopilotMode mode = config_pair.first;
        const ModeAnnunciationConfig& config = config_pair.second;
        
        ModeAnnunciation annunciation;
        annunciation.mode = mode;
        annunciation.active = false;
        annunciation.armed = false;
        annunciation.type = config.type;
        annunciation.priority = config.priority;
        annunciation.activation_time = std::chrono::steady_clock::time_point();
        annunciation.deactivation_time = std::chrono::steady_clock::time_point();
        annunciation.annunciation_request_time = std::chrono::steady_clock::time_point();
        annunciation.annunciation_display_time = std::chrono::steady_clock::time_point();
        annunciation.last_update_time = std::chrono::steady_clock::time_point();
        annunciation.annunciation_pending = false;
        annunciation.timing_compliant = true;
        annunciation.actual_display_time_ms = 0.0;
        annunciation.pilot_acknowledged = false;
        annunciation.update_sequence_number = 0;
        
        mode_annunciations_[mode] = annunciation;
    }
    
    // Clear any previous timing violations
    timing_violations_.clear();
    sequence_counter_ = 0;
    
    return StatusCode::OK;
}

StatusCode ModeAnnunciationManager::processAnnunciationTiming() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    return processPendingUpdates();
}

StatusCode ModeAnnunciationManager::requestModeAnnunciation(AutopilotMode mode, bool active, bool armed, 
                                                           AnnunciationPriority priority) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto it = mode_annunciations_.find(mode);
    if (it == mode_annunciations_.end()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    ModeAnnunciation& annunciation = it->second;
    auto current_time = std::chrono::steady_clock::now();
    
    // Check if this is a state change that requires annunciation update
    bool state_changed = (annunciation.active != active) || (annunciation.armed != armed);
    
    if (state_changed) {
        // Update state
        annunciation.active = active;
        annunciation.armed = armed;
        annunciation.priority = priority;
        annunciation.annunciation_request_time = current_time;
        annunciation.last_update_time = current_time;
        annunciation.annunciation_pending = true;
        annunciation.timing_compliant = false;  // Will be set to true when display is updated
        annunciation.pilot_acknowledged = false;
        annunciation.update_sequence_number = ++sequence_counter_;
        
        // Set activation or deactivation time
        if (active && !annunciation.active) {
            annunciation.activation_time = current_time;
        } else if (!active && annunciation.active) {
            annunciation.deactivation_time = current_time;
        }
        
        // Update timing metrics
        timing_metrics_["total_annunciations"] += 1.0;
    }
    
    return StatusCode::OK;
}

ModeAnnunciation ModeAnnunciationManager::getModeAnnunciation(AutopilotMode mode) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto it = mode_annunciations_.find(mode);
    if (it != mode_annunciations_.end()) {
        return it->second;
    }
    
    // Return empty annunciation if mode not found
    return ModeAnnunciation{};
}

std::vector<ModeAnnunciation> ModeAnnunciationManager::getActiveAnnunciations() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    std::vector<ModeAnnunciation> active_annunciations;
    
    for (const auto& pair : mode_annunciations_) {
        if (pair.second.active || pair.second.armed || pair.second.annunciation_pending) {
            active_annunciations.push_back(pair.second);
        }
    }
    
    // Sort by priority (critical first)
    std::sort(active_annunciations.begin(), active_annunciations.end(),
              [](const ModeAnnunciation& a, const ModeAnnunciation& b) {
                  return static_cast<int>(a.priority) < static_cast<int>(b.priority);
              });
    
    return active_annunciations;
}

StatusCode ModeAnnunciationManager::acknowledgeModeAnnunciation(AutopilotMode mode, uint32_t sequence_number) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto it = mode_annunciations_.find(mode);
    if (it == mode_annunciations_.end()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    ModeAnnunciation& annunciation = it->second;
    
    // Validate sequence number for security
    if (annunciation.update_sequence_number != sequence_number) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    // Check if this mode requires pilot acknowledgment
    auto config_it = mode_configs_.find(mode);
    if (config_it != mode_configs_.end() && config_it->second.requires_pilot_acknowledgment) {
        annunciation.pilot_acknowledged = true;
        
        // Log acknowledgment for certification
        std::cout << "PILOT ACKNOWLEDGED: Mode " << static_cast<int>(mode) 
                  << " sequence " << sequence_number << std::endl;
    }
    
    return StatusCode::OK;
}

std::map<std::string, double> ModeAnnunciationManager::getTimingMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto current_metrics = timing_metrics_;
    
    // Calculate real-time metrics
    double total_annunciations = timing_metrics_.at("total_annunciations");
    if (total_annunciations > 0) {
        // Calculate timing compliance percentage
        double violations = timing_metrics_.at("timing_violations_count");
        current_metrics["timing_compliance_percentage"] = ((total_annunciations - violations) / total_annunciations) * 100.0;
        
        // Add current pending annunciations count
        size_t pending_count = 0;
        for (const auto& pair : mode_annunciations_) {
            if (pair.second.annunciation_pending) {
                pending_count++;
            }
        }
        current_metrics["pending_annunciations"] = static_cast<double>(pending_count);
    } else {
        current_metrics["timing_compliance_percentage"] = 100.0;
        current_metrics["pending_annunciations"] = 0.0;
    }
    
    return current_metrics;
}

StatusCode ModeAnnunciationManager::configureModeAnnunciations(const std::vector<ModeAnnunciationConfig>& config) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Update configurations
    for (const auto& config_item : config) {
        mode_configs_[config_item.mode] = config_item;
        
        // Update existing annunciation if it exists
        auto it = mode_annunciations_.find(config_item.mode);
        if (it != mode_annunciations_.end()) {
            it->second.type = config_item.type;
            it->second.priority = config_item.priority;
        }
    }
    
    return StatusCode::OK;
}

bool ModeAnnunciationManager::hasTimingViolations() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    return !timing_violations_.empty() || timing_metrics_.at("timing_violations_count") > 0;
}

std::vector<std::string> ModeAnnunciationManager::getTimingViolationReport() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    return timing_violations_;
}

void ModeAnnunciationManager::initializeDefaultConfigurations() {
    // Note: No mutex lock here as this is called from methods that already have the lock
    
    // Configure ALTITUDE_HOLD mode annunciation
    mode_configs_[AutopilotMode::ALTITUDE_HOLD] = {
        AutopilotMode::ALTITUDE_HOLD,
        AnnunciationType::VISUAL_DISPLAY,
        AnnunciationPriority::STATUS,
        std::chrono::milliseconds(300),  // 300ms for status annunciations
        false,
        "ALT HOLD",
        "Altitude Hold Engaged"
    };
    
    // Configure HEADING_HOLD mode annunciation
    mode_configs_[AutopilotMode::HEADING_HOLD] = {
        AutopilotMode::HEADING_HOLD,
        AnnunciationType::VISUAL_DISPLAY,
        AnnunciationPriority::STATUS,
        std::chrono::milliseconds(300),
        false,
        "HDG HOLD",
        "Heading Hold Engaged"
    };
    
    // Configure APPROACH mode annunciation (higher priority)
    mode_configs_[AutopilotMode::APPROACH] = {
        AutopilotMode::APPROACH,
        AnnunciationType::VISUAL_DISPLAY,
        AnnunciationPriority::CAUTION,
        std::chrono::milliseconds(200),  // 200ms for caution level
        true,   // Requires pilot acknowledgment
        "APPROACH",
        "Approach Mode Active"
    };
    
    // Configure GO_AROUND mode annunciation (critical priority)
    mode_configs_[AutopilotMode::GO_AROUND] = {
        AutopilotMode::GO_AROUND,
        AnnunciationType::AURAL_ALERT,
        AnnunciationPriority::CRITICAL,
        std::chrono::milliseconds(100),  // 100ms for critical alerts
        true,   // Requires pilot acknowledgment
        "GO AROUND",
        "Go Around Initiated"
    };
    
    // Configure CLIMB mode annunciation
    mode_configs_[AutopilotMode::CLIMB] = {
        AutopilotMode::CLIMB,
        AnnunciationType::VISUAL_DISPLAY,
        AnnunciationPriority::STATUS,
        std::chrono::milliseconds(300),
        false,
        "CLIMB",
        "Climb Mode Active"
    };
    
    // Configure DESCENT mode annunciation
    mode_configs_[AutopilotMode::DESCENT] = {
        AutopilotMode::DESCENT,
        AnnunciationType::VISUAL_DISPLAY,
        AnnunciationPriority::STATUS,
        std::chrono::milliseconds(300),
        false,
        "DESCENT",
        "Descent Mode Active"
    };
}

StatusCode ModeAnnunciationManager::processPendingUpdates() {
    // Note: No mutex lock here as this is called from methods that already have the lock
    
    auto current_time = std::chrono::steady_clock::now();
    StatusCode result = StatusCode::OK;
    
    for (auto& pair : mode_annunciations_) {
        ModeAnnunciation& annunciation = pair.second;
        
        if (annunciation.annunciation_pending) {
            // Calculate time since annunciation was requested
            auto time_since_request = current_time - annunciation.annunciation_request_time;
            double time_ms = std::chrono::duration<double, std::milli>(time_since_request).count();
            
            // Get the maximum allowed time for this annunciation priority
            auto max_time = getPriorityTimeout(annunciation.priority);
            
            // Check if we need to update the display
            if (time_since_request >= std::chrono::milliseconds(10)) {  // Minimum processing time
                StatusCode display_result = updateDisplay(annunciation);
                
                if (display_result == StatusCode::OK) {
                    // Display update successful
                    annunciation.annunciation_display_time = current_time;
                    annunciation.actual_display_time_ms = time_ms;
                    annunciation.annunciation_pending = false;
                    
                    // Check timing compliance
                    if (time_since_request <= max_time) {
                        annunciation.timing_compliant = true;
                        
                        // Update timing metrics
                        double current_min = timing_metrics_["min_annunciation_time_ms"];
                        double current_max = timing_metrics_["max_annunciation_time_ms"];
                        double current_avg = timing_metrics_["average_annunciation_time_ms"];
                        double total = timing_metrics_["total_annunciations"];
                        
                        // Update min/max
                        if (current_min == 0.0 || time_ms < current_min) {
                            timing_metrics_["min_annunciation_time_ms"] = time_ms;
                        }
                        if (time_ms > current_max) {
                            timing_metrics_["max_annunciation_time_ms"] = time_ms;
                        }
                        
                        // Update average
                        if (total > 0) {
                            timing_metrics_["average_annunciation_time_ms"] = 
                                ((current_avg * (total - 1)) + time_ms) / total;
                        } else {
                            timing_metrics_["average_annunciation_time_ms"] = time_ms;
                        }
                        
                    } else {
                        // Timing violation
                        annunciation.timing_compliant = false;
                        timing_metrics_["timing_violations_count"] += 1.0;
                        
                        // Check if this is a critical timing violation
                        if (annunciation.priority == AnnunciationPriority::CRITICAL) {
                            timing_metrics_["critical_timing_violations"] += 1.0;
                        }
                        
                        // Generate violation report
                        std::string violation_report = generateViolationReport(annunciation);
                        timing_violations_.push_back(violation_report);
                        
                        // Log violation for immediate attention
                        std::cerr << "TIMING VIOLATION: " << violation_report << std::endl;
                        
                        result = StatusCode::ERROR_TIMING_VIOLATION;
                    }
                } else {
                    // Display update failed
                    result = display_result;
                }
            }
        }
    }
    
    return result;
}

StatusCode ModeAnnunciationManager::updateDisplay(ModeAnnunciation& annunciation) {
    // Note: No mutex lock here as this is called from methods that already have the lock
    
    // Simulate display update based on annunciation type
    // In a real system, this would interface with actual display hardware/software
    
    auto config_it = mode_configs_.find(annunciation.mode);
    if (config_it == mode_configs_.end()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    const ModeAnnunciationConfig& config = config_it->second;
    
    switch (annunciation.type) {
        case AnnunciationType::VISUAL_DISPLAY:
            // Update visual display
            std::cout << "DISPLAY: " << config.display_text;
            if (annunciation.active) {
                std::cout << " ACTIVE";
            }
            if (annunciation.armed) {
                std::cout << " ARMED";
            }
            std::cout << std::endl;
            break;
            
        case AnnunciationType::AURAL_ALERT:
            // Trigger audio alert
            std::cout << "AUDIO ALERT: " << config.audio_message << std::endl;
            break;
            
        case AnnunciationType::STATUS_LIGHT:
            // Update status light
            std::cout << "STATUS LIGHT: Mode " << static_cast<int>(annunciation.mode) 
                      << (annunciation.active ? " ON" : " OFF") << std::endl;
            break;
            
        case AnnunciationType::TEXT_MESSAGE:
            // Display text message
            std::cout << "MESSAGE: " << config.display_text 
                      << " (Seq: " << annunciation.update_sequence_number << ")" << std::endl;
            break;
            
        default:
            return StatusCode::ERROR_NOT_SUPPORTED;
    }
    
    return StatusCode::OK;
}

bool ModeAnnunciationManager::validateAnnunciationTiming(const ModeAnnunciation& annunciation) const {
    // Note: No mutex lock here as this is called from methods that already have the lock
    
    if (annunciation.annunciation_request_time == std::chrono::steady_clock::time_point() ||
        annunciation.annunciation_display_time == std::chrono::steady_clock::time_point()) {
        return false;  // Invalid timestamps
    }
    
    auto actual_time = annunciation.annunciation_display_time - annunciation.annunciation_request_time;
    auto max_allowed_time = getPriorityTimeout(annunciation.priority);
    
    return actual_time <= max_allowed_time;
}

std::chrono::milliseconds ModeAnnunciationManager::getPriorityTimeout(AnnunciationPriority priority) const {
    // Note: No mutex lock here as this is called from methods that already have the lock
    
    switch (priority) {
        case AnnunciationPriority::CRITICAL:
            return std::chrono::milliseconds(100);   // Critical: 100ms max
        case AnnunciationPriority::WARNING:
            return std::chrono::milliseconds(200);   // Warning: 200ms max
        case AnnunciationPriority::CAUTION:
            return std::chrono::milliseconds(300);   // Caution: 300ms max
        case AnnunciationPriority::ADVISORY:
            return std::chrono::milliseconds(400);   // Advisory: 400ms max
        case AnnunciationPriority::STATUS:
            return std::chrono::milliseconds(500);   // Status: 500ms max (DO-178C requirement)
        default:
            return std::chrono::milliseconds(500);   // Default to DO-178C requirement
    }
}

std::string ModeAnnunciationManager::generateViolationReport(const ModeAnnunciation& annunciation) const {
    // Note: No mutex lock here as this is called from methods that already have the lock
    
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(2);
    
    oss << "Mode: " << static_cast<int>(annunciation.mode)
        << ", Priority: " << static_cast<int>(annunciation.priority)
        << ", Actual: " << annunciation.actual_display_time_ms << "ms"
        << ", Max Allowed: " << getPriorityTimeout(annunciation.priority).count() << "ms"
        << ", Sequence: " << annunciation.update_sequence_number;
    
    return oss.str();
}

} // namespace ap