#include "control_surface_mixer.h"
#include "logger.h"
#include "certification.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <sstream>
#include <iomanip>
#include <utility>

namespace ap {

namespace {

std::array<ControlSurfaceConfig, 5> conventionalSurfaces(const AircraftConfiguration& config) {
    const auto makeSurface = [&](ControlSurfaceType type, const char* name,
                                 const ControlSurfaceParameters& parameters) {
        ControlSurfaceConfig surface;
        surface.type = type;
        surface.name = name;
        surface.limits.max_deflection_down = parameters.min_deflection_deg;
        surface.limits.max_deflection_up = parameters.max_deflection_deg;
        surface.limits.max_rate_deg_per_sec = parameters.max_rate_deg_per_sec;
        surface.limits.max_deflection_at_max_load = parameters.max_deflection_at_max_load_deg;
        surface.limits.max_load_factor = config.envelope_limits.max_load_factor_g.soft_limit;
        surface.use_speed_scheduling = true;
        return surface;
    };
    const auto& profile = config.control_surfaces;
    auto elevator_left = makeSurface(ControlSurfaceType::ELEVATOR_LEFT, "Elevator Left", profile.elevator);
    elevator_left.pitch_coefficient = profile.elevator.coefficient_deg;
    auto elevator_right = elevator_left;
    elevator_right.type = ControlSurfaceType::ELEVATOR_RIGHT;
    elevator_right.name = "Elevator Right";

    auto aileron_left = makeSurface(ControlSurfaceType::AILERON_LEFT, "Aileron Left", profile.aileron);
    aileron_left.roll_coefficient = -profile.aileron.coefficient_deg;
    aileron_left.pitch_roll_coupling = profile.aileron_pitch_roll_coupling_deg;
    auto aileron_right = aileron_left;
    aileron_right.type = ControlSurfaceType::AILERON_RIGHT;
    aileron_right.name = "Aileron Right";
    aileron_right.roll_coefficient = profile.aileron.coefficient_deg;

    auto rudder = makeSurface(ControlSurfaceType::RUDDER_UPPER, "Rudder", profile.rudder);
    rudder.yaw_coefficient = profile.rudder.coefficient_deg;
    return {elevator_left, elevator_right, aileron_left, aileron_right, rudder};
}

}

// Constructor
ControlSurfaceMixer::ControlSurfaceMixer(const AircraftConfiguration& config)
    : aircraft_config_(config),
      rate_limiting_enabled_(true),
      load_factor_limiting_enabled_(true),
      initialized_(false),
      total_mix_calls_(0),
      saturation_events_(0),
      rate_limit_events_(0) {
    last_update_time_ = std::chrono::steady_clock::now();
}

// Initialize the mixer
StatusCode ControlSurfaceMixer::initialize() {
    AP_REQUIREMENT_TRACE("FCC-SURF-1.1", "Initialize control surface mixer with aircraft-specific configuration");
    AP_REQUIREMENT_TRACE("FCC-SURF-1.2", "Configure rate limiting per DO-178C requirements (10-20 deg/s)");

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Initializing Control Surface Mixer");
    std::unique_lock<std::mutex> lock(configuration_mutex_);

    // Reset all tracking structures
    previous_deflections_.clear();
    has_previous_deflection_.clear();
    saturation_status_.clear();

    for (const auto& [surface_type, config] : surface_configs_) {
        previous_deflections_[surface_type] = config.limits.neutral_position;
        has_previous_deflection_[surface_type] = false;
        saturation_status_[surface_type] = false;
    }

    // Initialize metrics
    total_mix_calls_ = 0;
    saturation_events_ = 0;
    rate_limit_events_ = 0;

    initialized_ = true;
    lock.unlock();

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Control Surface Mixer initialized successfully");
    return StatusCode::OK;
}

StatusCode ControlSurfaceMixer::setAircraftConfiguration(const AircraftConfiguration& config) {
    if (conventional_ && !validateControlSurfaces(config)) {
        return StatusCode::INVALID_CONFIGURATION;
    }
    AircraftConfiguration candidate = config;
    std::lock_guard<std::mutex> lock(configuration_mutex_);
    if (conventional_) {
        AP_REQUIREMENT_TRACE("FR-FCC-07", "Apply aircraft deflection limits, mixing and movement rates");
        auto surfaces = conventionalSurfaces(config);
        for (const auto& surface : surfaces) {
            // Reject a change that would require an immediate jump to a new stop.
            const auto position = getPreviousDeflection(surface.type);
            if (!std::isfinite(position) || position < surface.limits.max_deflection_down ||
                position > surface.limits.max_deflection_up) {
                return StatusCode::ERROR_INVALID_STATE;
            }
        }
        for (auto& surface : surfaces) {
            auto [current, inserted] = surface_configs_.try_emplace(surface.type);
            if (inserted && initialized_) {
                previous_deflections_[surface.type] = surface.limits.neutral_position;
                saturation_status_[surface.type] = false;
            }
            surface.trim_bias = current->second.trim_bias;
            current->second = std::move(surface);
        }
    }
    aircraft_config_ = std::move(candidate);
    return StatusCode::OK;
}

AircraftConfiguration ControlSurfaceMixer::getAircraftConfiguration() const {
    std::lock_guard<std::mutex> lock(configuration_mutex_);
    return aircraft_config_;
}

ControlCommands ControlSurfaceMixer::convertSafeStateCommands(
    const SafeStateControlCommands& commands) const {
    std::lock_guard<std::mutex> lock(configuration_mutex_);
    ControlCommands normalized_commands;
    if (!commands.valid ||
        !std::isfinite(commands.elevator_deg) ||
        !std::isfinite(commands.aileron_deg) ||
        !std::isfinite(commands.rudder_deg) ||
        !std::isfinite(commands.throttle_pct) ||
        commands.throttle_pct < 0.0 || commands.throttle_pct > 100.0) {
        return normalized_commands;
    }

    const auto get_axis_authority = [this](double ControlSurfaceConfig::*coefficient) {
        double authority = 0.0;
        for (const auto& [surface_type, config] : surface_configs_) {
            (void)surface_type;
            const double coefficient_value = config.*coefficient;
            if (std::isfinite(coefficient_value)) {
                authority = std::max(authority, std::abs(coefficient_value));
            }
        }
        return authority;
    };

    const auto normalize_axis = [](Degrees deflection_deg,
                                   double authority_deg,
                                   double& normalized_value) {
        if (std::abs(deflection_deg) <= std::numeric_limits<double>::epsilon()) {
            normalized_value = 0.0;
            return true;
        }
        if (!std::isfinite(authority_deg) || authority_deg <= 0.0) {
            return false;
        }
        normalized_value = std::clamp(deflection_deg / authority_deg, -1.0, 1.0);
        return true;
    };

    if (!normalize_axis(commands.elevator_deg,
                        get_axis_authority(&ControlSurfaceConfig::pitch_coefficient),
                        normalized_commands.elevator) ||
        !normalize_axis(commands.aileron_deg,
                        get_axis_authority(&ControlSurfaceConfig::roll_coefficient),
                        normalized_commands.aileron) ||
        !normalize_axis(commands.rudder_deg,
                        get_axis_authority(&ControlSurfaceConfig::yaw_coefficient),
                        normalized_commands.rudder)) {
        return ControlCommands{};
    }

    normalized_commands.throttle = commands.throttle_pct / 100.0;
    normalized_commands.valid = true;
    return normalized_commands;
}

// Main mixing function - converts normalized commands to deflection angles
ControlSurfaceDeflections ControlSurfaceMixer::mix(const ControlCommands& commands,
                                                     const AircraftState& state,
                                                     double dt,
                                                     bool state_available) {
    AP_REQUIREMENT_TRACE("FCC-SURF-2.1", "Convert normalized control commands to surface deflection angles");
    AP_REQUIREMENT_TRACE("FCC-SURF-2.2", "Apply rate limiting to all control surface commands");
    AP_REQUIREMENT_TRACE("FCC-SURF-2.3", "Enforce physical position limits for all surfaces");

    std::unique_lock<std::mutex> lock(configuration_mutex_);
    if (!initialized_) {
        lock.unlock();
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL, "Control Surface Mixer called before initialization");
        return ControlSurfaceDeflections();
    }

    total_mix_calls_++;

    // Create output structure
    ControlSurfaceDeflections deflections;
    deflections.timestamp = std::chrono::steady_clock::now();

    // Calculate time delta if not provided
    if (dt <= 0.0) {
        auto now = std::chrono::steady_clock::now();
        dt = std::chrono::duration<double>(now - last_update_time_).count();
        last_update_time_ = now;
    }

    // Limit dt to reasonable values (prevent issues on first call or timing glitches)
    dt = std::clamp(dt, 0.001, 0.1);  // 1ms to 100ms

    // Process each configured surface
    for (const auto& [surface_type, config] : surface_configs_) {
        // Step 1: Compute base deflection from mixing coefficients
        Degrees base_deflection = computeBaseDeflection(config, commands);

        // Step 2: Apply gain scheduling based on airspeed
        const auto speed = state_available ? state.airspeed : config.min_effectiveness_speed;
        Degrees scheduled_deflection = applyGainScheduling(config, base_deflection, speed);

        // Step 3: Add trim bias
        Degrees trimmed_deflection = scheduled_deflection + config.trim_bias;
        // Without a current observation, use the configured conservative target
        // and retain the slew limit from the previous surface position.
        if (!state_available && load_factor_limiting_enabled_ &&
            config.limits.load_factor_limiting_enabled) {
            trimmed_deflection = applyLoadFactorLimits(
                trimmed_deflection, config.limits, config.limits.max_load_factor);
        }

        // Step 4: Get previous deflection for rate limiting
        Degrees previous_deflection = getPreviousDeflection(surface_type);
        const bool has_previous_deflection =
            has_previous_deflection_[surface_type];

        // Step 5: Apply rate limiting if enabled
        Degrees rate_limited_deflection = trimmed_deflection;
        if (has_previous_deflection && rate_limiting_enabled_ &&
            config.limits.rate_limiting_enabled) {
            rate_limited_deflection = applyRateLimiting(
                surface_type,
                trimmed_deflection,
                previous_deflection,
                config.limits.max_rate_deg_per_sec,
                dt);

            if (std::abs(rate_limited_deflection - trimmed_deflection) > 0.01) {
                rate_limit_events_++;
            }
        }

        // Step 6: Apply load factor limits if enabled
        Degrees load_limited_deflection = rate_limited_deflection;
        if (state_available && load_factor_limiting_enabled_ &&
            config.limits.load_factor_limiting_enabled) {
            load_limited_deflection = applyLoadFactorLimits(
                rate_limited_deflection,
                config.limits,
                1.0 + state.nz);
        }

        // Step 7: Apply position limits
        Degrees final_deflection = applyPositionLimits(load_limited_deflection, config.limits);

        // Step 8: Check for saturation
        bool saturated = checkSaturation(final_deflection, config.limits);
        saturation_status_[surface_type] = saturated;
        if (saturated) {
            saturation_events_++;
        }

        // Step 9: Calculate rate for output
        Degrees rate = (final_deflection - previous_deflection) / dt;

        // Step 10: Store for next iteration
        storePreviousDeflection(surface_type, final_deflection);
        has_previous_deflection_[surface_type] = true;

        // Step 11: Map to output structure
        mapToOutput(surface_type, deflections, final_deflection);
    }

    // Set saturation flags in output
    deflections.elevator_saturated =
        saturation_status_[ControlSurfaceType::ELEVATOR_LEFT] ||
        saturation_status_[ControlSurfaceType::ELEVATOR_RIGHT];
    deflections.aileron_saturated =
        saturation_status_[ControlSurfaceType::AILERON_LEFT] ||
        saturation_status_[ControlSurfaceType::AILERON_RIGHT];
    deflections.rudder_saturated =
        saturation_status_[ControlSurfaceType::RUDDER_UPPER] ||
        saturation_status_[ControlSurfaceType::RUDDER_LOWER];

    return deflections;
}

// Compute base deflection from mixing coefficients
Degrees ControlSurfaceMixer::computeBaseDeflection(const ControlSurfaceConfig& config,
                                                     const ControlCommands& commands) const {
    // Normalize commands are in range [-1.0, 1.0]
    // We need to convert to deflection angles

    // Base deflection from primary axis
    Degrees deflection = 0.0;

    // Pitch contribution (elevator command)
    // Positive elevator command = nose up = trailing edge down
    deflection += config.pitch_coefficient * commands.elevator;

    // Roll contribution (aileron command)
    // Positive aileron command = roll right = left aileron down, right aileron up
    deflection += config.roll_coefficient * commands.aileron;

    // Yaw contribution (rudder command)
    // Positive rudder command = nose right = trailing edge left
    deflection += config.yaw_coefficient * commands.rudder;

    // Apply cross-coupling
    // Roll-pitch coupling: rolling motion can induce pitch
    deflection += config.roll_pitch_coupling * commands.aileron * commands.elevator;

    // Pitch-roll coupling: pitching motion can induce roll (e.g., elevons)
    deflection += config.pitch_roll_coupling * commands.elevator * commands.aileron;

    return deflection;
}

// Apply gain scheduling based on airspeed
Degrees ControlSurfaceMixer::applyGainScheduling(const ControlSurfaceConfig& config,
                                                   Degrees deflection,
                                                   Knots airspeed) const {
    if (!config.use_speed_scheduling) {
        return deflection;
    }

    // Calculate effectiveness factor based on dynamic pressure (proportional to V^2)
    // At low speeds, surfaces are less effective, so we may need larger deflections
    // However, for safety, we typically reduce commanded deflection at low speed
    // to avoid stall due to excessive control surface deflection

    // Clamp airspeed to valid range
    airspeed = std::clamp(airspeed,
                          config.min_effectiveness_speed,
                          config.max_effectiveness_speed);

    // Calculate effectiveness factor (linear interpolation)
    // At min speed: factor = 0.8 for reduced authority
    // At max speed: factor = 1.0 for full authority
    double speed_range = config.max_effectiveness_speed - config.min_effectiveness_speed;
    double normalized_speed =
        (airspeed - config.min_effectiveness_speed) / speed_range;
    double speed_factor = normalized_speed < 0.5
        ? 0.8 + 0.4 * normalized_speed
        : 1.0;

    return deflection * speed_factor;
}

// Apply rate limiting
Degrees ControlSurfaceMixer::applyRateLimiting(ControlSurfaceType surface_type,
                                                Degrees commanded_deflection,
                                                Degrees previous_deflection,
                                                Degrees max_rate,
                                                double dt) const {
    AP_REQUIREMENT_TRACE("FCC-SURF-3.1", "Enforce control surface rate limits per DO-178C");

    // Calculate maximum change allowed in this time step
    Degrees max_change = max_rate * dt;

    // Calculate desired change
    Degrees desired_change = commanded_deflection - previous_deflection;

    // Limit the change
    Degrees limited_change = std::clamp(desired_change, -max_change, max_change);

    // Return rate-limited deflection
    return previous_deflection + limited_change;
}

// Apply position limits
Degrees ControlSurfaceMixer::applyPositionLimits(Degrees deflection,
                                                  const ControlSurfaceLimits& limits) const {
    AP_REQUIREMENT_TRACE("FCC-SURF-3.2", "Enforce physical position limits for control surfaces");

    return std::clamp(deflection, limits.max_deflection_down, limits.max_deflection_up);
}

// Apply load factor dependent limits
Degrees ControlSurfaceMixer::applyLoadFactorLimits(Degrees deflection,
                                                     const ControlSurfaceLimits& limits,
                                                     double current_load_factor) const {
    // If below max load factor, no limiting needed
    if (std::abs(current_load_factor) < limits.max_load_factor) {
        return deflection;
    }

    // Calculate reduction factor
    // At max load factor, limit deflection to max_deflection_at_max_load
    double reduction_factor = limits.max_deflection_at_max_load /
                             std::max(limits.max_deflection_up, std::abs(limits.max_deflection_down));

    return std::clamp(deflection * reduction_factor,
                      -limits.max_deflection_at_max_load, limits.max_deflection_at_max_load);
}

// Check saturation
bool ControlSurfaceMixer::checkSaturation(Degrees deflection,
                                          const ControlSurfaceLimits& limits) const {
    const Degrees tolerance = 0.1;  // 0.1 degree tolerance
    return (deflection >= (limits.max_deflection_up - tolerance)) ||
           (deflection <= (limits.max_deflection_down + tolerance));
}

// Map surface type to output structure
void ControlSurfaceMixer::mapToOutput(ControlSurfaceType type,
                                      ControlSurfaceDeflections& deflections,
                                      Degrees value) const {
    switch (type) {
        case ControlSurfaceType::ELEVATOR_LEFT:
            deflections.elevator_left = value;
            break;
        case ControlSurfaceType::ELEVATOR_RIGHT:
            deflections.elevator_right = value;
            break;
        case ControlSurfaceType::HORIZONTAL_STABILIZER:
            deflections.horizontal_stabilizer = value;
            break;
        case ControlSurfaceType::AILERON_LEFT:
            deflections.aileron_left = value;
            break;
        case ControlSurfaceType::AILERON_RIGHT:
            deflections.aileron_right = value;
            break;
        case ControlSurfaceType::RUDDER_UPPER:
            deflections.rudder_upper = value;
            break;
        case ControlSurfaceType::RUDDER_LOWER:
            deflections.rudder_lower = value;
            break;
        case ControlSurfaceType::SPOILER_LEFT:
            deflections.spoiler_left = value;
            break;
        case ControlSurfaceType::SPOILER_RIGHT:
            deflections.spoiler_right = value;
            break;
        case ControlSurfaceType::ELEVON_LEFT:
            deflections.elevon_left = value;
            break;
        case ControlSurfaceType::ELEVON_RIGHT:
            deflections.elevon_right = value;
            break;
        case ControlSurfaceType::FLAPERON_LEFT:
            deflections.flaperon_left = value;
            break;
        case ControlSurfaceType::FLAPERON_RIGHT:
            deflections.flaperon_right = value;
            break;
        default:
            break;
    }
}

// Get previous deflection
Degrees ControlSurfaceMixer::getPreviousDeflection(ControlSurfaceType type) const {
    auto it = previous_deflections_.find(type);
    if (it != previous_deflections_.end()) {
        return it->second;
    }
    return 0.0;  // Default to neutral if no previous value
}

// Store previous deflection
void ControlSurfaceMixer::storePreviousDeflection(ControlSurfaceType type, Degrees value) {
    previous_deflections_[type] = value;
}

// Add surface configuration
StatusCode ControlSurfaceMixer::addSurface(const ControlSurfaceConfig& config) {
    std::unique_lock<std::mutex> lock(configuration_mutex_);
    if (config.limits.load_factor_limiting_enabled &&
        (!std::isfinite(config.limits.max_deflection_at_max_load) ||
         config.limits.max_deflection_at_max_load <= 0.0 ||
         !std::isfinite(config.limits.max_load_factor) || config.limits.max_load_factor <= 0.0)) {
        return StatusCode::INVALID_PARAMETER;
    }
    surface_configs_[config.type] = config;
    previous_deflections_[config.type] = config.limits.neutral_position;
    has_previous_deflection_[config.type] = false;
    saturation_status_[config.type] = false;
    lock.unlock();

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "Added control surface: " + config.name);

    return StatusCode::OK;
}

// Remove surface
StatusCode ControlSurfaceMixer::removeSurface(ControlSurfaceType type) {
    std::lock_guard<std::mutex> lock(configuration_mutex_);
    surface_configs_.erase(type);
    previous_deflections_.erase(type);
    has_previous_deflection_.erase(type);
    saturation_status_.erase(type);
    return StatusCode::OK;
}

// Set trim
StatusCode ControlSurfaceMixer::setTrim(ControlSurfaceType type, Degrees trim_degrees) {
    std::lock_guard<std::mutex> lock(configuration_mutex_);
    auto it = surface_configs_.find(type);
    if (it == surface_configs_.end()) {
        return StatusCode::NOT_FOUND;
    }

    it->second.trim_bias = trim_degrees;
    return StatusCode::OK;
}

// Get trim
Degrees ControlSurfaceMixer::getTrim(ControlSurfaceType type) const {
    std::lock_guard<std::mutex> lock(configuration_mutex_);
    auto it = surface_configs_.find(type);
    if (it == surface_configs_.end()) {
        return 0.0;
    }
    return it->second.trim_bias;
}

// Reset all surfaces
void ControlSurfaceMixer::reset() {
    std::lock_guard<std::mutex> lock(configuration_mutex_);
    for (auto& [type, config] : surface_configs_) {
        previous_deflections_[type] = config.limits.neutral_position;
        has_previous_deflection_[type] = false;
        saturation_status_[type] = false;
    }

    total_mix_calls_ = 0;
    saturation_events_ = 0;
    rate_limit_events_ = 0;
}

// Check if saturated
bool ControlSurfaceMixer::isSaturated() const {
    std::lock_guard<std::mutex> lock(configuration_mutex_);
    for (const auto& [type, saturated] : saturation_status_) {
        if (saturated) {
            return true;
        }
    }
    return false;
}

// Get saturation status
std::map<ControlSurfaceType, bool> ControlSurfaceMixer::getSaturationStatus() const {
    std::lock_guard<std::mutex> lock(configuration_mutex_);
    return saturation_status_;
}

// Get certification report
std::string ControlSurfaceMixer::getCertificationReport() const {
    std::unique_lock<std::mutex> lock(configuration_mutex_);
    const auto surfaces = surface_configs_;
    const auto saturation = saturation_status_;
    const auto calls = total_mix_calls_;
    const auto saturations = saturation_events_;
    const auto rate_limits = rate_limit_events_;
    const auto aircraft_id = aircraft_config_.aircraft_id;
    lock.unlock();
    std::ostringstream report;

    report << "Control Surface Mixer Certification Report\n";
    report << "==========================================\n\n";

    report << "Aircraft ID " << aircraft_id << "\n";
    report << "Total Mix Calls: " << calls << "\n";
    report << "Saturation Events: " << saturations << "\n";
    report << "Rate Limit Events: " << rate_limits << "\n\n";

    report << "Configured Surfaces:\n";
    for (const auto& [type, config] : surfaces) {
        report << "  - " << config.name << "\n";
        report << "    Max Up: " << config.limits.max_deflection_up << " deg\n";
        report << "    Max Down: " << config.limits.max_deflection_down << " deg\n";
        report << "    Max Rate: " << config.limits.max_rate_deg_per_sec << " deg/s\n";
        report << "    Pitch, roll and yaw coefficients " << config.pitch_coefficient << ", "
               << config.roll_coefficient << ", " << config.yaw_coefficient << " deg\n";
        report << "    Pitch roll coupling " << config.pitch_roll_coupling << " deg\n";
        report << "    Load limit " << config.limits.max_deflection_at_max_load << " deg at "
               << config.limits.max_load_factor << " g\n";
        report << "    Trim: " << config.trim_bias << " deg\n";

        auto sat_it = saturation.find(type);
        if (sat_it != saturation.end()) {
            report << "    Currently Saturated: " << (sat_it->second ? "YES" : "NO") << "\n";
        }
    }

    return report.str();
}

// Enable/disable rate limiting
void ControlSurfaceMixer::setRateLimitingEnabled(bool enabled) {
    {
        std::lock_guard<std::mutex> lock(configuration_mutex_);
        rate_limiting_enabled_ = enabled;
    }
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "Rate limiting " + std::string(enabled ? "enabled" : "disabled"));
}

// Enable/disable load factor limiting
void ControlSurfaceMixer::setLoadFactorLimitingEnabled(bool enabled) {
    {
        std::lock_guard<std::mutex> lock(configuration_mutex_);
        load_factor_limiting_enabled_ = enabled;
    }
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "Load factor limiting " + std::string(enabled ? "enabled" : "disabled"));
}

// Factory methods

std::unique_ptr<ControlSurfaceMixer> ControlSurfaceMixerFactory::createConventionalConfiguration(
    const AircraftConfiguration& config) {

    auto mixer = std::make_unique<ControlSurfaceMixer>(config);

    mixer->conventional_ = true;
    if (mixer->setAircraftConfiguration(config) != StatusCode::OK ||
        mixer->initialize() != StatusCode::OK) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL, "Invalid conventional control surface configuration");
        return nullptr;
    }
    return mixer;
}

std::unique_ptr<ControlSurfaceMixer> ControlSurfaceMixerFactory::createFlyingWingConfiguration(
    const AircraftConfiguration& config) {

    auto mixer = std::make_unique<ControlSurfaceMixer>(config);

    // Configure left elevon (combines pitch and roll)
    ControlSurfaceConfig elevon_left;
    elevon_left.type = ControlSurfaceType::ELEVON_LEFT;
    elevon_left.name = "Elevon Left";
    elevon_left.pitch_coefficient = 20.0;   // Pitch contribution
    elevon_left.roll_coefficient = 15.0;
    elevon_left.pitch_roll_coupling = 0.1;  // Small coupling term
    elevon_left.limits.max_deflection_up = 30.0;
    elevon_left.limits.max_deflection_down = -30.0;
    elevon_left.limits.max_rate_deg_per_sec = 20.0;
    elevon_left.use_speed_scheduling = true;
    mixer->addSurface(elevon_left);

    // Configure right elevon
    ControlSurfaceConfig elevon_right = elevon_left;
    elevon_right.type = ControlSurfaceType::ELEVON_RIGHT;
    elevon_right.name = "Elevon Right";
    elevon_right.roll_coefficient = -15.0;
    mixer->addSurface(elevon_right);

    mixer->initialize();

    return mixer;
}

std::unique_ptr<ControlSurfaceMixer> ControlSurfaceMixerFactory::createVTailConfiguration(
    const AircraftConfiguration& config) {

    auto mixer = std::make_unique<ControlSurfaceMixer>(config);

    // For V-tail, the surfaces combine pitch and yaw control
    // Left V-tail: pitch + yaw
    // Right V-tail: pitch - yaw

    ControlSurfaceConfig vtail_left;
    vtail_left.type = ControlSurfaceType::ELEVATOR_LEFT;  // Reuse elevator type
    vtail_left.name = "V-Tail Left";
    vtail_left.pitch_coefficient = 20.0;
    vtail_left.yaw_coefficient = 15.0;
    vtail_left.limits.max_deflection_up = 25.0;
    vtail_left.limits.max_deflection_down = -25.0;
    vtail_left.limits.max_rate_deg_per_sec = 15.0;
    mixer->addSurface(vtail_left);

    ControlSurfaceConfig vtail_right = vtail_left;
    vtail_right.type = ControlSurfaceType::ELEVATOR_RIGHT;
    vtail_right.name = "V-Tail Right";
    vtail_right.yaw_coefficient = -15.0;  // Opposite sign for yaw
    mixer->addSurface(vtail_right);

    // Standard ailerons
    ControlSurfaceConfig aileron_left;
    aileron_left.type = ControlSurfaceType::AILERON_LEFT;
    aileron_left.name = "Aileron Left";
    aileron_left.roll_coefficient = -20.0;
    aileron_left.limits.max_deflection_up = 20.0;
    aileron_left.limits.max_deflection_down = -20.0;
    aileron_left.limits.max_rate_deg_per_sec = 20.0;
    mixer->addSurface(aileron_left);

    ControlSurfaceConfig aileron_right = aileron_left;
    aileron_right.type = ControlSurfaceType::AILERON_RIGHT;
    aileron_right.name = "Aileron Right";
    aileron_right.roll_coefficient = 20.0;
    mixer->addSurface(aileron_right);

    mixer->initialize();

    return mixer;
}

} // namespace ap
