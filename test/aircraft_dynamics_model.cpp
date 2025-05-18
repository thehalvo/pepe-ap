#include "aircraft_dynamics_model.h"
#include <cmath>
#include <iostream>

namespace ap {
namespace test {

// Constants
constexpr double GRAVITY_MPS2 = 9.80665;  // Gravity in m/s^2
constexpr double DEG_TO_RAD = M_PI / 180.0;
constexpr double RAD_TO_DEG = 180.0 / M_PI;
constexpr double FEET_TO_METERS = 0.3048;
constexpr double METERS_TO_FEET = 1.0 / FEET_TO_METERS;
constexpr double KNOTS_TO_MPS = 0.514444;
constexpr double MPS_TO_KNOTS = 1.0 / KNOTS_TO_MPS;

AircraftDynamicsModel::AircraftDynamicsModel(const AircraftConfiguration& config)
    : config_(config) {
    
    // Initialize arrays based on number of engines
    engine_thrust_N_.resize(config_.num_engines, 0.0);
    
    // Default engine positions if not specified
    if (config_.engine_positions.empty()) {
        config_.engine_positions.resize(config_.num_engines);
        
        if (config_.num_engines == 1) {
            // Single engine - assume on centerline
            config_.engine_positions[0] = Eigen::Vector3d(0.0, 0.0, 0.0);
        } else if (config_.num_engines == 2) {
            // Twin engine - assume symmetric on wings
            double engine_y = config_.wing_span_m / 4.0;  // Assume engines at 1/4 of wingspan
            config_.engine_positions[0] = Eigen::Vector3d(0.0, -engine_y, 0.0);
            config_.engine_positions[1] = Eigen::Vector3d(0.0, engine_y, 0.0);
        } else if (config_.num_engines == 4) {
            // Four engines - assume two on each wing
            double engine_y1 = config_.wing_span_m / 6.0;  // Inboard engines
            double engine_y2 = config_.wing_span_m / 3.0;  // Outboard engines
            config_.engine_positions[0] = Eigen::Vector3d(0.0, -engine_y2, 0.0);
            config_.engine_positions[1] = Eigen::Vector3d(0.0, -engine_y1, 0.0);
            config_.engine_positions[2] = Eigen::Vector3d(0.0, engine_y1, 0.0);
            config_.engine_positions[3] = Eigen::Vector3d(0.0, engine_y2, 0.0);
        }
    }
    
    // Initialize defaults for inertia tensor if not specified
    if (config_.inertia_tensor.isZero()) {
        // Approximate inertia tensor based on aircraft dimensions and mass
        double Ixx = config_.mass_kg * pow(config_.wing_span_m / 4.0, 2) / 3.0; // Roll inertia
        double Iyy = config_.mass_kg * pow(config_.mean_aerodynamic_chord_m * 5.0, 2) / 3.0; // Pitch inertia
        double Izz = config_.mass_kg * pow((config_.wing_span_m + config_.mean_aerodynamic_chord_m) / 4.0, 2) / 3.0; // Yaw inertia
        
        config_.inertia_tensor = Eigen::Matrix3d::Zero();
        config_.inertia_tensor(0, 0) = Ixx;
        config_.inertia_tensor(1, 1) = Iyy;
        config_.inertia_tensor(2, 2) = Izz;
    }
}

bool AircraftDynamicsModel::initialize() {
    // Initialize state variables
    position_ned_m_ = Eigen::Vector3d(0.0, 0.0, -10000.0 * FEET_TO_METERS); // Start at 10,000 ft
    velocity_ned_mps_ = Eigen::Vector3d(250.0 * KNOTS_TO_MPS, 0.0, 0.0);    // 250 knots forward
    velocity_body_mps_ = velocity_ned_mps_;  // Assume aligned with NED initially
    
    // Initialize orientation as level flight
    orientation_ = Eigen::Quaterniond::Identity();
    angular_velocity_rps_ = Eigen::Vector3d::Zero();
    
    // Initialize atmosphere
    computeAtmosphereProperties();
    
    // Initialize external forces and moments to zero
    external_force_N_ = Eigen::Vector3d::Zero();
    external_moment_Nm_ = Eigen::Vector3d::Zero();
    
    return true;
}

void AircraftDynamicsModel::update(double dt_seconds) {
    // 1. Update engine thrust
    updateEngineThrust(dt_seconds);
    
    // 2. Compute aerodynamic coefficients
    AerodynamicCoefficients aero_coeffs = computeAerodynamicCoefficients();
    
    // 3. Compute forces and moments
    Eigen::Vector3d total_force;
    Eigen::Vector3d total_moment;
    computeForcesAndMoments(total_force, total_moment, aero_coeffs);
    
    // 4. Integrate state
    integrateState(dt_seconds, total_force, total_moment);
    
    // 5. Update atmosphere properties
    computeAtmosphereProperties();
}

void AircraftDynamicsModel::setControls(const ControlCommands& controls) {
    controls_ = controls;
}

AircraftState AircraftDynamicsModel::getAircraftState() const {
    AircraftState state;
    
    // Convert quaternion to Euler angles
    Eigen::Vector3d euler = quaternionToEuler(orientation_);
    
    // Populate attitude
    state.attitude.pitch = euler.x() * RAD_TO_DEG;
    state.attitude.roll = euler.y() * RAD_TO_DEG;
    state.attitude.yaw = euler.z() * RAD_TO_DEG;
    
    // Angular rates
    state.pitch_rate = angular_velocity_rps_.x() * RAD_TO_DEG;
    state.roll_rate = angular_velocity_rps_.y() * RAD_TO_DEG;
    state.yaw_rate = angular_velocity_rps_.z() * RAD_TO_DEG;
    
    // Accelerations (Nx, Ny, Nz)
    // Compute body accelerations from forces and mass
    Eigen::Vector3d accel_body_mps2;
    AerodynamicCoefficients aero_coeffs = computeAerodynamicCoefficients();
    Eigen::Vector3d force, moment;
    computeForcesAndMoments(force, moment, aero_coeffs);
    
    accel_body_mps2 = force / config_.mass_kg;
    
    // Convert to g units and account for gravity
    state.nx = accel_body_mps2.x() / GRAVITY_MPS2;
    state.ny = accel_body_mps2.y() / GRAVITY_MPS2;
    state.nz = accel_body_mps2.z() / GRAVITY_MPS2;
    
    // Airspeed - compute from body velocity
    double airspeed_mps = velocity_body_mps_.norm();
    state.airspeed = airspeed_mps * MPS_TO_KNOTS;
    
    // Altitude
    state.altitude = -position_ned_m_.z() * METERS_TO_FEET; // NED has down positive
    
    // Angle of attack and sideslip
    if (velocity_body_mps_.x() != 0.0) {
        state.angle_of_attack = atan2(velocity_body_mps_.z(), velocity_body_mps_.x()) * RAD_TO_DEG;
        state.sideslip_angle = atan2(velocity_body_mps_.y(), velocity_body_mps_.x()) * RAD_TO_DEG;
    } else {
        state.angle_of_attack = 0.0;
        state.sideslip_angle = 0.0;
    }
    
    return state;
}

AirData AircraftDynamicsModel::getAirData() const {
    AirData data;
    
    // Calculate airspeeds
    double airspeed_mps = velocity_body_mps_.norm();
    data.indicated_airspeed = airspeed_mps * MPS_TO_KNOTS;
    data.calibrated_airspeed = data.indicated_airspeed; // Assume calibrated equals indicated for now
    data.true_airspeed = data.indicated_airspeed;      // Assume true equals indicated for now
    
    // Calculate Mach number
    data.mach = airspeed_mps / atmosphere_.speed_of_sound_mps;
    
    // Altitude data
    data.pressure_altitude = -position_ned_m_.z() * METERS_TO_FEET; // NED has down positive
    data.barometric_altitude = data.pressure_altitude; // Assume baro equals pressure for now
    
    // Vertical speed (use NED velocity - Z component is downward)
    data.vertical_speed = -velocity_ned_mps_.z() * METERS_TO_FEET * 60.0; // Convert to feet per minute
    
    // Angle of attack and sideslip
    if (velocity_body_mps_.x() != 0.0) {
        data.angle_of_attack = atan2(velocity_body_mps_.z(), velocity_body_mps_.x()) * RAD_TO_DEG;
        data.angle_of_sideslip = atan2(velocity_body_mps_.y(), velocity_body_mps_.x()) * RAD_TO_DEG;
    } else {
        data.angle_of_attack = 0.0;
        data.angle_of_sideslip = 0.0;
    }
    
    // Pressure data
    data.static_pressure = atmosphere_.pressure_hPa;
    
    // Dynamic pressure (1/2 * rho * V^2)
    data.dynamic_pressure = 0.5 * atmosphere_.density_kgm3 * pow(airspeed_mps, 2) * 0.020885434273; // Convert to PSF
    
    // Temperature data
    data.total_temperature = atmosphere_.temperature_C;
    data.static_temperature = data.total_temperature; // Simplification
    
    // Set timestamp
    data.timestamp = std::chrono::system_clock::now();
    
    return data;
}

InertialData AircraftDynamicsModel::getInertialData() const {
    InertialData data;
    
    // Convert quaternion to Euler angles
    Eigen::Vector3d euler = quaternionToEuler(orientation_);
    
    // Populate attitude
    data.pitch = euler.x() * RAD_TO_DEG;
    data.roll = euler.y() * RAD_TO_DEG;
    data.yaw = euler.z() * RAD_TO_DEG;
    
    // Angular rates
    data.pitch_rate = angular_velocity_rps_.x() * RAD_TO_DEG;
    data.roll_rate = angular_velocity_rps_.y() * RAD_TO_DEG;
    data.yaw_rate = angular_velocity_rps_.z() * RAD_TO_DEG;
    
    // Accelerations
    // Compute body accelerations from forces and mass
    Eigen::Vector3d accel_body_mps2;
    AerodynamicCoefficients aero_coeffs = computeAerodynamicCoefficients();
    Eigen::Vector3d force, moment;
    computeForcesAndMoments(force, moment, aero_coeffs);
    
    accel_body_mps2 = force / config_.mass_kg;
    
    data.x_acceleration = accel_body_mps2.x();
    data.y_acceleration = accel_body_mps2.y();
    data.z_acceleration = accel_body_mps2.z();
    
    // Position data (latitude and longitude not implemented in this model)
    data.latitude = 0.0;
    data.longitude = 0.0;
    
    // Ground speed and track (assuming no wind)
    data.ground_speed = velocity_ned_mps_.head<2>().norm() * MPS_TO_KNOTS;
    data.ground_track = atan2(velocity_ned_mps_.y(), velocity_ned_mps_.x()) * RAD_TO_DEG;
    if (data.ground_track < 0) {
        data.ground_track += 360.0;
    }
    
    // Set timestamp
    data.timestamp = std::chrono::system_clock::now();
    
    return data;
}

void AircraftDynamicsModel::setAtmosphericConditions(const AtmosphericConditions& conditions) {
    atmosphere_ = conditions;
}

AtmosphericConditions AircraftDynamicsModel::getAtmosphericConditions() const {
    return atmosphere_;
}

void AircraftDynamicsModel::applyExternalForce(const Eigen::Vector3d& force, const Eigen::Vector3d& application_point) {
    // Add force to external force vector
    external_force_N_ += force;
    
    // Compute moment due to force
    Eigen::Vector3d moment = (application_point - config_.center_of_gravity_m).cross(force);
    external_moment_Nm_ += moment;
}

void AircraftDynamicsModel::applyExternalMoment(const Eigen::Vector3d& moment) {
    external_moment_Nm_ += moment;
}

void AircraftDynamicsModel::reset() {
    initialize();
}

void AircraftDynamicsModel::updateEngineThrust(double dt_seconds) {
    // Time constant for engine response
    double time_constant = config_.engine_response_time_constant;
    double response_factor = dt_seconds / (time_constant + dt_seconds);
    
    // Update each engine
    for (int i = 0; i < config_.num_engines; ++i) {
        // Target thrust based on throttle command
        double target_thrust = controls_.throttle * config_.max_thrust_per_engine_N;
        
        // Apply first-order lag response
        engine_thrust_N_[i] += response_factor * (target_thrust - engine_thrust_N_[i]);
    }
}

AerodynamicCoefficients AircraftDynamicsModel::computeAerodynamicCoefficients() const {
    AerodynamicCoefficients coeffs;
    
    // Get angle of attack and sideslip in degrees
    double alpha_deg = 0.0;
    double beta_deg = 0.0;
    
    if (velocity_body_mps_.x() != 0.0) {
        alpha_deg = atan2(velocity_body_mps_.z(), velocity_body_mps_.x()) * RAD_TO_DEG;
        beta_deg = atan2(velocity_body_mps_.y(), velocity_body_mps_.x()) * RAD_TO_DEG;
    }
    
    // Basic lift coefficient - linear region with stall at high AoA
    if (alpha_deg < 15.0) {
        // Linear region - approximately 0.1 per degree
        coeffs.CL = 0.2 + 0.1 * alpha_deg;
    } else if (alpha_deg < 20.0) {
        // Stall region - decreasing lift
        coeffs.CL = 1.7 - 0.05 * (alpha_deg - 15.0);
    } else {
        // Deep stall - low lift
        coeffs.CL = 1.45 - 0.01 * (alpha_deg - 20.0);
    }
    
    // Basic drag coefficient - quadratic with angle of attack
    coeffs.CD = 0.02 + 0.01 * pow(alpha_deg, 2) + 0.005 * pow(beta_deg, 2);
    
    // Side force coefficient - mainly due to sideslip
    coeffs.CY = -0.1 * beta_deg;
    
    // Rolling moment - due to sideslip and control input
    coeffs.Cl = -0.01 * beta_deg + 0.05 * controls_.aileron * config_.aileron_effectiveness;
    
    // Pitching moment - stability and control input
    coeffs.Cm = -0.02 * (alpha_deg - 5.0) + 0.05 * controls_.elevator * config_.elevator_effectiveness;
    
    // Yawing moment - stability and control input
    coeffs.Cn = 0.01 * beta_deg + 0.05 * controls_.rudder * config_.rudder_effectiveness;
    
    return coeffs;
}

void AircraftDynamicsModel::computeForcesAndMoments(
    Eigen::Vector3d& total_force, 
    Eigen::Vector3d& total_moment,
    const AerodynamicCoefficients& aero_coeffs) {
    
    // Compute dynamic pressure
    double airspeed_mps = velocity_body_mps_.norm();
    double dynamic_pressure = 0.5 * atmosphere_.density_kgm3 * pow(airspeed_mps, 2);
    
    // Compute aerodynamic forces in body axes
    double lift_force = aero_coeffs.CL * dynamic_pressure * config_.wing_area_m2;
    double drag_force = aero_coeffs.CD * dynamic_pressure * config_.wing_area_m2;
    double side_force = aero_coeffs.CY * dynamic_pressure * config_.wing_area_m2;
    
    // Convert to body axes (assuming small angle of attack and sideslip for simplicity)
    double alpha = 0.0;
    double beta = 0.0;
    
    if (velocity_body_mps_.x() != 0.0) {
        alpha = atan2(velocity_body_mps_.z(), velocity_body_mps_.x());
        beta = atan2(velocity_body_mps_.y(), velocity_body_mps_.x());
    }
    
    // Force components in body axes
    Eigen::Vector3d aero_force;
    aero_force.x() = -drag_force * cos(alpha) * cos(beta) + side_force * sin(beta) - lift_force * sin(alpha) * cos(beta);
    aero_force.y() = -drag_force * sin(beta) - side_force * cos(beta) - lift_force * sin(alpha) * sin(beta);
    aero_force.z() = -drag_force * sin(alpha) + lift_force * cos(alpha);
    
    // Engine forces (assume aligned with body X-axis for simplicity)
    Eigen::Vector3d engine_force = Eigen::Vector3d::Zero();
    for (const auto& thrust : engine_thrust_N_) {
        engine_force.x() += thrust;
    }
    
    // Gravity force in body axes
    Eigen::Vector3d gravity_force_ned(0.0, 0.0, config_.mass_kg * GRAVITY_MPS2);
    Eigen::Vector3d gravity_force_body = orientation_.inverse() * gravity_force_ned;
    
    // Sum up all forces
    total_force = aero_force + engine_force + gravity_force_body + external_force_N_;
    
    // Compute aerodynamic moments
    Eigen::Vector3d aero_moment;
    aero_moment.x() = aero_coeffs.Cl * dynamic_pressure * config_.wing_area_m2 * config_.wing_span_m;
    aero_moment.y() = aero_coeffs.Cm * dynamic_pressure * config_.wing_area_m2 * config_.mean_aerodynamic_chord_m;
    aero_moment.z() = aero_coeffs.Cn * dynamic_pressure * config_.wing_area_m2 * config_.wing_span_m;
    
    // Engine moments (due to offset from CG)
    Eigen::Vector3d engine_moment = Eigen::Vector3d::Zero();
    for (int i = 0; i < config_.num_engines; ++i) {
        Eigen::Vector3d engine_force_vec(engine_thrust_N_[i], 0.0, 0.0);
        engine_moment += config_.engine_positions[i].cross(engine_force_vec);
    }
    
    // Sum up all moments
    total_moment = aero_moment + engine_moment + external_moment_Nm_;
}

void AircraftDynamicsModel::computeAtmosphereProperties() {
    // Get altitude in meters
    double altitude_m = -position_ned_m_.z();
    
    // International Standard Atmosphere model (simplified)
    if (altitude_m <= 11000.0) {
        // Troposphere
        double temperature_K = 288.15 - 0.0065 * altitude_m;
        double ratio = pow(temperature_K / 288.15, 5.255);
        atmosphere_.pressure_hPa = 1013.25 * ratio;
        atmosphere_.temperature_C = temperature_K - 273.15;
        atmosphere_.density_kgm3 = 1.225 * ratio * 288.15 / temperature_K;
    } else {
        // Stratosphere (simplified)
        double temperature_K = 216.65;
        double ratio = exp(-0.00015769 * (altitude_m - 11000.0));
        atmosphere_.pressure_hPa = 226.32 * ratio;
        atmosphere_.temperature_C = temperature_K - 273.15;
        atmosphere_.density_kgm3 = 0.3639 * ratio;
    }
    
    // Speed of sound
    atmosphere_.speed_of_sound_mps = sqrt(1.4 * 287.0 * (atmosphere_.temperature_C + 273.15));
    
    // Add turbulence to wind if enabled
    if (atmosphere_.turbulence_intensity_horizontal > 0.0) {
        double noise_x = normal_dist_(gen_) * atmosphere_.turbulence_intensity_horizontal;
        double noise_y = normal_dist_(gen_) * atmosphere_.turbulence_intensity_horizontal;
        atmosphere_.wind_velocity_north += noise_x;
        atmosphere_.wind_velocity_east += noise_y;
    }
    
    if (atmosphere_.turbulence_intensity_vertical > 0.0) {
        double noise_z = normal_dist_(gen_) * atmosphere_.turbulence_intensity_vertical;
        atmosphere_.wind_velocity_down += noise_z;
    }
}

void AircraftDynamicsModel::integrateState(
    double dt_seconds, 
    const Eigen::Vector3d& total_force, 
    const Eigen::Vector3d& total_moment) {
    
    // 1. Integrate linear velocity
    Eigen::Vector3d acceleration_body = total_force / config_.mass_kg;
    velocity_body_mps_ += acceleration_body * dt_seconds;
    
    // 2. Integrate angular velocity
    Eigen::Vector3d angular_acceleration = 
        config_.inertia_tensor.inverse() * 
        (total_moment - angular_velocity_rps_.cross(config_.inertia_tensor * angular_velocity_rps_));
    
    angular_velocity_rps_ += angular_acceleration * dt_seconds;
    
    // 3. Integrate orientation
    Eigen::Quaterniond angular_velocity_quat(0.0, 
                                            angular_velocity_rps_.x(), 
                                            angular_velocity_rps_.y(), 
                                            angular_velocity_rps_.z());
    
    Eigen::Quaterniond derivative = 0.5 * (orientation_ * angular_velocity_quat);
    
    orientation_.w() += derivative.w() * dt_seconds;
    orientation_.x() += derivative.x() * dt_seconds;
    orientation_.y() += derivative.y() * dt_seconds;
    orientation_.z() += derivative.z() * dt_seconds;
    
    // Normalize quaternion
    orientation_.normalize();
    
    // 4. Integrate position
    // Convert body velocity to NED
    velocity_ned_mps_ = orientation_ * velocity_body_mps_;
    
    // Add wind contribution to NED velocity
    Eigen::Vector3d wind_ned(atmosphere_.wind_velocity_north, 
                          atmosphere_.wind_velocity_east, 
                          atmosphere_.wind_velocity_down);
    
    // Ground velocity is air velocity plus wind
    Eigen::Vector3d ground_velocity_ned = velocity_ned_mps_ + wind_ned;
    
    // Update position
    position_ned_m_ += ground_velocity_ned * dt_seconds;
    
    // Prevent aircraft from going below ground
    if (position_ned_m_.z() > 0.0) {
        position_ned_m_.z() = 0.0;
        velocity_ned_mps_.z() = 0.0;
    }
}

Eigen::Vector3d AircraftDynamicsModel::quaternionToEuler(const Eigen::Quaterniond& q) const {
    Eigen::Vector3d euler;
    
    // Roll (x-axis rotation)
    double sinr_cosp = 2.0 * (q.w() * q.x() + q.y() * q.z());
    double cosr_cosp = 1.0 - 2.0 * (q.x() * q.x() + q.y() * q.y());
    euler.y() = atan2(sinr_cosp, cosr_cosp);
    
    // Pitch (y-axis rotation)
    double sinp = 2.0 * (q.w() * q.y() - q.z() * q.x());
    if (fabs(sinp) >= 1.0) {
        euler.x() = copysign(M_PI / 2.0, sinp); // Use 90 degrees if out of range
    } else {
        euler.x() = asin(sinp);
    }
    
    // Yaw (z-axis rotation)
    double siny_cosp = 2.0 * (q.w() * q.z() + q.x() * q.y());
    double cosy_cosp = 1.0 - 2.0 * (q.y() * q.y() + q.z() * q.z());
    euler.z() = atan2(siny_cosp, cosy_cosp);
    
    return euler;
}

} // namespace test
} // namespace ap