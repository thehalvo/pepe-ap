#ifndef AIRCRAFT_DYNAMICS_MODEL_H
#define AIRCRAFT_DYNAMICS_MODEL_H

#include <memory>
#include <vector>
#include <Eigen/Dense>
#include <chrono>
#include <random>
#include <mutex>
#include "ap_types.h"

namespace ap {
namespace test {

/**
 * @brief Atmospheric conditions model
 * 
 * Contains properties of the atmosphere at the current position
 */
struct AtmosphericConditions {
    double pressure_hPa = 1013.25;       // Atmospheric pressure in hectopascals
    double temperature_C = 15.0;         // Temperature in Celsius
    double density_kgm3 = 1.225;         // Air density in kg/m^3
    double speed_of_sound_mps = 340.0;   // Speed of sound in m/s

    // Wind components in m/s
    double wind_velocity_north = 0.0;    // North component of wind
    double wind_velocity_east = 0.0;     // East component of wind
    double wind_velocity_down = 0.0;     // Down component of wind

    // Turbulence intensities (standard deviation in m/s)
    double turbulence_intensity_horizontal = 0.0;  // Horizontal turbulence intensity
    double turbulence_intensity_vertical = 0.0;    // Vertical turbulence intensity
};

/**
 * @brief Air data structure for simulation
 */
struct AirData {
    double indicated_airspeed = 0.0;
    double calibrated_airspeed = 0.0;
    double true_airspeed = 0.0;
    double mach = 0.0;
    double pressure_altitude = 0.0;
    double barometric_altitude = 0.0;
    double vertical_speed = 0.0;
    double angle_of_attack = 0.0;
    double angle_of_sideslip = 0.0;
    double static_pressure = 0.0;
    double dynamic_pressure = 0.0;
    double total_temperature = 0.0;
    double static_temperature = 0.0;
    std::chrono::system_clock::time_point timestamp;
    bool valid = true;
};

/**
 * @brief Inertial data structure for simulation
 */
struct InertialData {
    union { double pitch_deg = 0.0; double pitch; };
    union { double roll_deg = 0.0; double roll; };
    union { double heading_deg = 0.0; double yaw; double heading; };
    union { double pitch_rate_dps = 0.0; double pitch_rate; };
    union { double roll_rate_dps = 0.0; double roll_rate; };
    union { double yaw_rate_dps = 0.0; double yaw_rate; };
    union { double ax_g = 0.0; double x_acceleration; };
    union { double ay_g = 0.0; double y_acceleration; };
    union { double az_g = 0.0; double z_acceleration; double load_factor_z; };
    double latitude = 0.0;
    double longitude = 0.0;
    double ground_speed = 0.0;
    double ground_track = 0.0;
    std::chrono::system_clock::time_point timestamp;
    bool valid = true;
};

/**
 * @brief GPS data structure for simulation
 */
struct GPSData {
    double latitude_deg = 0.0;
    double longitude_deg = 0.0;
    double altitude_m = 0.0;
    double ground_speed_mps = 0.0;
    double track_deg = 0.0;
    double vertical_speed_mps = 0.0;
    double hdop = 1.0;
    double vdop = 1.0;
    int satellites_tracked = 12;
    bool position_valid = true;
    std::chrono::system_clock::time_point timestamp;
};

/**
 * @brief Aircraft configuration parameters
 * 
 * Contains the physical properties of the aircraft
 */
struct AircraftConfiguration {
    // Aircraft mass properties
    double mass_kg = 50000.0;                // Mass in kg
    Eigen::Matrix3d inertia_tensor = Eigen::Matrix3d::Zero();
    Eigen::Vector3d center_of_gravity_m = Eigen::Vector3d::Zero();

    // Aircraft geometry
    double wing_area_m2 = 120.0;             // Wing area in m^2
    double wing_span_m = 35.0;               // Wing span in m
    double mean_aerodynamic_chord_m = 4.0;   // Mean aerodynamic chord in m
    
    // Control surface effectiveness
    double elevator_effectiveness = 1.0;     // Elevator effectiveness factor
    double aileron_effectiveness = 1.0;      // Aileron effectiveness factor
    double rudder_effectiveness = 1.0;       // Rudder effectiveness factor
    
    // Engine parameters
    int num_engines = 2;                     // Number of engines
    double max_thrust_per_engine_N = 70000.0;// Maximum thrust per engine in Newtons
    double engine_response_time_constant = 2.0; // Engine response time constant in seconds
    
    // Engine positions relative to CG (m)
    std::vector<Eigen::Vector3d> engine_positions;
};

/**
 * @brief Aerodynamic coefficients lookup table
 * 
 * Contains the aerodynamic coefficients as functions of angle of attack, sideslip,
 * and control surface deflections
 */
struct AerodynamicCoefficients {
    // Force coefficients
    double CL = 0.0;       // Lift coefficient
    double CD = 0.0;       // Drag coefficient
    double CY = 0.0;       // Side force coefficient
    
    // Moment coefficients
    double Cl = 0.0;       // Rolling moment coefficient
    double Cm = 0.0;       // Pitching moment coefficient
    double Cn = 0.0;       // Yawing moment coefficient
};

struct AircraftModelState {
    double altitude = 10000.0;
    double airspeed = 250.0;
    double heading = 0.0;
    double pitch = 0.0;
    double roll = 0.0;
    double yaw = 0.0;
    double flap_position_deg = 0.0;
    double angle_of_attack_deg = 0.0;
    double pitch_rate_deg_s = 0.0;
    double roll_rate_deg_s = 0.0;
    double yaw_rate_deg_s = 0.0;
    bool gear_extended = false;
};

/**
 * @brief Aircraft dynamics model for realistic flight dynamics simulation
 * 
 * This class implements a full 6DOF (degrees of freedom) flight dynamics model
 * for testing autopilot systems with realistic aircraft behavior.
 */
class AircraftDynamicsModel {
public:
    // Constructor with aircraft configuration
    AircraftDynamicsModel(const AircraftConfiguration& config);
    
    // Initialize the model
    bool initialize();
    
    // Update the model for a time step
    void update(double dt_seconds);
    
    // Return true when the model accepted the valid command without clipping.
    bool setControls(const ControlCommands& controls);
    
    // Get current aircraft state
    AircraftState getAircraftState() const;

    // Set deterministic initial conditions for a HIL scenario
    void setState(const AircraftModelState& state);
    
    // Get comprehensive air data
    AirData getAirData() const;
    
    // Get inertial data
    InertialData getInertialData() const;
    
    // Set atmospheric conditions
    void setAtmosphericConditions(const AtmosphericConditions& conditions);
    
    // Get atmospheric conditions
    AtmosphericConditions getAtmosphericConditions() const;
    
    // Apply a force to the aircraft (for testing external forces like turbulence)
    void applyExternalForce(const Eigen::Vector3d& force, const Eigen::Vector3d& application_point);
    
    // Apply a moment to the aircraft (for testing external moments)
    void applyExternalMoment(const Eigen::Vector3d& moment);
    
    // Reset the model to initial conditions
    void reset();

private:
    // Aircraft configuration
    AircraftConfiguration config_;
    
    // Current atmospheric conditions
    AtmosphericConditions atmosphere_;
    
    // Control inputs
    ControlCommands controls_;
    
    // Current engine thrust (Newtons)
    std::vector<double> engine_thrust_N_;
    
    // Aircraft state vectors
    Eigen::Vector3d position_ned_m_;         // Position in NED coordinates (m)
    Eigen::Vector3d velocity_ned_mps_;       // Velocity in NED coordinates (m/s)
    Eigen::Vector3d velocity_body_mps_;      // Velocity in body coordinates (m/s)
    
    Eigen::Quaterniond orientation_;         // Orientation quaternion
    Eigen::Vector3d angular_velocity_rps_;   // Angular velocity (rad/s)
    double flap_position_deg_ = 0.0;
    bool gear_extended_ = false;
    
    // External forces and moments for testing
    Eigen::Vector3d external_force_N_;       // External force in body coordinates (N)
    Eigen::Vector3d external_moment_Nm_;     // External moment in body coordinates (N-m)
    
    // Update engine thrust based on throttle command
    void updateEngineThrust(double dt_seconds);
    
    // Compute aerodynamic coefficients
    AerodynamicCoefficients computeAerodynamicCoefficients() const;
    
    // Compute forces and moments
    void computeForcesAndMoments(
        Eigen::Vector3d& total_force,
        Eigen::Vector3d& total_moment,
        const AerodynamicCoefficients& aero_coeffs) const;
    
    // Compute air properties at current altitude
    void computeAtmosphereProperties();
    
    // Update the aircraft state
    void integrateState(
        double dt_seconds, 
        const Eigen::Vector3d& total_force, 
        const Eigen::Vector3d& total_moment);
    
    // Convert quaternion to Euler angles
    Eigen::Vector3d quaternionToEuler(const Eigen::Quaterniond& q) const;
    
    // Random number generation for turbulence
    std::mt19937 gen_{std::random_device{}()};
    std::normal_distribution<> normal_dist_{0.0, 1.0};

    mutable std::mutex state_mutex_;
    bool numerical_fault_reported_ = false;

    void sanitizeState();
};

} // namespace test
} // namespace ap

#endif // AIRCRAFT_DYNAMICS_MODEL_H
