/*
 * GPWS Mode Processors
 * 
 * This file defines the interface and implementations for individual GPWS
 * mode processors, each handling specific terrain and ground proximity
 * warning conditions.
 * 
 * DO-178C DAL B compliance required for safety-critical mode processing.
 * 
 * @file gpws_modes.h
 * @author Claude Code
 * @date 2025-07-08
 * @version 1.0
 */

#pragma once

#include <memory>
#include <vector>
#include <chrono>
#include <string>

#include "gpws_system.h"
#include "navigation_database.h"

namespace autopilot {
namespace gpws {

/**
 * @brief Base class for GPWS mode processors
 * 
 * Abstract base class defining the interface for all GPWS mode processors.
 * Each mode processor handles specific terrain and ground proximity conditions.
 */
class GPWSModeProcessor {
public:
    virtual ~GPWSModeProcessor() = default;
    
    /**
     * @brief Initialize mode processor
     * 
     * @param config GPWS configuration
     * @param nav_database Navigation database for terrain data
     * @return GPWSStatusCode indicating initialization status
     */
    virtual GPWSStatusCode initialize(
        const GPWSConfiguration& config,
        std::shared_ptr<NavigationDatabaseManager> nav_database
    ) = 0;
    
    /**
     * @brief Process aircraft state for mode-specific alerts
     * 
     * @param state Current aircraft state
     * @param alerts Vector to receive generated alerts
     * @return GPWSStatusCode indicating processing status
     */
    virtual GPWSStatusCode processState(
        const AircraftState& state,
        std::vector<GPWSAlert>& alerts
    ) = 0;
    
    /**
     * @brief Get mode identifier
     * 
     * @return GPWS mode identifier
     */
    virtual GPWSMode getMode() const = 0;
    
    /**
     * @brief Check if mode is enabled
     * 
     * @return true if mode is enabled
     */
    virtual bool isEnabled() const = 0;
    
    /**
     * @brief Enable or disable mode
     * 
     * @param enabled true to enable, false to disable
     */
    virtual void setEnabled(bool enabled) = 0;
    
    /**
     * @brief Update mode configuration
     * 
     * @param config New configuration parameters
     * @return GPWSStatusCode indicating configuration update status
     */
    virtual GPWSStatusCode updateConfiguration(const GPWSConfiguration& config) = 0;
    
    /**
     * @brief Run built-in tests for mode processor
     * 
     * @return GPWSStatusCode indicating test results
     */
    virtual GPWSStatusCode runBuiltInTests() = 0;
    
    /**
     * @brief Get mode-specific performance metrics
     * 
     * @return Performance metrics string
     */
    virtual std::string getPerformanceMetrics() const = 0;
};

/**
 * @brief Mode 1 Processor - Excessive Descent Rate
 * 
 * Monitors aircraft descent rate and generates alerts when
 * descent rate exceeds safe limits at various altitudes.
 */
class Mode1Processor : public GPWSModeProcessor {
public:
    Mode1Processor() = default;
    virtual ~Mode1Processor() = default;
    
    GPWSStatusCode initialize(
        const GPWSConfiguration& config,
        std::shared_ptr<NavigationDatabaseManager> nav_database
    ) override;
    
    GPWSStatusCode processState(
        const AircraftState& state,
        std::vector<GPWSAlert>& alerts
    ) override;
    
    GPWSMode getMode() const override { return GPWSMode::MODE_1; }
    bool isEnabled() const override { return enabled_; }
    void setEnabled(bool enabled) override { enabled_ = enabled; }
    
    GPWSStatusCode updateConfiguration(const GPWSConfiguration& config) override;
    GPWSStatusCode runBuiltInTests() override;
    std::string getPerformanceMetrics() const override;
    
private:
    bool enabled_ = true;
    Feet threshold_high_ = 2450;
    Feet threshold_low_ = 1000;
    std::chrono::steady_clock::time_point last_alert_time_;
    
    /**
     * @brief Calculate maximum safe descent rate for altitude
     * 
     * @param radio_altitude Current radio altitude
     * @return Maximum safe descent rate in ft/min
     */
    double calculateMaxDescentRate(Feet radio_altitude) const;
    
    /**
     * @brief Check if alert conditions are met
     * 
     * @param state Current aircraft state
     * @return true if alert should be generated
     */
    bool checkAlertConditions(const AircraftState& state) const;
};

/**
 * @brief Mode 2 Processor - Excessive Terrain Closure Rate
 * 
 * Monitors terrain closure rate and generates alerts when
 * aircraft is approaching terrain too rapidly.
 */
class Mode2Processor : public GPWSModeProcessor {
public:
    Mode2Processor() = default;
    virtual ~Mode2Processor() = default;
    
    GPWSStatusCode initialize(
        const GPWSConfiguration& config,
        std::shared_ptr<NavigationDatabaseManager> nav_database
    ) override;
    
    GPWSStatusCode processState(
        const AircraftState& state,
        std::vector<GPWSAlert>& alerts
    ) override;
    
    GPWSMode getMode() const override { return GPWSMode::MODE_2; }
    bool isEnabled() const override { return enabled_; }
    void setEnabled(bool enabled) override { enabled_ = enabled; }
    
    GPWSStatusCode updateConfiguration(const GPWSConfiguration& config) override;
    GPWSStatusCode runBuiltInTests() override;
    std::string getPerformanceMetrics() const override;
    
private:
    bool enabled_ = true;
    Feet threshold_ = 1750;
    std::shared_ptr<NavigationDatabaseManager> nav_database_;
    std::chrono::steady_clock::time_point last_alert_time_;
    
    /**
     * @brief Calculate terrain closure rate
     * 
     * @param state Current aircraft state
     * @return Terrain closure rate in ft/min
     */
    double calculateTerrainClosureRate(const AircraftState& state) const;
    
    /**
     * @brief Check if alert conditions are met
     * 
     * @param state Current aircraft state
     * @return true if alert should be generated
     */
    bool checkAlertConditions(const AircraftState& state) const;
};

/**
 * @brief Mode 3 Processor - Altitude Loss After Takeoff
 * 
 * Monitors for altitude loss after takeoff when aircraft
 * should be climbing.
 */
class Mode3Processor : public GPWSModeProcessor {
public:
    Mode3Processor() = default;
    virtual ~Mode3Processor() = default;
    
    GPWSStatusCode initialize(
        const GPWSConfiguration& config,
        std::shared_ptr<NavigationDatabaseManager> nav_database
    ) override;
    
    GPWSStatusCode processState(
        const AircraftState& state,
        std::vector<GPWSAlert>& alerts
    ) override;
    
    GPWSMode getMode() const override { return GPWSMode::MODE_3; }
    bool isEnabled() const override { return enabled_; }
    void setEnabled(bool enabled) override { enabled_ = enabled; }
    
    GPWSStatusCode updateConfiguration(const GPWSConfiguration& config) override;
    GPWSStatusCode runBuiltInTests() override;
    std::string getPerformanceMetrics() const override;
    
private:
    bool enabled_ = true;
    Feet threshold_ = 200;
    bool takeoff_detected_ = false;
    Feet maximum_altitude_achieved_ = 0;
    std::chrono::steady_clock::time_point takeoff_time_;
    std::chrono::steady_clock::time_point last_alert_time_;
    
    /**
     * @brief Detect takeoff condition
     * 
     * @param state Current aircraft state
     * @return true if takeoff is detected
     */
    bool detectTakeoff(const AircraftState& state);
    
    /**
     * @brief Check if alert conditions are met
     * 
     * @param state Current aircraft state
     * @return true if alert should be generated
     */
    bool checkAlertConditions(const AircraftState& state) const;
};

/**
 * @brief Mode 4 Processor - Unsafe Terrain Clearance
 * 
 * Monitors terrain clearance during flight and generates
 * alerts when terrain clearance is insufficient.
 */
class Mode4Processor : public GPWSModeProcessor {
public:
    Mode4Processor() = default;
    virtual ~Mode4Processor() = default;
    
    GPWSStatusCode initialize(
        const GPWSConfiguration& config,
        std::shared_ptr<NavigationDatabaseManager> nav_database
    ) override;
    
    GPWSStatusCode processState(
        const AircraftState& state,
        std::vector<GPWSAlert>& alerts
    ) override;
    
    GPWSMode getMode() const override { return GPWSMode::MODE_4; }
    bool isEnabled() const override { return enabled_; }
    void setEnabled(bool enabled) override { enabled_ = enabled; }
    
    GPWSStatusCode updateConfiguration(const GPWSConfiguration& config) override;
    GPWSStatusCode runBuiltInTests() override;
    std::string getPerformanceMetrics() const override;
    
private:
    bool enabled_ = true;
    Feet threshold_ = 500;
    std::shared_ptr<NavigationDatabaseManager> nav_database_;
    std::chrono::steady_clock::time_point last_alert_time_;
    
    /**
     * @brief Check terrain clearance ahead of aircraft
     * 
     * @param state Current aircraft state
     * @return Minimum terrain clearance in feet
     */
    Feet checkTerrainClearance(const AircraftState& state) const;
    
    /**
     * @brief Check if alert conditions are met
     * 
     * @param state Current aircraft state
     * @return true if alert should be generated
     */
    bool checkAlertConditions(const AircraftState& state) const;
};

/**
 * @brief Mode 5 Processor - Excessive Descent Below Glideslope
 * 
 * Monitors aircraft position relative to glideslope during
 * approach and generates alerts for excessive deviations.
 */
class Mode5Processor : public GPWSModeProcessor {
public:
    Mode5Processor() = default;
    virtual ~Mode5Processor() = default;
    
    GPWSStatusCode initialize(
        const GPWSConfiguration& config,
        std::shared_ptr<NavigationDatabaseManager> nav_database
    ) override;
    
    GPWSStatusCode processState(
        const AircraftState& state,
        std::vector<GPWSAlert>& alerts
    ) override;
    
    GPWSMode getMode() const override { return GPWSMode::MODE_5; }
    bool isEnabled() const override { return enabled_; }
    void setEnabled(bool enabled) override { enabled_ = enabled; }
    
    GPWSStatusCode updateConfiguration(const GPWSConfiguration& config) override;
    GPWSStatusCode runBuiltInTests() override;
    std::string getPerformanceMetrics() const override;
    
private:
    bool enabled_ = true;
    Degrees glideslope_threshold_ = 2.0;
    std::chrono::steady_clock::time_point last_alert_time_;
    
    /**
     * @brief Check if alert conditions are met
     * 
     * @param state Current aircraft state
     * @return true if alert should be generated
     */
    bool checkAlertConditions(const AircraftState& state) const;
};

/**
 * @brief Mode 6 Processor - Callouts and Advisory Messages
 * 
 * Provides altitude callouts and advisory messages during
 * approach and landing phases.
 */
class Mode6Processor : public GPWSModeProcessor {
public:
    Mode6Processor() = default;
    virtual ~Mode6Processor() = default;
    
    GPWSStatusCode initialize(
        const GPWSConfiguration& config,
        std::shared_ptr<NavigationDatabaseManager> nav_database
    ) override;
    
    GPWSStatusCode processState(
        const AircraftState& state,
        std::vector<GPWSAlert>& alerts
    ) override;
    
    GPWSMode getMode() const override { return GPWSMode::MODE_6; }
    bool isEnabled() const override { return enabled_; }
    void setEnabled(bool enabled) override { enabled_ = enabled; }
    
    GPWSStatusCode updateConfiguration(const GPWSConfiguration& config) override;
    GPWSStatusCode runBuiltInTests() override;
    std::string getPerformanceMetrics() const override;
    
private:
    bool enabled_ = true;
    std::vector<Feet> callout_altitudes_;
    std::vector<bool> callout_announced_;
    std::chrono::steady_clock::time_point last_callout_time_;
    
    /**
     * @brief Check for altitude callouts
     * 
     * @param state Current aircraft state
     * @param alerts Vector to receive callout alerts
     */
    void checkAltitudeCallouts(const AircraftState& state, std::vector<GPWSAlert>& alerts);
    
    /**
     * @brief Reset callout status for new approach
     */
    void resetCalloutStatus();
};

/**
 * @brief GPWS Mode Manager
 * 
 * Manages all GPWS mode processors and coordinates their operation.
 */
class GPWSModeManager {
public:
    GPWSModeManager() = default;
    virtual ~GPWSModeManager() = default;
    
    /**
     * @brief Initialize mode manager with all processors
     * 
     * @param config GPWS configuration
     * @param nav_database Navigation database
     * @return GPWSStatusCode indicating initialization status
     */
    GPWSStatusCode initialize(
        const GPWSConfiguration& config,
        std::shared_ptr<NavigationDatabaseManager> nav_database
    );
    
    /**
     * @brief Process aircraft state through all enabled modes
     * 
     * @param state Current aircraft state
     * @param alerts Vector to receive all generated alerts
     * @return GPWSStatusCode indicating processing status
     */
    GPWSStatusCode processAllModes(
        const AircraftState& state,
        std::vector<GPWSAlert>& alerts
    );
    
    /**
     * @brief Update configuration for all modes
     * 
     * @param config New configuration parameters
     * @return GPWSStatusCode indicating configuration update status
     */
    GPWSStatusCode updateConfiguration(const GPWSConfiguration& config);
    
    /**
     * @brief Run built-in tests for all modes
     * 
     * @return GPWSStatusCode indicating test results
     */
    GPWSStatusCode runBuiltInTests();
    
    /**
     * @brief Get performance metrics for all modes
     * 
     * @return Comprehensive performance metrics string
     */
    std::string getPerformanceMetrics() const;
    
    /**
     * @brief Get specific mode processor
     * 
     * @param mode GPWS mode identifier
     * @return Shared pointer to mode processor
     */
    std::shared_ptr<GPWSModeProcessor> getModeProcessor(GPWSMode mode);
    
private:
    std::vector<std::shared_ptr<GPWSModeProcessor>> mode_processors_;
    std::chrono::steady_clock::time_point last_processing_time_;
    
    /**
     * @brief Create all mode processors
     */
    void createModeProcessors();
    
    /**
     * @brief Sort alerts by severity and time
     * 
     * @param alerts Vector of alerts to sort
     */
    void sortAlerts(std::vector<GPWSAlert>& alerts) const;
};

} // namespace gpws
} // namespace autopilot