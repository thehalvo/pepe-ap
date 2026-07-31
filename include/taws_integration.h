/*
 * Terrain Awareness and Warning System (TAWS) Integration
 * 
 * This file defines the interface for future TAWS integration with the
 * Ground Proximity Warning System. Currently provides placeholder
 * implementation for future expansion.
 * 
 * DO-178C DAL A compliance required for advanced terrain awareness functions.
 * 
 * @file taws_integration.h
 * @author Claude Code
 * @date 2025-07-08
 * @version 1.0
 */

#pragma once

#include <memory>
#include <vector>
#include <string>
#include <chrono>

#include "gpws_system.h"
#include "navigation_database.h"

namespace autopilot {
namespace gpws {

using NauticalMiles = double;

/**
 * @brief TAWS alert types
 * 
 * Advanced terrain awareness alert types for enhanced
 * ground proximity warning capabilities.
 */
enum class TAWSAlertType : uint8_t {
    TERRAIN_AHEAD = 1,
    TERRAIN_PULL_UP = 2,
    TERRAIN_OBSTACLE = 3,
    TERRAIN_CAUTION = 4,
    TERRAIN_WARNING = 5,
    WINDSHEAR_AHEAD = 6,
    TOO_LOW_TERRAIN = 7,
    PREMATURE_DESCENT = 8
};

/**
 * @brief TAWS terrain database entry
 * 
 * Enhanced terrain database entry with additional
 * attributes for advanced terrain awareness.
 */
struct TAWSTerrainEntry {
    Position position;
    Feet elevation;
    Feet obstacle_height;
    std::string terrain_type;
    bool is_obstacle;
    bool is_runway;
    bool is_airport;
    float threat_level;  // 0.0 to 1.0
    
    TAWSTerrainEntry() : elevation(0), obstacle_height(0),
                         is_obstacle(false), is_runway(false),
                         is_airport(false), threat_level(0.0) {}
};

/**
 * @brief TAWS alert structure
 * 
 * Enhanced alert structure for advanced terrain
 * awareness and warning capabilities.
 */
struct TAWSAlert {
    TAWSAlertType type;
    AlertSeverity severity;
    Position threat_position;
    Feet threat_elevation;
    Feet minimum_safe_altitude;
    std::string message;
    std::string aural_message;
    std::chrono::milliseconds time_to_impact;
    bool requires_immediate_action;
    std::vector<std::string> recommended_actions;
    
    TAWSAlert() : type(TAWSAlertType::TERRAIN_AHEAD),
                  severity(AlertSeverity::NONE),
                  threat_elevation(0),
                  minimum_safe_altitude(0),
                  time_to_impact(std::chrono::milliseconds::zero()),
                  requires_immediate_action(false) {}
};

/**
 * @brief TAWS System Interface
 * 
 * Interface for Terrain Awareness and Warning System
 * providing advanced terrain threat detection and
 * collision avoidance capabilities.
 * 
 * Note: This is a placeholder interface for future TAWS
 * implementation. Current implementation provides basic
 * structure and integration points.
 */
class TAWSSystem {
public:
    virtual ~TAWSSystem() = default;
    
    /**
     * @brief Initialize TAWS system
     * 
     * @param nav_database Navigation database for terrain data
     * @param gpws_system GPWS system for integration
     * @return GPWSStatusCode indicating initialization status
     */
    virtual GPWSStatusCode initialize(
        std::shared_ptr<NavigationDatabaseManager> nav_database,
        std::shared_ptr<GPWSSystem> gpws_system
    ) = 0;
    
    /**
     * @brief Update TAWS system with current flight state
     * 
     * @param state Current aircraft state
     * @return GPWSStatusCode indicating processing status
     */
    virtual GPWSStatusCode update(const AircraftState& state) = 0;
    
    /**
     * @brief Get active TAWS alerts
     * 
     * @param alerts Vector to receive active alerts
     * @return GPWSStatusCode indicating retrieval status
     */
    virtual GPWSStatusCode getActiveAlerts(std::vector<TAWSAlert>& alerts) const = 0;
    
    /**
     * @brief Enable or disable TAWS system
     * 
     * @param enabled true to enable, false to disable
     * @return GPWSStatusCode indicating status change result
     */
    virtual GPWSStatusCode setEnabled(bool enabled) = 0;
    
    /**
     * @brief Check if TAWS system is operational
     * 
     * @return true if system is operational
     */
    virtual bool isOperational() const = 0;
    
    /**
     * @brief Get terrain database coverage information
     * 
     * @param position Position to check
     * @param coverage_radius Radius to check coverage
     * @return true if terrain data is available
     */
    virtual bool hasTerrainCoverage(
        const Position& position,
        NauticalMiles coverage_radius
    ) const = 0;
    
    /**
     * @brief Get terrain profile ahead of aircraft
     * 
     * @param current_position Current aircraft position
     * @param track_angle Aircraft track angle
     * @param distance_ahead Distance to look ahead
     * @param terrain_profile Vector to receive terrain profile
     * @return GPWSStatusCode indicating retrieval status
     */
    virtual GPWSStatusCode getTerrainProfile(
        const Position& current_position,
        Degrees track_angle,
        NauticalMiles distance_ahead,
        std::vector<TAWSTerrainEntry>& terrain_profile
    ) const = 0;
    
    /**
     * @brief Calculate minimum safe altitude for position
     * 
     * @param position Position to calculate MSA
     * @param radius Radius around position
     * @return Minimum safe altitude in feet
     */
    virtual Feet calculateMinimumSafeAltitude(
        const Position& position,
        NauticalMiles radius
    ) const = 0;
    
    /**
     * @brief Run TAWS built-in tests
     * 
     * @return GPWSStatusCode indicating test results
     */
    virtual GPWSStatusCode runBuiltInTests() = 0;
    
    /**
     * @brief Get TAWS performance metrics
     * 
     * @return Performance metrics string
     */
    virtual std::string getPerformanceMetrics() const = 0;
};

/**
 * @brief TAWS System Placeholder Implementation
 * 
 * Placeholder implementation for future TAWS integration.
 * Currently provides basic structure and integration points
 * but no active terrain awareness functionality.
 */
class TAWSSystemPlaceholder : public TAWSSystem {
public:
    TAWSSystemPlaceholder() = default;
    virtual ~TAWSSystemPlaceholder() = default;
    
    GPWSStatusCode initialize(
        std::shared_ptr<NavigationDatabaseManager> nav_database,
        std::shared_ptr<GPWSSystem> gpws_system
    ) override;
    
    GPWSStatusCode update(const AircraftState& state) override;
    
    GPWSStatusCode getActiveAlerts(std::vector<TAWSAlert>& alerts) const override;
    
    GPWSStatusCode setEnabled(bool enabled) override;
    
    bool isOperational() const override;
    
    bool hasTerrainCoverage(
        const Position& position,
        NauticalMiles coverage_radius
    ) const override;
    
    GPWSStatusCode getTerrainProfile(
        const Position& current_position,
        Degrees track_angle,
        NauticalMiles distance_ahead,
        std::vector<TAWSTerrainEntry>& terrain_profile
    ) const override;
    
    Feet calculateMinimumSafeAltitude(
        const Position& position,
        NauticalMiles radius
    ) const override;
    
    GPWSStatusCode runBuiltInTests() override;
    
    std::string getPerformanceMetrics() const override;
    
private:
    bool initialized_ = false;
    bool enabled_ = false;
    std::shared_ptr<NavigationDatabaseManager> nav_database_;
    std::shared_ptr<GPWSSystem> gpws_system_;
    std::vector<TAWSAlert> active_alerts_;
    uint64_t update_count_ = 0;
    std::chrono::steady_clock::time_point initialization_time_;
};

/**
 * @brief TAWS Integration Manager
 * 
 * Manages integration between GPWS and TAWS systems,
 * coordinating alerts and avoiding conflicts.
 */
class TAWSIntegrationManager {
public:
    TAWSIntegrationManager() = default;
    virtual ~TAWSIntegrationManager() = default;
    
    /**
     * @brief Initialize integration manager
     * 
     * @param gpws_system GPWS system instance
     * @param taws_system TAWS system instance
     * @return GPWSStatusCode indicating initialization status
     */
    GPWSStatusCode initialize(
        std::shared_ptr<GPWSSystem> gpws_system,
        std::shared_ptr<TAWSSystem> taws_system
    );
    
    /**
     * @brief Update both systems with aircraft state
     * 
     * @param state Current aircraft state
     * @return GPWSStatusCode indicating processing status
     */
    GPWSStatusCode update(const AircraftState& state);
    
    /**
     * @brief Get consolidated alerts from both systems
     * 
     * @param gpws_alerts Vector to receive GPWS alerts
     * @param taws_alerts Vector to receive TAWS alerts
     * @return GPWSStatusCode indicating retrieval status
     */
    GPWSStatusCode getConsolidatedAlerts(
        std::vector<GPWSAlert>& gpws_alerts,
        std::vector<TAWSAlert>& taws_alerts
    ) const;
    
    /**
     * @brief Enable or disable TAWS integration
     * 
     * @param enabled true to enable, false to disable
     * @return GPWSStatusCode indicating status change result
     */
    GPWSStatusCode setTAWSEnabled(bool enabled);
    
    /**
     * @brief Check if TAWS integration is active
     * 
     * @return true if TAWS integration is active
     */
    bool isTAWSEnabled() const;
    
    /**
     * @brief Get integration status
     * 
     * @return Integration status string
     */
    std::string getIntegrationStatus() const;
    
private:
    bool initialized_ = false;
    bool taws_enabled_ = false;
    std::shared_ptr<GPWSSystem> gpws_system_;
    std::shared_ptr<TAWSSystem> taws_system_;
    
    /**
     * @brief Resolve conflicts between GPWS and TAWS alerts
     * 
     * @param gpws_alerts GPWS alerts
     * @param taws_alerts TAWS alerts
     */
    void resolveAlertConflicts(
        std::vector<GPWSAlert>& gpws_alerts,
        std::vector<TAWSAlert>& taws_alerts
    ) const;
};

/**
 * @brief TAWS Factory
 * 
 * Factory for creating TAWS system instances.
 */
class TAWSFactory {
public:
    /**
     * @brief Create TAWS system placeholder
     * 
     * Creates a placeholder TAWS system for future integration.
     * 
     * @return Unique pointer to TAWS system
     */
    static std::unique_ptr<TAWSSystem> createPlaceholder();
    
    /**
     * @brief Create TAWS integration manager
     * 
     * Creates integration manager for GPWS/TAWS coordination.
     * 
     * @param gpws_system GPWS system instance
     * @param taws_system TAWS system instance
     * @return Unique pointer to integration manager
     */
    static std::unique_ptr<TAWSIntegrationManager> createIntegrationManager(
        std::shared_ptr<GPWSSystem> gpws_system,
        std::shared_ptr<TAWSSystem> taws_system
    );
};

} // namespace gpws
} // namespace autopilot