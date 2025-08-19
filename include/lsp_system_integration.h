#ifndef LSP_SYSTEM_INTEGRATION_H
#define LSP_SYSTEM_INTEGRATION_H

#include "loadable_software_parts_manager.h"
#include "lsp_safe_loader.h"
#include "lsp_status_monitor.h"
#include "lsp_version_manager.h"
#include "maintenance_computer_interface.h"
#include "flight_data_recorder_interface.h"
#include "maintenance_data_download_manager.h"
#include <memory>
#include <functional>

namespace autopilot {

// Integrated LSP system that coordinates all components
class IntegratedLSPSystem {
public:
    IntegratedLSPSystem();
    ~IntegratedLSPSystem();
    
    // System initialization
    bool initialize(const std::string& config_file = "");
    bool isInitialized() const;
    
    // Component access
    LoadableSoftwarePartsManager& getLSPManager();
    SafeLoadController& getSafeLoader();
    LSPStatusMonitor& getStatusMonitor();
    LSPVersionManager& getVersionManager();
    
    // High-level operations
    std::future<LSPLoadResult> performSoftwareUpdate(const std::string& lsp_file);
    bool performSystemCheck();
    bool performEmergencyRollback();
    
    // System configuration
    void setDALLevel(const std::string& dal_level);
    void enableMaintenanceMode(bool enable);
    bool isInMaintenanceMode() const;
    
    // Integration points
    void registerAllSystemsWithFDR();
    void registerAllSystemsWithCMC();
    void setupMaintenanceDataExport();
    
    // Event handling
    using SystemEventCallback = std::function<void(const std::string& event, 
                                                   const std::map<std::string, std::string>& data)>;
    void setSystemEventCallback(SystemEventCallback callback);
    
    // Reporting
    struct SystemHealthReport {
        LSPHealthStatus lsp_health;
        LoadPhase current_load_phase;
        std::map<std::string, std::string> system_parameters;
        std::vector<std::string> active_warnings;
        std::chrono::system_clock::time_point report_time;
    };
    
    SystemHealthReport generateHealthReport() const;
    bool exportSystemReport(const std::string& output_path);
    
private:
    class Impl;
    std::unique_ptr<Impl> pImpl;
};

// FDR integration for LSP events
class LSPFlightDataRecorderIntegration {
public:
    LSPFlightDataRecorderIntegration();
    ~LSPFlightDataRecorderIntegration();
    
    // Register LSP parameters with FDR
    void registerLSPParameters();
    
    // Record LSP events
    void recordLoadEvent(const LSPLoadResult& result);
    void recordRollbackEvent(bool success);
    void recordVerificationEvent(const std::string& part_number, bool passed);
    void recordHealthStatus(LSPHealthStatus status);
    
    // Continuous monitoring
    void startContinuousRecording();
    void stopContinuousRecording();
    
    // Define custom LSP parameters
    void defineLSPParameter(const std::string& name, 
                           FlightDataRecorderInterface::ParameterType type);
    
private:
    class Impl;
    std::unique_ptr<Impl> pImpl;
};

// CMC integration for LSP maintenance
class LSPMaintenanceComputerIntegration {
public:
    LSPMaintenanceComputerIntegration();
    ~LSPMaintenanceComputerIntegration();
    
    // Register LSP with CMC
    void registerLSPSystem();
    
    // Report LSP faults
    void reportLoadFailure(const std::string& part_number, 
                          LSPErrorCode error_code,
                          const std::string& description);
    
    void reportVerificationFailure(const std::string& part_number,
                                 const std::string& reason);
    
    void reportRollbackEvent(const std::string& part_number,
                           bool success);
    
    // Maintenance operations
    bool requestMaintenanceMode();
    bool exitMaintenanceMode();
    
    // Diagnostic data
    void provideDiagnosticData(const std::function<std::string()>& provider);
    
    // Maintenance recommendations
    void generateMaintenanceRecommendations(std::vector<std::string>& recommendations);
    
private:
    class Impl;
    std::unique_ptr<Impl> pImpl;
};

// Maintenance data export for LSP
class LSPMaintenanceDataExport {
public:
    LSPMaintenanceDataExport();
    ~LSPMaintenanceDataExport();
    
    // Configure export
    void configureExport(MaintenanceDataDownloadManager& download_manager);
    
    // Export LSP data
    bool exportLoadHistory(const std::string& output_path,
                         const std::string& format = "csv");
    
    bool exportVersionHistory(const std::string& output_path,
                            const std::string& format = "json");
    
    bool exportCertificationData(const std::string& output_path);
    
    bool exportDiagnosticPackage(const std::string& output_dir);
    
    // Scheduled exports
    void schedulePeriodicExport(std::chrono::hours interval);
    void cancelScheduledExports();
    
    // Wireless offload integration
    void enableWirelessOffload(bool enable);
    bool offloadMaintenanceData();
    
private:
    class Impl;
    std::unique_ptr<Impl> pImpl;
};

// Coordinated system operations
class LSPSystemCoordinator {
public:
    // Coordinate load operation across all subsystems
    static std::future<LSPLoadResult> coordinatedLoad(
        IntegratedLSPSystem& system,
        const std::string& lsp_file);
    
    // Coordinate rollback across all subsystems
    static bool coordinatedRollback(
        IntegratedLSPSystem& system,
        const std::string& backup_id);
    
    // System-wide health check
    static bool performSystemHealthCheck(
        IntegratedLSPSystem& system,
        std::vector<std::string>& issues);
    
    // Prepare for maintenance
    static bool prepareForMaintenance(IntegratedLSPSystem& system);
    
    // Complete maintenance
    static bool completeMaintenance(IntegratedLSPSystem& system);
};

// Factory for creating integrated systems
class IntegratedSystemFactory {
public:
    static std::unique_ptr<IntegratedLSPSystem> createDAL_A_System();
    static std::unique_ptr<IntegratedLSPSystem> createDAL_B_System();
    static std::unique_ptr<IntegratedLSPSystem> createMaintenanceSystem();
    
    static std::unique_ptr<IntegratedLSPSystem> createCustomSystem(
        const std::string& config_file);
};

}  // namespace autopilot

#endif  // LSP_SYSTEM_INTEGRATION_H