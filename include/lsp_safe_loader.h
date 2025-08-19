#ifndef LSP_SAFE_LOADER_H
#define LSP_SAFE_LOADER_H

#include "loadable_software_parts_manager.h"
#include "lsp_version_manager.h"
#include <memory>
#include <atomic>
#include <thread>
#include <future>

namespace autopilot {

enum class LoadPhase {
    IDLE,
    PRE_LOAD_VALIDATION,
    BACKUP_CREATION,
    MEMORY_ALLOCATION,
    DATA_TRANSFER,
    CHECKSUM_VERIFICATION,
    ACTIVATION_PREPARATION,
    ACTIVATION,
    POST_LOAD_VERIFICATION,
    COMMIT,
    ROLLBACK,
    COMPLETED,
    FAILED
};

enum class LoadSafetyLevel {
    CRITICAL,    // DAL-A: Full redundancy, extensive verification
    HIGH,        // DAL-B: High safety with verification
    MODERATE,    // DAL-C: Standard safety procedures  
    LOW,         // DAL-D: Basic safety checks
    MAINTENANCE  // Ground maintenance mode
};

struct LoadSafetyConfig {
    LoadSafetyLevel safety_level{LoadSafetyLevel::HIGH};
    bool require_dual_verification{true};
    bool require_hardware_isolation{true};
    bool enable_watchdog{true};
    uint32_t watchdog_timeout_ms{30000};
    uint32_t max_retry_attempts{3};
    bool allow_partial_load{false};
    bool require_pilot_confirmation{false};
};

struct LoadProgress {
    LoadPhase current_phase{LoadPhase::IDLE};
    uint32_t bytes_transferred{0};
    uint32_t total_bytes{0};
    uint32_t verification_progress{0};
    std::chrono::steady_clock::time_point phase_start_time;
    std::string current_operation;
    std::vector<std::string> completed_checks;
    std::vector<std::string> pending_checks;
};

struct BackupInfo {
    std::string backup_id;
    std::string backup_path;
    std::chrono::system_clock::time_point created;
    uint64_t size_bytes{0};
    std::map<std::string, std::string> metadata;
    bool is_verified{false};
    bool is_compressed{false};
};

class SafeLoadController {
public:
    using ProgressCallback = std::function<void(const LoadProgress&)>;
    using SafetyCheckCallback = std::function<bool(LoadPhase phase)>;
    
    SafeLoadController();
    ~SafeLoadController();
    
    // Configuration
    void setLoadSafetyConfig(const LoadSafetyConfig& config);
    LoadSafetyConfig getLoadSafetyConfig() const;
    
    // Safe loading procedures
    std::future<LSPLoadResult> beginSafeLoad(const std::string& lsp_file_path);
    std::future<LSPLoadResult> beginSafeLoadFromMemory(const uint8_t* data, size_t size);
    
    // Load control
    bool pauseLoad();
    bool resumeLoad();
    bool abortLoad();
    LoadPhase getCurrentPhase() const;
    LoadProgress getLoadProgress() const;
    
    // Backup management
    BackupInfo createBackup(const std::string& description);
    std::vector<BackupInfo> getAvailableBackups() const;
    bool verifyBackup(const std::string& backup_id);
    bool deleteBackup(const std::string& backup_id);
    
    // Rollback procedures
    bool initiateRollback(const std::string& backup_id);
    bool emergencyRollback();
    std::chrono::milliseconds getEstimatedRollbackTime() const;
    
    // Safety checks
    bool performPreLoadChecks();
    bool performPostLoadVerification();
    bool performIntegrityCheck();
    
    // Memory management
    struct MemoryRequirements {
        uint64_t code_size{0};
        uint64_t data_size{0};
        uint64_t heap_required{0};
        uint64_t stack_required{0};
        uint64_t total_required{0};
    };
    
    MemoryRequirements calculateMemoryRequirements(const LSPHeader& header);
    bool checkMemoryAvailability(const MemoryRequirements& requirements);
    bool allocateLoadMemory(const MemoryRequirements& requirements);
    void releaseLoadMemory();
    
    // Isolation and protection
    bool enterLoadIsolationMode();
    bool exitLoadIsolationMode();
    bool isInIsolationMode() const;
    
    // Callbacks
    void setProgressCallback(ProgressCallback callback);
    void setSafetyCheckCallback(SafetyCheckCallback callback);
    
    // Watchdog management
    void startWatchdog();
    void resetWatchdog();
    void stopWatchdog();
    bool isWatchdogActive() const;
    
private:
    class Impl;
    std::unique_ptr<Impl> pImpl;
};

// Atomic operations for critical sections
class AtomicLoadOperations {
public:
    // Atomic memory copy with verification
    static bool atomicMemoryCopy(void* dest, const void* src, size_t size,
                                uint32_t* checksum = nullptr);
    
    // Atomic configuration update
    static bool atomicConfigUpdate(const std::string& config_path,
                                 const std::string& new_config);
    
    // Atomic state transition
    static bool atomicStateTransition(std::atomic<LoadPhase>& state,
                                    LoadPhase expected, LoadPhase desired);
    
    // Memory barrier operations
    static void memoryBarrier();
    static void instructionBarrier();
};

// Hardware abstraction for platform-specific operations
class PlatformSafetyOperations {
public:
    virtual ~PlatformSafetyOperations() = default;
    
    // Hardware-level isolation
    virtual bool enableHardwareIsolation() = 0;
    virtual bool disableHardwareIsolation() = 0;
    
    // Memory protection
    virtual bool protectMemoryRegion(void* addr, size_t size) = 0;
    virtual bool unprotectMemoryRegion(void* addr, size_t size) = 0;
    
    // Cache management
    virtual void flushInstructionCache() = 0;
    virtual void flushDataCache() = 0;
    
    // Watchdog operations
    virtual bool configureHardwareWatchdog(uint32_t timeout_ms) = 0;
    virtual void kickHardwareWatchdog() = 0;
    
    // Platform verification
    virtual bool verifyPlatformIntegrity() = 0;
};

// Recovery procedures for failed loads
class LoadRecoveryManager {
public:
    enum RecoveryAction {
        RETRY_LOAD,
        ROLLBACK_PREVIOUS,
        ROLLBACK_FACTORY,
        SAFE_MODE_BOOT,
        MAINTENANCE_MODE
    };
    
    struct RecoveryPlan {
        std::vector<RecoveryAction> actions;
        std::map<RecoveryAction, uint32_t> retry_counts;
        std::chrono::seconds timeout_per_action{60};
        bool require_maintenance_approval{false};
    };
    
    RecoveryPlan createRecoveryPlan(LSPErrorCode error_code,
                                   LoadPhase failed_phase);
    
    bool executeRecoveryPlan(const RecoveryPlan& plan);
    
    void recordFailure(const std::string& part_number,
                      LSPErrorCode error_code,
                      LoadPhase phase);
    
    std::vector<std::string> getFailureHistory() const;
    
private:
    std::map<std::string, std::vector<std::pair<LSPErrorCode, LoadPhase>>> failure_history_;
};

// Factory for creating safe loaders with appropriate safety levels
class SafeLoaderFactory {
public:
    static std::unique_ptr<SafeLoadController> createForDAL_A();
    static std::unique_ptr<SafeLoadController> createForDAL_B();
    static std::unique_ptr<SafeLoadController> createForMaintenance();
    
    static std::unique_ptr<SafeLoadController> createWithCustomConfig(
        const LoadSafetyConfig& config,
        std::shared_ptr<PlatformSafetyOperations> platform_ops);
};

}  // namespace autopilot

#endif  // LSP_SAFE_LOADER_H