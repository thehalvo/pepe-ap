#ifndef LOADABLE_SOFTWARE_PARTS_MANAGER_H
#define LOADABLE_SOFTWARE_PARTS_MANAGER_H

#include <string>
#include <vector>
#include <memory>
#include <functional>
#include <map>
#include <chrono>
#include <array>
#include <mutex>

namespace autopilot {

enum class LSPType {
    EXECUTABLE_LOAD,          // Main flight control software
    CONFIGURATION_DATA,       // Configuration parameters
    DATABASE_UPDATE,          // Navigation/terrain databases
    CONTROL_LAW_PARAMETERS,   // Flight control law coefficients
    ENVELOPE_PROTECTION_DATA, // FEP/stall protection parameters
    DIAGNOSTIC_SOFTWARE,      // Maintenance/test software
    DISPLAY_GRAPHICS,         // UI/display definitions
    CERTIFICATION_DATA        // DO-178C compliance data
};

enum class LSPLoadStatus {
    NOT_STARTED,
    VALIDATING,
    LOADING,
    VERIFYING,
    ACTIVATING,
    COMPLETED,
    FAILED,
    ROLLED_BACK
};

enum class LSPErrorCode {
    NONE = 0,
    INVALID_SIGNATURE,
    VERSION_MISMATCH,
    HARDWARE_INCOMPATIBLE,
    MEMORY_INSUFFICIENT,
    CHECKSUM_FAILURE,
    DEPENDENCY_MISSING,
    AUTHORIZATION_FAILED,
    CORRUPTED_DATA,
    TIMEOUT,
    ROLLBACK_REQUIRED
};

struct LSPHeader {
    uint32_t magic_number{0x4C535031};  // 'LSP1'
    uint32_t header_version{1};
    uint32_t header_size;
    uint32_t total_size;
    
    char part_number[32];
    char software_version[16];
    char target_hardware[32];
    char certification_level[8];  // "DAL-A", "DAL-B", etc.
    
    LSPType type;
    uint32_t load_sequence_number;
    uint64_t build_timestamp;
    uint64_t expiration_timestamp;
    
    uint32_t data_offset;
    uint32_t data_size;
    uint32_t signature_offset;
    uint32_t signature_size;
    
    uint32_t crc32_header;
    uint32_t crc32_data;
    
    std::array<uint8_t, 64> sha256_hash;
};

struct LSPMetadata {
    std::string description;
    std::string manufacturer;
    std::string approval_authority;
    std::string approval_number;
    std::vector<std::string> dependencies;
    std::map<std::string, std::string> compatibility_matrix;
    std::map<std::string, std::string> certification_artifacts;
};

struct LSPLoadResult {
    LSPLoadStatus status{LSPLoadStatus::NOT_STARTED};
    LSPErrorCode error_code{LSPErrorCode::NONE};
    std::string error_message;
    std::chrono::system_clock::time_point start_time;
    std::chrono::system_clock::time_point end_time;
    uint32_t bytes_loaded{0};
    uint32_t verification_attempts{0};
};

struct LSPSystemStatus {
    std::string current_software_version;
    std::string previous_software_version;
    std::chrono::system_clock::time_point last_update_time;
    uint32_t total_updates_performed{0};
    uint32_t failed_update_attempts{0};
    bool update_in_progress{false};
    std::vector<std::string> loaded_parts;
};

class LSPValidator {
public:
    virtual ~LSPValidator() = default;
    
    virtual bool validateSignature(const uint8_t* data, size_t data_size,
                                  const uint8_t* signature, size_t sig_size) = 0;
    virtual bool validateCertificate(const std::string& cert_data) = 0;
    virtual bool validateHardwareCompatibility(const std::string& target_hw) = 0;
    virtual bool validateVersionCompatibility(const std::string& version,
                                            const std::vector<std::string>& deps) = 0;
};

class LoadableSoftwarePartsManager {
public:
    using ProgressCallback = std::function<void(uint32_t bytes_loaded, uint32_t total_bytes)>;
    using StatusCallback = std::function<void(LSPLoadStatus status, const std::string& message)>;
    
    LoadableSoftwarePartsManager();
    ~LoadableSoftwarePartsManager();
    
    // Core loading functionality
    LSPLoadResult loadSoftwarePart(const std::string& lsp_file_path);
    LSPLoadResult loadSoftwarePartFromMemory(const uint8_t* data, size_t size);
    
    // Validation and verification
    bool validateLSPFile(const std::string& lsp_file_path);
    bool verifyLoadedSoftware();
    LSPErrorCode performIntegrityCheck();
    
    // Version and compatibility management
    bool checkCompatibility(const LSPHeader& header);
    std::vector<std::string> getLoadedPartNumbers() const;
    std::string getCurrentSoftwareVersion() const;
    bool isUpdateAvailable(const std::string& part_number) const;
    
    // Safe loading procedures
    bool prepareForUpdate();
    bool activateLoadedSoftware();
    bool rollbackToPreviousVersion();
    bool commitUpdate();
    
    // Status and monitoring
    LSPSystemStatus getSystemStatus() const;
    LSPLoadResult getLastLoadResult() const;
    std::vector<LSPLoadResult> getLoadHistory() const;
    
    // Callbacks
    void setProgressCallback(ProgressCallback callback);
    void setStatusCallback(StatusCallback callback);
    
    // Integration with other systems
    void registerWithMaintenanceComputer();
    void logToFlightDataRecorder(const LSPLoadResult& result);
    
    // Certification support
    bool generateLoadReport(const std::string& output_path);
    bool exportCertificationEvidence(const std::string& output_dir);
    
    // Configuration
    void setValidator(std::shared_ptr<LSPValidator> validator);
    void setMaxLoadAttempts(uint32_t attempts);
    void setLoadTimeout(std::chrono::seconds timeout);
    
private:
    class Impl;
    std::unique_ptr<Impl> pImpl;
    
    // Internal methods
    bool parseHeader(const uint8_t* data, LSPHeader& header);
    bool validateHeader(const LSPHeader& header);
    bool extractMetadata(const uint8_t* data, size_t size, LSPMetadata& metadata);
    bool performPreLoadChecks();
    bool performPostLoadVerification();
    void updateSystemStatus(const LSPLoadResult& result);
    bool createBackup();
    bool restoreFromBackup();
    void cleanupTemporaryFiles();
};

// ARINC 665 compliant loader interface
class ARINC665LoaderInterface {
public:
    virtual ~ARINC665LoaderInterface() = default;
    
    // Standard ARINC 665 operations
    virtual bool find(const std::string& target_id) = 0;
    virtual bool load(const std::string& load_file) = 0;
    virtual bool verify() = 0;
    virtual bool commit() = 0;
    virtual bool abort() = 0;
    virtual std::string getStatus() = 0;
    
    // Extended operations for DO-178C compliance
    virtual bool validateCertification() = 0;
    virtual bool generateComplianceReport() = 0;
};

// Factory for creating LSP managers with specific configurations
class LSPManagerFactory {
public:
    static std::unique_ptr<LoadableSoftwarePartsManager> 
        createForDAL_A(const std::string& config_file);
    
    static std::unique_ptr<LoadableSoftwarePartsManager> 
        createForDAL_B(const std::string& config_file);
    
    static std::unique_ptr<LoadableSoftwarePartsManager> 
        createForMaintenanceMode();
};

}  // namespace autopilot

#endif  // LOADABLE_SOFTWARE_PARTS_MANAGER_H