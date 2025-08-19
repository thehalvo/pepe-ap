#ifndef LSP_CRYPTO_VALIDATOR_H
#define LSP_CRYPTO_VALIDATOR_H

#include "loadable_software_parts_manager.h"
#include <memory>
#include <string>
#include <vector>
#include <map>

namespace autopilot {

enum class CryptoAlgorithm {
    RSA_2048_SHA256,
    RSA_4096_SHA256,
    ECDSA_P256_SHA256,
    ECDSA_P384_SHA384,
    ED25519
};

enum class CertificateType {
    MANUFACTURER,
    OPERATOR,
    REGULATORY_AUTHORITY,
    CERTIFICATION_LAB
};

struct CertificateInfo {
    std::string subject;
    std::string issuer;
    std::string serial_number;
    std::chrono::system_clock::time_point not_before;
    std::chrono::system_clock::time_point not_after;
    CertificateType type;
    std::string public_key_hash;
    std::vector<std::string> key_usage;
    bool is_ca{false};
};

struct TrustStore {
    std::map<std::string, CertificateInfo> trusted_roots;
    std::map<std::string, CertificateInfo> intermediate_certs;
    std::map<std::string, std::chrono::system_clock::time_point> revoked_certs;
};

class LSPCryptoValidator : public LSPValidator {
public:
    LSPCryptoValidator();
    ~LSPCryptoValidator();
    
    // LSPValidator interface
    bool validateSignature(const uint8_t* data, size_t data_size,
                          const uint8_t* signature, size_t sig_size) override;
    bool validateCertificate(const std::string& cert_data) override;
    bool validateHardwareCompatibility(const std::string& target_hw) override;
    bool validateVersionCompatibility(const std::string& version,
                                    const std::vector<std::string>& deps) override;
    
    // Extended cryptographic functions
    bool loadTrustStore(const std::string& trust_store_path);
    bool addTrustedCertificate(const std::string& cert_pem, CertificateType type);
    bool revokeCertificate(const std::string& serial_number);
    
    // Key management
    bool loadPublicKey(const std::string& key_path);
    bool loadPublicKeyFromCertificate(const std::string& cert_path);
    
    // Algorithm configuration
    void setCryptoAlgorithm(CryptoAlgorithm algo);
    CryptoAlgorithm getCryptoAlgorithm() const;
    
    // Certificate chain validation
    bool validateCertificateChain(const std::vector<std::string>& chain);
    bool checkCertificateRevocation(const std::string& serial_number);
    
    // Hardware security module integration
    bool useHardwareSecurityModule(const std::string& hsm_config);
    bool isHSMAvailable() const;
    
    // Compliance verification
    bool verifyDO178CCompliance(const std::string& cert_data);
    bool verifyARINC665Compliance(const std::string& signature_data);
    
    // Audit and logging
    void enableAuditLogging(bool enable);
    std::vector<std::string> getAuditLog() const;
    
private:
    class Impl;
    std::unique_ptr<Impl> pImpl;
};

// Hardware Security Module interface for DO-178C DAL A/B
class HardwareSecurityModule {
public:
    virtual ~HardwareSecurityModule() = default;
    
    virtual bool initialize(const std::string& config) = 0;
    virtual bool verifySignature(const uint8_t* data, size_t data_size,
                                const uint8_t* signature, size_t sig_size,
                                const std::string& key_id) = 0;
    virtual bool generateRandom(uint8_t* buffer, size_t size) = 0;
    virtual std::string getHSMStatus() = 0;
    virtual bool performSelfTest() = 0;
};

// Factory for creating validators with specific security profiles
class LSPCryptoValidatorFactory {
public:
    // DO-178C DAL A profile with maximum security
    static std::unique_ptr<LSPCryptoValidator> createDAL_A_Validator();
    
    // DO-178C DAL B profile with high security
    static std::unique_ptr<LSPCryptoValidator> createDAL_B_Validator();
    
    // Maintenance mode validator with relaxed security for ground operations
    static std::unique_ptr<LSPCryptoValidator> createMaintenanceValidator();
    
    // Test mode validator for development and testing
    static std::unique_ptr<LSPCryptoValidator> createTestValidator();
};

// Certificate management utilities
class CertificateManager {
public:
    static bool parseCertificate(const std::string& cert_pem, CertificateInfo& info);
    static bool verifyCertificateSignature(const std::string& cert_pem, 
                                         const std::string& issuer_cert_pem);
    static std::string extractPublicKey(const std::string& cert_pem);
    static bool checkCertificateExpiry(const CertificateInfo& info);
    static bool validateKeyUsage(const CertificateInfo& info, 
                               const std::vector<std::string>& required_usage);
};

}  // namespace autopilot

#endif  // LSP_CRYPTO_VALIDATOR_H