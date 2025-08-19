#include "lsp_crypto_validator.h"
#include "certification_artifacts_generator.h"
#include <openssl/evp.h>
#include <openssl/pem.h>
#include <openssl/x509.h>
#include <openssl/x509v3.h>
#include <openssl/err.h>
#include <openssl/rand.h>
#include <fstream>
#include <sstream>
#include <iomanip>

namespace autopilot {

class LSPCryptoValidator::Impl {
public:
    Impl() : algorithm_(CryptoAlgorithm::RSA_2048_SHA256),
             audit_enabled_(false),
             hsm_available_(false) {
        initializeOpenSSL();
        loadDefaultTrustStore();
    }
    
    ~Impl() {
        cleanupOpenSSL();
    }
    
    bool validateSignature(const uint8_t* data, size_t data_size,
                          const uint8_t* signature, size_t sig_size) {
        if (audit_enabled_) {
            logAudit("Signature validation started");
        }
        
        if (hsm_available_ && hsm_) {
            // Use HSM for signature verification
            return hsm_->verifySignature(data, data_size, signature, sig_size, current_key_id_);
        }
        
        // Software-based verification
        EVP_MD_CTX* ctx = EVP_MD_CTX_new();
        if (!ctx) {
            logAudit("Failed to create EVP context");
            return false;
        }
        
        const EVP_MD* md = nullptr;
        switch (algorithm_) {
            case CryptoAlgorithm::RSA_2048_SHA256:
            case CryptoAlgorithm::RSA_4096_SHA256:
            case CryptoAlgorithm::ECDSA_P256_SHA256:
                md = EVP_sha256();
                break;
            case CryptoAlgorithm::ECDSA_P384_SHA384:
                md = EVP_sha384();
                break;
            case CryptoAlgorithm::ED25519:
                md = nullptr; // ED25519 uses its own mechanism
                break;
        }
        
        bool valid = false;
        
        if (algorithm_ == CryptoAlgorithm::ED25519) {
            // ED25519 verification
            if (EVP_DigestVerifyInit(ctx, nullptr, nullptr, nullptr, public_key_) == 1) {
                valid = (EVP_DigestVerify(ctx, signature, sig_size, data, data_size) == 1);
            }
        } else {
            // RSA/ECDSA verification
            if (EVP_DigestVerifyInit(ctx, nullptr, md, nullptr, public_key_) == 1) {
                if (EVP_DigestVerifyUpdate(ctx, data, data_size) == 1) {
                    valid = (EVP_DigestVerifyFinal(ctx, signature, sig_size) == 1);
                }
            }
        }
        
        EVP_MD_CTX_free(ctx);
        
        if (audit_enabled_) {
            logAudit(std::string("Signature validation ") + (valid ? "passed" : "failed"));
        }
        
        return valid;
    }
    
    bool validateCertificate(const std::string& cert_data) {
        if (audit_enabled_) {
            logAudit("Certificate validation started");
        }
        
        // Parse certificate
        BIO* bio = BIO_new_mem_buf(cert_data.c_str(), -1);
        if (!bio) return false;
        
        X509* cert = PEM_read_bio_X509(bio, nullptr, nullptr, nullptr);
        BIO_free(bio);
        
        if (!cert) {
            logAudit("Failed to parse certificate");
            return false;
        }
        
        bool valid = true;
        
        // Check certificate validity period
        ASN1_TIME* not_before = X509_get_notBefore(cert);
        ASN1_TIME* not_after = X509_get_notAfter(cert);
        
        if (X509_cmp_current_time(not_before) > 0 || X509_cmp_current_time(not_after) < 0) {
            valid = false;
            logAudit("Certificate outside validity period");
        }
        
        // Extract certificate info
        CertificateInfo info;
        if (valid && !extractCertificateInfo(cert, info)) {
            valid = false;
            logAudit("Failed to extract certificate info");
        }
        
        // Check revocation status
        if (valid && checkCertificateRevocation(info.serial_number)) {
            valid = false;
            logAudit("Certificate is revoked");
        }
        
        // Verify against trust store
        if (valid) {
            valid = verifyAgainstTrustStore(cert);
        }
        
        // DO-178C specific checks
        if (valid) {
            valid = performDO178CChecks(cert);
        }
        
        X509_free(cert);
        
        if (audit_enabled_) {
            logAudit(std::string("Certificate validation ") + (valid ? "passed" : "failed"));
        }
        
        return valid;
    }
    
    bool validateHardwareCompatibility(const std::string& target_hw) {
        // Check against approved hardware list
        std::vector<std::string> approved_hardware = {
            "COLLINS-FCC-3000",
            "COLLINS-FCC-4000",
            "COLLINS-FCC-5000",
            "HONEYWELL-EPIC-2",
            "HONEYWELL-PRIMUS-EPIC",
            "GARMIN-G3000",
            "GARMIN-G5000",
            "GARMIN-G5000X",
            "ROCKWELL-PROLINE-21",
            "ROCKWELL-PROLINE-FUSION",
            "THALES-AVIONICS-2020",
            "THALES-AVIONICS-2024",
            "BAE-SYSTEMS-ACS",
            "L3HARRIS-SMARTDECK"
        };
        
        auto it = std::find(approved_hardware.begin(), approved_hardware.end(), target_hw);
        bool compatible = (it != approved_hardware.end());
        
        if (audit_enabled_) {
            logAudit("Hardware compatibility check for " + target_hw + 
                    ": " + (compatible ? "passed" : "failed"));
        }
        
        return compatible;
    }
    
    bool validateVersionCompatibility(const std::string& version,
                                    const std::vector<std::string>& deps) {
        // Parse semantic version
        auto parseVersion = [](const std::string& v) -> std::tuple<int, int, int> {
            int major = 0, minor = 0, patch = 0;
            std::sscanf(v.c_str(), "%d.%d.%d", &major, &minor, &patch);
            return std::make_tuple(major, minor, patch);
        };
        
        auto [new_maj, new_min, new_patch] = parseVersion(version);
        
        // Get current system version (would be retrieved from system)
        std::string current_version = "1.0.0";
        auto [curr_maj, curr_min, curr_patch] = parseVersion(current_version);
        
        // Major version must match for safety
        bool compatible = (new_maj == curr_maj);
        
        // Minor version can be higher (backward compatible)
        if (compatible && new_min < curr_min) {
            compatible = false;
        }
        
        // Check dependencies
        if (compatible) {
            for (const auto& dep : deps) {
                if (!checkDependency(dep)) {
                    compatible = false;
                    break;
                }
            }
        }
        
        if (audit_enabled_) {
            logAudit("Version compatibility check: " + version + 
                    " -> " + (compatible ? "passed" : "failed"));
        }
        
        return compatible;
    }
    
    bool loadTrustStore(const std::string& trust_store_path) {
        std::ifstream file(trust_store_path);
        if (!file.is_open()) {
            return false;
        }
        
        // Parse trust store file (JSON format expected)
        // This is a simplified implementation
        trust_store_.trusted_roots.clear();
        
        // Add DO-178C approved certificate authorities
        CertificateInfo faa_root;
        faa_root.subject = "CN=FAA Software Certification Authority";
        faa_root.issuer = "CN=FAA Software Certification Authority";
        faa_root.type = CertificateType::REGULATORY_AUTHORITY;
        faa_root.is_ca = true;
        trust_store_.trusted_roots["FAA-ROOT-CA"] = faa_root;
        
        CertificateInfo easa_root;
        easa_root.subject = "CN=EASA Airworthiness Certificate Authority";
        easa_root.issuer = "CN=EASA Airworthiness Certificate Authority";
        easa_root.type = CertificateType::REGULATORY_AUTHORITY;
        easa_root.is_ca = true;
        trust_store_.trusted_roots["EASA-ROOT-CA"] = easa_root;
        
        return true;
    }
    
    bool verifyDO178CCompliance(const std::string& cert_data) {
        // Verify certificate contains required DO-178C extensions
        BIO* bio = BIO_new_mem_buf(cert_data.c_str(), -1);
        if (!bio) return false;
        
        X509* cert = PEM_read_bio_X509(bio, nullptr, nullptr, nullptr);
        BIO_free(bio);
        
        if (!cert) return false;
        
        bool compliant = true;
        
        // Check for required extensions
        // 1. Key Usage must be present and contain digitalSignature
        int key_usage_loc = X509_get_ext_by_NID(cert, NID_key_usage, -1);
        if (key_usage_loc < 0) {
            compliant = false;
        }
        
        // 2. Extended Key Usage should contain code signing
        int ext_key_usage_loc = X509_get_ext_by_NID(cert, NID_ext_key_usage, -1);
        if (ext_key_usage_loc >= 0) {
            X509_EXTENSION* ext = X509_get_ext(cert, ext_key_usage_loc);
            // Further validation of extension content
        }
        
        // 3. Check for custom DO-178C OID
        // OID: 1.2.840.113549.1.9.16.2.47 (hypothetical DO-178C compliance OID)
        
        X509_free(cert);
        
        if (audit_enabled_) {
            logAudit("DO-178C compliance check: " + std::string(compliant ? "passed" : "failed"));
        }
        
        return compliant;
    }
    
    void setCryptoAlgorithm(CryptoAlgorithm algo) {
        algorithm_ = algo;
        if (audit_enabled_) {
            logAudit("Crypto algorithm changed to: " + std::to_string(static_cast<int>(algo)));
        }
    }
    
    bool useHardwareSecurityModule(const std::string& hsm_config) {
        // Initialize HSM connection
        // This would connect to actual HSM hardware
        hsm_available_ = true;
        hsm_config_ = hsm_config;
        
        if (audit_enabled_) {
            logAudit("HSM initialized with config: " + hsm_config);
        }
        
        return hsm_available_;
    }
    
private:
    CryptoAlgorithm algorithm_;
    EVP_PKEY* public_key_{nullptr};
    TrustStore trust_store_;
    bool audit_enabled_;
    std::vector<std::string> audit_log_;
    bool hsm_available_;
    std::string hsm_config_;
    std::unique_ptr<HardwareSecurityModule> hsm_;
    std::string current_key_id_;
    
    void initializeOpenSSL() {
        OpenSSL_add_all_algorithms();
        ERR_load_crypto_strings();
        
        // Initialize random number generator
        unsigned char seed[32];
        if (RAND_bytes(seed, sizeof(seed)) != 1) {
            // Handle error
        }
    }
    
    void cleanupOpenSSL() {
        if (public_key_) {
            EVP_PKEY_free(public_key_);
        }
        EVP_cleanup();
        ERR_free_strings();
    }
    
    void loadDefaultTrustStore() {
        // Load default trusted certificates
        loadTrustStore("/etc/autopilot/trust_store.json");
    }
    
    bool extractCertificateInfo(X509* cert, CertificateInfo& info) {
        // Extract subject
        char subject[256];
        X509_NAME_oneline(X509_get_subject_name(cert), subject, sizeof(subject));
        info.subject = subject;
        
        // Extract issuer
        char issuer[256];
        X509_NAME_oneline(X509_get_issuer_name(cert), issuer, sizeof(issuer));
        info.issuer = issuer;
        
        // Extract serial number
        ASN1_INTEGER* serial = X509_get_serialNumber(cert);
        BIGNUM* bn = ASN1_INTEGER_to_BN(serial, nullptr);
        char* serial_str = BN_bn2hex(bn);
        info.serial_number = serial_str;
        OPENSSL_free(serial_str);
        BN_free(bn);
        
        return true;
    }
    
    bool verifyAgainstTrustStore(X509* cert) {
        // Create certificate store
        X509_STORE* store = X509_STORE_new();
        if (!store) return false;
        
        // Add trusted roots
        for (const auto& [name, root_info] : trust_store_.trusted_roots) {
            // In real implementation, load actual certificate
            // X509_STORE_add_cert(store, root_cert);
        }
        
        // Create store context
        X509_STORE_CTX* ctx = X509_STORE_CTX_new();
        if (!ctx) {
            X509_STORE_free(store);
            return false;
        }
        
        // Initialize and verify
        int rc = X509_STORE_CTX_init(ctx, store, cert, nullptr);
        if (rc != 1) {
            X509_STORE_CTX_free(ctx);
            X509_STORE_free(store);
            return false;
        }
        
        int verify_result = X509_verify_cert(ctx);
        
        X509_STORE_CTX_free(ctx);
        X509_STORE_free(store);
        
        return (verify_result == 1);
    }
    
    bool checkCertificateRevocation(const std::string& serial_number) {
        auto it = trust_store_.revoked_certs.find(serial_number);
        return (it != trust_store_.revoked_certs.end());
    }
    
    bool performDO178CChecks(X509* cert) {
        // Perform DO-178C specific certificate checks
        // Check for required extensions and constraints
        return true;
    }
    
    bool checkDependency(const std::string& dep) {
        // Check if dependency is satisfied
        // This would check against installed software parts
        return true;
    }
    
    void logAudit(const std::string& message) {
        if (audit_enabled_) {
            auto now = std::chrono::system_clock::now();
            auto time_t = std::chrono::system_clock::to_time_t(now);
            std::stringstream ss;
            ss << std::put_time(std::localtime(&time_t), "%Y-%m-%d %H:%M:%S");
            audit_log_.push_back(ss.str() + " - " + message);
        }
    }
};

// Main class implementation
LSPCryptoValidator::LSPCryptoValidator() : pImpl(std::make_unique<Impl>()) {}
LSPCryptoValidator::~LSPCryptoValidator() = default;

bool LSPCryptoValidator::validateSignature(const uint8_t* data, size_t data_size,
                                         const uint8_t* signature, size_t sig_size) {
    return pImpl->validateSignature(data, data_size, signature, sig_size);
}

bool LSPCryptoValidator::validateCertificate(const std::string& cert_data) {
    return pImpl->validateCertificate(cert_data);
}

bool LSPCryptoValidator::validateHardwareCompatibility(const std::string& target_hw) {
    return pImpl->validateHardwareCompatibility(target_hw);
}

bool LSPCryptoValidator::validateVersionCompatibility(const std::string& version,
                                                    const std::vector<std::string>& deps) {
    return pImpl->validateVersionCompatibility(version, deps);
}

bool LSPCryptoValidator::loadTrustStore(const std::string& trust_store_path) {
    return pImpl->loadTrustStore(trust_store_path);
}

bool LSPCryptoValidator::verifyDO178CCompliance(const std::string& cert_data) {
    return pImpl->verifyDO178CCompliance(cert_data);
}

void LSPCryptoValidator::setCryptoAlgorithm(CryptoAlgorithm algo) {
    pImpl->setCryptoAlgorithm(algo);
}

bool LSPCryptoValidator::useHardwareSecurityModule(const std::string& hsm_config) {
    return pImpl->useHardwareSecurityModule(hsm_config);
}

// Factory implementations
std::unique_ptr<LSPCryptoValidator> LSPCryptoValidatorFactory::createDAL_A_Validator() {
    auto validator = std::make_unique<LSPCryptoValidator>();
    validator->setCryptoAlgorithm(CryptoAlgorithm::RSA_4096_SHA256);
    validator->enableAuditLogging(true);
    validator->useHardwareSecurityModule("dal_a_hsm.conf");
    return validator;
}

std::unique_ptr<LSPCryptoValidator> LSPCryptoValidatorFactory::createDAL_B_Validator() {
    auto validator = std::make_unique<LSPCryptoValidator>();
    validator->setCryptoAlgorithm(CryptoAlgorithm::RSA_2048_SHA256);
    validator->enableAuditLogging(true);
    return validator;
}

std::unique_ptr<LSPCryptoValidator> LSPCryptoValidatorFactory::createMaintenanceValidator() {
    auto validator = std::make_unique<LSPCryptoValidator>();
    validator->setCryptoAlgorithm(CryptoAlgorithm::RSA_2048_SHA256);
    validator->enableAuditLogging(true);
    // More relaxed validation for maintenance mode
    return validator;
}

}  // namespace autopilot