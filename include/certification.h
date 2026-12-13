#ifndef CERTIFICATION_H
#define CERTIFICATION_H

#include <string>
#include <vector>
#include <map>
#include <functional>
#include <chrono>
#include <memory>
#include <mutex>
#include "ap_types.h"
#include "reliability_compliance_validator.h"

/**
 * @file certification.h
 * @brief DO-178C verification framework for autopilot systems
 *
 * This file provides the core certification infrastructure for ensuring 
 * DO-178C compliance across the autopilot system. It implements tracking, 
 * verification, and reporting mechanisms for:
 * - Development Assurance Level (DAL) compliance
 * - Timing requirements and constraints
 * - Structural coverage objectives
 * - Requirements traceability
 * - System safety allocation
 */

namespace ap {

/**
 * @brief Certification Level for DO-178C compliance
 */
enum class CertificationLevel {
    DAL_A,      // Catastrophic failure condition
    DAL_B,      // Hazardous failure condition
    DAL_C,      // Major failure condition
    DAL_D,      // Minor failure condition
    DAL_E       // No safety effect
};

enum class CertificationEvent {
    SYSTEM_INITIALIZED,
    SYSTEM_SHUTDOWN,
    TEST_PASSED,
    TEST_FAILED,
    CLEARANCE_RECEIVED,
    CLEARANCE_EXECUTED,
    CLEARANCE_FAILED,
    CONNECTION_ESTABLISHED,
    CONNECTION_LOST,
    DATA_TRANSMITTED,
    DATA_RECEIVED,
    ERROR_DETECTED,
    WARNING_DETECTED
};

namespace certification {

// Import DesignAssuranceLevel from parent namespace
using ap::DesignAssuranceLevel;

/**
 * @brief Requirement verification status
 */
enum class VerificationStatus {
    UNVERIFIED,      ///< Requirement has not been verified
    VERIFIED,        ///< Requirement has been verified as compliant
    PARTIAL,         ///< Requirement has been partially verified
    NON_COMPLIANT,   ///< Requirement has been verified but is non-compliant
    DEFERRED,        ///< Verification has been deferred
    NOT_APPLICABLE   ///< Requirement is not applicable
};

/**
 * @brief Timing requirement for DO-178C certification
 */
struct TimingRequirement {
    std::string component;      ///< Component name (e.g., "FCC", "FEP", "AFD")
    std::string operation;      ///< Operation being timed (e.g., "cycle", "response")
    int max_time_ms;            ///< Maximum allowed time in milliseconds
    DesignAssuranceLevel dal;   ///< Design Assurance Level (DAL)
    std::string requirement_id; ///< Traceability ID to system requirement
};

/**
 * @brief Coverage requirement for DO-178C certification
 */
struct CoverageRequirement {
    std::string component;      ///< Component name
    DesignAssuranceLevel dal;   ///< Design Assurance Level (DAL) 
    bool requires_mcdc;         ///< Whether MC/DC coverage is required (true for DAL A)
    bool requires_decision;     ///< Whether decision coverage is required (true for DAL A/B)
    bool requires_statement;    ///< Whether statement coverage is required (true for DAL A/B/C)
    double minimum_coverage;    ///< Minimum coverage percentage required (e.g., 100.0 for DAL A)
    std::string requirement_id; ///< Traceability ID to system requirement
};

/**
 * @brief Hazard classification for safety assessment
 */
enum class HazardClassification {
    CATASTROPHIC,    ///< Failure may cause multiple fatalities, usually with loss of aircraft
    HAZARDOUS,       ///< Failure reduces aircraft or crew ability to cope with adverse conditions
    MAJOR,           ///< Failure significantly reduces aircraft safety margins
    MINOR,           ///< Failure slightly reduces aircraft safety margins
    NO_EFFECT        ///< Failure has no effect on safety
};

/**
 * @brief Safety requirement for DO-178C and ARP4754A compliance
 */
struct SafetyRequirement {
    std::string component;              ///< Component name
    HazardClassification classification; ///< Hazard classification
    DesignAssuranceLevel dal;           ///< Required Design Assurance Level
    std::string mitigation;             ///< Required safety mitigation
    std::string requirement_id;         ///< Traceability ID to system requirement
};

/**
 * @brief Certification evidence item
 */
struct CertificationEvidence {
    std::string evidence_id;
    std::string evidence_type;
    std::string description;
    std::string file_path;
    std::string referenced_requirement;
    std::string referenced_objective;
    TimePoint creation_date;
    std::string author;
    bool approved = false;
};

/**
 * @brief Requirements traceability link between implementation and requirement
 */
struct RequirementTrace {
    std::string requirement_id;     ///< System requirement ID (e.g., "FCC-1.1", "AFD-2.1")
    std::string source_file;        ///< Source file implementing the requirement
    int source_line;                ///< Line number in source file
    std::string function_name;      ///< Function implementing the requirement
    std::string description;        ///< Description of how requirement is implemented
    VerificationStatus status;      ///< Current verification status
    std::string test_evidence;      ///< Test evidence for verification
};

/**
 * @brief Basic requirements traceability manager for code-to-requirement mapping
 */
class BasicRequirementsTraceabilityMatrix {
public:
    BasicRequirementsTraceabilityMatrix();
    BasicRequirementsTraceabilityMatrix(const BasicRequirementsTraceabilityMatrix& other);
    BasicRequirementsTraceabilityMatrix& operator=(const BasicRequirementsTraceabilityMatrix& other);
    ~BasicRequirementsTraceabilityMatrix();
    
    /**
     * @brief Add a requirement traceability link
     */
    void addTrace(const RequirementTrace& trace);
    
    /**
     * @brief Add multiple traces from source scanning
     */
    void addTraces(const std::vector<RequirementTrace>& traces);
    
    /**
     * @brief Find all traces for a requirement ID
     */
    std::vector<RequirementTrace> getTracesForRequirement(const std::string& requirement_id) const;
    
    /**
     * @brief Find all traces in a source file
     */
    std::vector<RequirementTrace> getTracesInFile(const std::string& source_file) const;
    
    /**
     * @brief Get all untraced requirements (requirements without implementation)
     */
    std::vector<std::string> getUntracedRequirements() const;
    
    /**
     * @brief Get all orphaned code (implementation without requirements)
     */
    std::vector<std::string> getOrphanedImplementations() const;
    
    /**
     * @brief Verify traceability coverage
     */
    bool verifyTraceabilityCoverage() const;
    
    /**
     * @brief Generate full traceability matrix report
     */
    std::string generateTraceabilityReport() const;
    
    /**
     * @brief Generate gap analysis report
     */
    std::string generateGapAnalysisReport() const;
    
    /**
     * @brief Set expected requirements list
     */
    void setExpectedRequirements(const std::vector<std::string>& requirement_ids);
    
    /**
     * @brief Update verification status for a trace
     */
    void updateVerificationStatus(const std::string& requirement_id,
                                 const std::string& source_file,
                                 int source_line,
                                 VerificationStatus status,
                                 const std::string& evidence);

private:
    void addTraceLocked(const RequirementTrace& trace);
    std::string formatTraceabilityReport() const;
    std::string formatGapAnalysisReport() const;

    mutable std::mutex trace_mutex_;
    std::vector<RequirementTrace> m_traces;
    std::vector<std::string> m_expected_requirements;
};

/**
 * @brief Class for timing measurement and verification
 */
class TimingVerifier {
public:
    /**
     * @brief Constructor for TimingVerifier
     * @param component Component name
     * @param operation Operation being timed
     */
    TimingVerifier(const std::string& component, const std::string& operation);
    
    /**
     * @brief Destructor
     */
    ~TimingVerifier();
    
    /**
     * @brief Start timing measurement
     */
    void start();
    
    /**
     * @brief End timing measurement and verify against requirements
     * @return True if timing meets requirements, false otherwise
     */
    bool end();
    
    /**
     * @brief Get the elapsed time in milliseconds
     * @return Elapsed time in milliseconds
     */
    double getElapsedMs() const;
    
    /**
     * @brief Check if timing meets requirements
     * @return True if timing meets requirements, false otherwise
     */
    bool verifyTiming() const;
    
    /**
     * @brief Register a timing requirement
     * @param requirement Timing requirement to register
     */
    static void registerRequirement(const TimingRequirement& requirement);
    
    /**
     * @brief Generate timing verification report
     * @return Report as string
     */
    static std::string generateReport();

private:
    std::string m_component;
    std::string m_operation;
    std::chrono::steady_clock::time_point m_start_time;
    double m_elapsed_ms;
    bool m_started;
    bool m_completed;
    
    static std::vector<TimingRequirement> s_requirements;
    static std::map<std::string, std::vector<double>> s_measurements;
};

/**
 * @brief Class for certification reporting and verification
 */
class CertificationVerifier {
public:
    /**
     * @brief Constructor
     */
    CertificationVerifier();
    
    /**
     * @brief Register a timing requirement
     * @param requirement Timing requirement to register
     */
    void registerTimingRequirement(const TimingRequirement& requirement);
    
    /**
     * @brief Register a coverage requirement
     * @param requirement Coverage requirement to register
     */
    void registerCoverageRequirement(const CoverageRequirement& requirement);
    
    /**
     * @brief Register a safety requirement
     * @param requirement Safety requirement to register
     */
    void registerSafetyRequirement(const SafetyRequirement& requirement);
    
    /**
     * @brief Set verification status for a requirement
     * @param requirement_id Requirement ID
     * @param status Verification status
     * @param evidence Evidence description or reference
     */
    void setVerificationStatus(const std::string& requirement_id, 
                              VerificationStatus status,
                              const std::string& evidence);
    
    /**
     * @brief Generate DO-178C compliance report
     * @return Report as string
     */
    std::string generateComplianceReport() const;
    
    /**
     * @brief Check if all requirements have been verified
     * @return True if all requirements are verified, false otherwise
     */
    bool allRequirementsVerified() const;
    
    /**
     * @brief Get verification gaps (unverified or non-compliant requirements)
     * @return List of requirement IDs with verification gaps
     */
    std::vector<std::string> getVerificationGaps() const;

private:
    std::vector<TimingRequirement> m_timing_requirements;
    std::vector<CoverageRequirement> m_coverage_requirements;
    std::vector<SafetyRequirement> m_safety_requirements;
    std::map<std::string, std::pair<VerificationStatus, std::string>> m_verification_status;
};

/**
 * @brief Class for code coverage monitoring
 */
class CoverageMonitor {
public:
    /**
     * @brief Constructor
     * @param component Component name
     */
    CoverageMonitor(const std::string& component);
    
    /**
     * @brief Register a coverage requirement
     * @param requirement Coverage requirement to register
     */
    void registerRequirement(const CoverageRequirement& requirement);
    
    /**
     * @brief Set the measured code coverage
     * @param statement_coverage Statement coverage percentage
     * @param decision_coverage Decision coverage percentage
     * @param mcdc_coverage MC/DC coverage percentage
     */
    void setMeasuredCoverage(double statement_coverage, 
                            double decision_coverage, 
                            double mcdc_coverage);

    const std::string& component() const;
    double statementCoverage() const;
    double decisionCoverage() const;
    double mcdcCoverage() const;
    bool hasMeasuredCoverage() const;
    
    /**
     * @brief Check if coverage meets requirements
     * @return True if coverage meets requirements, false otherwise
     */
    bool verifyCoverage() const;
    
    /**
     * @brief Generate coverage verification report
     * @return Report as string
     */
    std::string generateReport() const;

private:
    std::string m_component;
    std::vector<CoverageRequirement> m_requirements;
    double m_statement_coverage;
    double m_decision_coverage;
    double m_mcdc_coverage;
    bool m_coverage_set;
};

/**
 * @brief Singleton class for managing the certification infrastructure
 */
class CertificationManager {
public:
    /**
     * @brief Get the singleton instance
     * @return Reference to the singleton instance
     */
    static CertificationManager& getInstance();
    
    /**
     * @brief Get the certification verifier
     * @return Reference to the certification verifier
     */
    CertificationVerifier& getVerifier();
    
    /**
     * @brief Get the requirements traceability matrix
     * @return Reference to the traceability matrix
     */
    BasicRequirementsTraceabilityMatrix& getTraceabilityMatrix();
    
    /**
     * @brief Create a timing verifier
     * @param component Component name
     * @param operation Operation being timed
     * @return Shared pointer to the timing verifier
     */
    std::shared_ptr<TimingVerifier> createTimingVerifier(
        const std::string& component, const std::string& operation);
    
    /**
     * @brief Create a coverage monitor
     * @param component Component name
     * @return Shared pointer to the coverage monitor
     */
    std::shared_ptr<CoverageMonitor> createCoverageMonitor(
        const std::string& component);
    
    /**
     * @brief Initialize the certification infrastructure
     */
    void initialize();
    
    /**
     * @brief Load requirements from configuration
     * @param config_file Path to configuration file
     * @return True if successful, false otherwise
     */
    bool loadRequirementsFromConfig(const std::string& config_file);
    
    /**
     * @brief Generate comprehensive certification report
     * @param output_file Path to output file
     * @return True if successful, false otherwise
     */
    bool generateCertificationReport(const std::string& output_file) const;

    /**
     * @brief Log a certification event
     * @param event_type Type of certification event
     */
    void logEvent(ap::CertificationEvent event_type) {
        (void)event_type;
    }

private:
    CertificationManager();
    ~CertificationManager();
    CertificationManager(const CertificationManager&) = delete;
    CertificationManager& operator=(const CertificationManager&) = delete;
    
    CertificationVerifier m_verifier;
    BasicRequirementsTraceabilityMatrix m_traceability_matrix;
    std::map<std::string, std::shared_ptr<CoverageMonitor>> m_coverage_monitors;
};

/**
 * @brief Macro for timing measurement in accordance with DO-178C
 * 
 * This macro creates a TimingVerifier object that automatically measures
 * the execution time of the enclosing scope and verifies it against
 * the registered requirements.
 * 
 * @param component Component name
 * @param operation Operation being timed
 */
#define AP_TIMING_MEASURE(component, operation) \
    auto timing_verifier = ap::certification::CertificationManager::getInstance() \
        .createTimingVerifier(component, operation); \
    timing_verifier->start(); \
    auto ap_timing_defer = [&]() { timing_verifier->end(); }; \
    std::shared_ptr<void> ap_timing_defer_guard(nullptr, [&](void*) { ap_timing_defer(); });

/**
 * @brief Macro for requirement traceability marking in source code
 * 
 * This macro marks code sections with requirement IDs for automated
 * traceability matrix generation. It records the requirement implementation
 * location for certification evidence.
 * 
 * @param req_id Requirement ID (e.g., "FCC-1.1", "AFD-2.1")
 * @param description Brief description of how requirement is implemented
 */
#define AP_REQUIREMENT_TRACE(req_id, description) \
    do { \
        static bool traced = false; \
        if (!traced) { \
            ap::certification::RequirementTrace trace; \
            trace.requirement_id = req_id; \
            trace.source_file = __FILE__; \
            trace.source_line = __LINE__; \
            trace.function_name = __FUNCTION__; \
            trace.description = description; \
            trace.status = ap::certification::VerificationStatus::UNVERIFIED; \
            ap::certification::CertificationManager::getInstance() \
                .getTraceabilityMatrix().addTrace(trace); \
            traced = true; \
        } \
    } while(0)

/**
 * @brief Macro for requirement verification with test evidence
 * 
 * This macro updates the verification status of a requirement with
 * test evidence for certification compliance.
 * 
 * @param req_id Requirement ID
 * @param status Verification status
 * @param evidence Test evidence description
 */
#define AP_REQUIREMENT_VERIFY(req_id, status, evidence) \
    ap::certification::CertificationManager::getInstance() \
        .getTraceabilityMatrix().updateVerificationStatus( \
            req_id, __FILE__, __LINE__, status, evidence)

class CertificationTracker {
public:
    CertificationTracker() = default;
    ~CertificationTracker() = default;

    void initialize(const std::string& component_name, DAL dal) {
        component_name_ = component_name;
        dal_level_ = dal;
        initialized_ = true;
    }

    void recordEvent(const std::string& category, const std::string& event_description) {
        events_.push_back({category, event_description, std::chrono::steady_clock::now()});
    }

    std::map<std::string, std::string> generateEvidence() const {
        std::map<std::string, std::string> evidence;
        evidence["component"] = component_name_;
        evidence["dal_level"] = dalToString(dal_level_);
        evidence["event_count"] = std::to_string(events_.size());
        return evidence;
    }

    bool isInitialized() const { return initialized_; }
    const std::string& getComponentName() const { return component_name_; }
    DAL getDAL() const { return dal_level_; }

private:
    static std::string dalToString(DAL dal) {
        switch (dal) {
            case DAL::A: return "A";
            case DAL::B: return "B";
            case DAL::C: return "C";
            case DAL::D: return "D";
            case DAL::E: return "E";
            default: return "UNKNOWN";
        }
    }

    struct Event {
        std::string category;
        std::string description;
        std::chrono::steady_clock::time_point timestamp;
    };

    std::string component_name_;
    DAL dal_level_ = DAL::E;
    bool initialized_ = false;
    std::vector<Event> events_;
};

} // namespace certification

std::string developmentAssuranceLevelToString(DesignAssuranceLevel dal);

} // namespace ap

/**
 * @brief File scope compatible requirement traceability marker
 *
 * This macro can be used at file/namespace scope in header files
 * to document requirement traceability without generating code.
 * The tracing is purely documentary for certification evidence.
 *
 * @param req_id Requirement ID (e.g., "FCC-1.3.21")
 * @param description Brief description of requirement implementation
 */
#ifdef AP_REQUIREMENT_TRACE
#undef AP_REQUIREMENT_TRACE
#endif
#define AP_REQUIREMENT_TRACE(req_id, description) \
    static_assert(true, "Requirement trace: " req_id)

#endif // CERTIFICATION_H
