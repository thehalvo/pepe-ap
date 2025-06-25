#ifndef CERTIFICATION_INTEGRATION_H
#define CERTIFICATION_INTEGRATION_H

#include <string>
#include <vector>
#include <map>
#include "issue_anomaly_tracker.h"

/**
 * @file certification_integration.h
 * @brief Integration layer between certification framework and issue tracking
 *
 * This module provides seamless integration between the certification framework
 * and issue/anomaly tracking system, ensuring unified compliance management
 * for DO-178C certification.
 */

namespace ap {
namespace certification {

/**
 * @brief Certification readiness assessment report
 */
struct CertificationReadinessReport {
    std::string overall_status;           ///< Overall certification readiness status
    bool issue_compliance;                ///< Issue tracking compliance status
    bool requirements_compliance;         ///< Requirements verification compliance
    int total_issues;                     ///< Total number of issues tracked
    int open_issues;                      ///< Number of open issues
    int critical_issues;                  ///< Number of critical (catastrophic/hazardous) issues
    std::vector<std::string> blocking_issues; ///< List of issues blocking certification
};

/**
 * @brief Main integration class for certification and issue tracking
 */
class CertificationIntegration {
public:
    CertificationIntegration();
    ~CertificationIntegration();
    
    /**
     * @brief Initialize the integrated certification system
     * @return True if initialization successful, false otherwise
     */
    bool initialize();
    
    /**
     * @brief Check if the integration system is initialized
     * @return True if initialized, false otherwise
     */
    bool isInitialized() const { return m_initialized; }
    
    /**
     * @brief Create a performance violation issue
     * @param component Component where violation occurred
     * @param operation Operation that violated timing
     * @param actual_time_ms Actual execution time
     * @param max_time_ms Maximum allowed time
     * @return Issue ID if created successfully, empty string otherwise
     */
    std::string createPerformanceIssue(const std::string& component,
                                      const std::string& operation,
                                      double actual_time_ms,
                                      double max_time_ms);
    
    /**
     * @brief Create an assertion failure issue
     * @param file Source file where assertion failed
     * @param line Line number of assertion
     * @param condition Assertion condition that failed
     * @param component Component where assertion failed
     * @return Issue ID if created successfully, empty string otherwise
     */
    std::string createAssertionFailureIssue(const std::string& file,
                                           int line,
                                           const std::string& condition,
                                           const std::string& component);
    
    /**
     * @brief Create a requirement violation issue
     * @param requirement_id ID of the violated requirement
     * @param violation_description Description of the violation
     * @param component Component associated with the violation
     * @return Issue ID if created successfully, empty string otherwise
     */
    std::string createRequirementViolationIssue(const std::string& requirement_id,
                                               const std::string& violation_description,
                                               const std::string& component);
    
    /**
     * @brief Validate overall certification readiness
     * @return True if ready for certification, false otherwise
     */
    bool validateCertificationReadiness();
    
    /**
     * @brief Generate comprehensive readiness report
     * @return Certification readiness report structure
     */
    CertificationReadinessReport generateReadinessReport();
    
    /**
     * @brief Export complete certification package
     * @param output_dir Directory to export certification artifacts
     * @return True if export successful, false otherwise
     */
    bool exportCertificationPackage(const std::string& output_dir);

private:
    bool m_initialized;
    
    /**
     * @brief Setup default DO-178C requirements
     */
    void setupDefaultRequirements();
    
    /**
     * @brief Setup default compliance rules
     */
    void setupDefaultComplianceRules();
    
    /**
     * @brief Setup notification callbacks
     */
    void setupNotificationCallbacks();
    
    /**
     * @brief Handle critical issue notifications
     */
    void handleCriticalIssueNotification(const std::string& event, const IssueRecord& issue);
    
    /**
     * @brief Handle compliance violation notifications
     */
    void handleComplianceViolationNotification(const std::string& event, const IssueRecord& issue);
    
    /**
     * @brief Generate readiness report as text
     */
    std::string generateReadinessReportText(const CertificationReadinessReport& report);
};

/**
 * @brief Get global certification integration instance
 * @return Reference to the global integration instance
 */
CertificationIntegration& getCertificationIntegration();

/**
 * @brief Utility macros for integrated issue creation
 */

/**
 * @brief Create performance issue with automatic timing violation detection
 */
#define AP_PERFORMANCE_ISSUE(component, operation, actual_ms, max_ms) \
    do { \
        if (actual_ms > max_ms) { \
            ap::certification::getCertificationIntegration().createPerformanceIssue( \
                component, operation, actual_ms, max_ms); \
        } \
    } while(0)

/**
 * @brief Create assertion failure issue with file/line information
 */
#define AP_ASSERTION_ISSUE(condition, component) \
    do { \
        ap::certification::getCertificationIntegration().createAssertionFailureIssue( \
            __FILE__, __LINE__, #condition, component); \
    } while(0)

/**
 * @brief Create requirement violation issue
 */
#define AP_REQUIREMENT_VIOLATION(req_id, description, component) \
    do { \
        ap::certification::getCertificationIntegration().createRequirementViolationIssue( \
            req_id, description, component); \
    } while(0)

/**
 * @brief Assert with automatic issue creation if assertion fails
 */
#define AP_ASSERT_WITH_ISSUE(condition, component) \
    do { \
        if (!(condition)) { \
            AP_ASSERTION_ISSUE(condition, component); \
        } \
    } while(0)

} // namespace certification
} // namespace ap

#endif // CERTIFICATION_INTEGRATION_H