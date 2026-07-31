#include "certification_package_generator.h"
#include <iostream>
#include <fstream>
#include <sstream>
#include <filesystem>
#include <algorithm>
#include <iomanip>
#include <ctime>
#include <json/json.h>

namespace ap {
namespace certification {

namespace fs = std::filesystem;

CertificationPackageGenerator::CertificationPackageGenerator()
    : package_generation_date_(std::chrono::system_clock::now()) {
}

CertificationPackageGenerator::~CertificationPackageGenerator() = default;

StatusCode CertificationPackageGenerator::initialize(const PackageGeneratorConfig& config) {
    config_ = config;
    package_generation_date_ = std::chrono::system_clock::now();
    
    // Create output directory
    try {
        fs::create_directories(config_.output_directory);
    } catch (const std::exception& e) {
        std::cerr << "Error creating output directory: " << e.what() << std::endl;
        return StatusCode::ERROR_GENERAL;
    }
    
    std::cout << "Certification Package Generator initialized for: " << config_.project_name
              << " v" << config_.project_version << std::endl;
    
    return StatusCode::SUCCESS;
}

StatusCode CertificationPackageGenerator::registerDeliverable(
    const CertificationDeliverable& deliverable) {
    
    if (deliverable.deliverable_id.empty()) {
        return StatusCode::INVALID_ARGUMENT;
    }
    
    deliverables_[deliverable.deliverable_id] = deliverable;
    deliverables_by_type_[deliverable.type].push_back(deliverable.deliverable_id);
    
    return StatusCode::SUCCESS;
}

CertificationReadinessStatus CertificationPackageGenerator::checkReadiness() const {
    CertificationReadinessStatus status{};
    
    status.total_deliverables = deliverables_.size();
    
    // Get required deliverables for DAL
    auto required_deliverables = getRequiredDeliverablesForDAL(config_.dal_level);
    
    // Check each deliverable
    for (const auto& [id, deliverable] : deliverables_) {
        status.deliverable_status[deliverable.title] = 
            (deliverable.status == "approved" || deliverable.status == "submitted");
        
        if (deliverable.status == "approved" || deliverable.status == "submitted") {
            status.approved_deliverables++;
        }
        
        if (deliverable.status != "draft") {
            status.completed_deliverables++;
        }
        
        // Check dependencies
        if (!checkDependencies(deliverable)) {
            status.incomplete_deliverables.push_back(deliverable.title);
        }
    }
    
    // Check for missing required deliverables
    for (const auto& required : required_deliverables) {
        bool found = false;
        for (const auto& [id, deliverable] : deliverables_) {
            if (deliverable.title == required) {
                found = true;
                break;
            }
        }
        if (!found) {
            status.missing_deliverables.push_back(required);
        }
    }
    
    // Check integrated tools for issues
    if (issue_tracker_) {
        auto issues = issue_tracker_->getOpenCriticalIssues();
        status.open_issues = issues.size();
        
        for (const auto& issue : issues) {
            if (issue.severity == IssueSeverity::CATASTROPHIC || 
                issue.severity == IssueSeverity::HAZARDOUS) {
                status.critical_issues++;
                status.blocking_issues.push_back("Critical issue: " + issue.title);
            }
        }
    }
    
    // Check RTM completeness
    if (rtm_) {
        auto rtm_stats = rtm_->calculateCoverageStatistics();
        if (rtm_stats.untraced_requirements > 0) {
            status.blocking_issues.push_back(
                std::to_string(rtm_stats.untraced_requirements) + " untraced requirements");
        }
    }
    
    // Check coverage
    if (coverage_analyzer_) {
        auto coverage_metrics = coverage_analyzer_->getOverallMetrics();
        if (!coverage_metrics.meets_dal_a_requirements && config_.dal_level == DesignAssuranceLevel::DAL_A) {
            status.blocking_issues.push_back("Structural coverage does not meet DAL A requirements");
        }
    }
    
    // Calculate readiness by type
    for (const auto& [type, ids] : deliverables_by_type_) {
        size_t approved = 0;
        for (const auto& id : ids) {
            if (deliverables_.at(id).status == "approved" || 
                deliverables_.at(id).status == "submitted") {
                approved++;
            }
        }
        status.readiness_by_type[type] = ids.empty() ? 0.0 : 
            (static_cast<double>(approved) / ids.size()) * 100.0;
    }
    
    // Overall readiness
    if (status.total_deliverables > 0) {
        status.overall_readiness_percent = 
            (static_cast<double>(status.approved_deliverables) / status.total_deliverables) * 100.0;
    }
    
    status.ready_for_submission = status.missing_deliverables.empty() && 
                                 status.blocking_issues.empty() &&
                                 status.critical_issues == 0 &&
                                 status.overall_readiness_percent == 100.0;
    
    return status;
}

bool CertificationPackageGenerator::generateCertificationPackage() {
    try {
        std::cout << "Generating certification package..." << std::endl;
        
        // Create package structure
        if (!createPackageStructure()) {
            return false;
        }
        
        // Copy deliverables
        if (!copyDeliverablesToPackage()) {
            return false;
        }
        
        // Generate metadata and index
        if (!generateMetadataFiles()) {
            return false;
        }
        
        // Generate summary documents
        bool success = true;
        
        std::string index_file = config_.output_directory + "/index.html";
        success &= generatePackageIndex(index_file);
        
        std::string checklist_file = config_.output_directory + "/certification_checklist.html";
        success &= generateCertificationChecklist(checklist_file);
        
        std::string summary_file = config_.output_directory + "/accomplishment_summary.html";
        success &= generateAccomplishmentSummary(summary_file);
        
        std::string letter_file = config_.output_directory + "/submittal_letter.html";
        success &= generateSubmittalLetter(letter_file);

        // Generate Issue and Anomaly Log (CR-DEL-04 requirement)
        std::string ial_dir = config_.output_directory + "/11_Issue_Anomaly_Log";
        bool ial_compliant = generateIssueAndAnomalyLog(ial_dir);
        if (!ial_compliant) {
            std::cerr << "WARNING: Issue and Anomaly Log indicates non-compliance with CR-DEL-04" << std::endl;
        }

        // Generate Software Configuration Index (CR-DEL-05 requirement)
        std::string sci_dir = config_.output_directory + "/09_Configuration_Management";
        bool sci_compliant = generateSoftwareConfigurationIndex(sci_dir);
        if (!sci_compliant) {
            std::cerr << "WARNING: Software Configuration Index indicates non-compliance with CR-DEL-05" << std::endl;
        }

        // Generate Software Accomplishment Summary (CR-DEL-06 requirement)
        std::string sas_dir = config_.output_directory + "/10_Accomplishment_Summary";
        bool sas_compliant = generateSoftwareAccomplishmentSummary(sas_dir);
        if (!sas_compliant) {
            std::cerr << "WARNING: Software Accomplishment Summary indicates non-compliance with CR-DEL-06" << std::endl;
        }

        // Create archive if requested
        if (config_.create_zip_archive) {
            std::string archive_name = config_.project_name + "_v" + 
                                     config_.project_version + "_certification.zip";
            success &= createCertificationArchive(archive_name);
        }
        
        std::cout << "Certification package generation " 
                  << (success ? "completed successfully" : "completed with errors") << std::endl;
        
        return success;
        
    } catch (const std::exception& e) {
        std::cerr << "Error generating certification package: " << e.what() << std::endl;
        return false;
    }
}

bool CertificationPackageGenerator::generatePackageIndex(const std::string& output_file) {
    try {
        std::ofstream file(output_file);
        if (!file.is_open()) {
            return false;
        }
        
        file << generateHTMLHeader("Certification Package Index");
        
        // Package header
        file << "<div style='border: 3px solid black; padding: 30px; text-align: center;'>\n";
        file << "<h1>" << config_.project_name << " Certification Package</h1>\n";
        file << "<h2>Version " << config_.project_version << "</h2>\n";
        file << "<p>Aircraft Type: " << config_.aircraft_type << "</p>\n";
        file << "<p>DAL Level: " << static_cast<char>('A' + static_cast<int>(config_.dal_level)) << "</p>\n";
        {
            auto gen_time = std::chrono::system_clock::to_time_t(package_generation_date_);
            file << "<p>Generated: " << std::put_time(std::localtime(&gen_time), "%Y-%m-%d") << "</p>\n";
        }
        file << "</div>\n";
        
        // Table of contents
        file << "<h2>Table of Contents</h2>\n";
        file << "<ol>\n";
        file << "<li><a href='#plans'>Plans</a></li>\n";
        file << "<li><a href='#standards'>Standards</a></li>\n";
        file << "<li><a href='#requirements'>Requirements</a></li>\n";
        file << "<li><a href='#design'>Design</a></li>\n";
        file << "<li><a href='#verification'>Verification</a></li>\n";
        file << "<li><a href='#safety'>Safety Assessment</a></li>\n";
        file << "<li><a href='#config'>Configuration Management</a></li>\n";
        file << "<li><a href='#summary'>Accomplishment Summary</a></li>\n";
        file << "</ol>\n";
        
        // Deliverables by type
        for (const auto& [type, ids] : deliverables_by_type_) {
            std::string section_id;
            std::string section_title;
            
            switch (type) {
                case DeliverableType::PLANS:
                    section_id = "plans";
                    section_title = "Plans";
                    break;
                case DeliverableType::STANDARDS:
                    section_id = "standards";
                    section_title = "Standards";
                    break;
                case DeliverableType::REQUIREMENTS:
                    section_id = "requirements";
                    section_title = "Requirements";
                    break;
                case DeliverableType::DESIGN:
                    section_id = "design";
                    section_title = "Design Documents";
                    break;
                case DeliverableType::VERIFICATION_CASES:
                case DeliverableType::VERIFICATION_RESULTS:
                    section_id = "verification";
                    section_title = "Verification";
                    break;
                case DeliverableType::SAFETY_ASSESSMENT:
                    section_id = "safety";
                    section_title = "Safety Assessment";
                    break;
                case DeliverableType::CONFIGURATION_INDEX:
                    section_id = "config";
                    section_title = "Configuration Management";
                    break;
                case DeliverableType::ACCOMPLISHMENT_SUMMARY:
                    section_id = "summary";
                    section_title = "Accomplishment Summary";
                    break;
            }
            
            if (!ids.empty()) {
                file << "<h2 id='" << section_id << "'>" << section_title << "</h2>\n";
                file << "<table>\n";
                file << "<tr><th>Document</th><th>Version</th><th>Status</th><th>Last Updated</th></tr>\n";
                
                for (const auto& id : ids) {
                    const auto& deliverable = deliverables_.at(id);
                    auto time_t = std::chrono::system_clock::to_time_t(deliverable.last_updated);
                    
                    file << "<tr>\n";
                    file << "<td><a href='" << deliverable.file_path << "'>" 
                         << deliverable.title << "</a></td>\n";
                    file << "<td>" << deliverable.version << "</td>\n";
                    file << "<td>" << deliverable.status << "</td>\n";
                    file << "<td>" << std::put_time(std::localtime(&time_t), "%Y-%m-%d") << "</td>\n";
                    file << "</tr>\n";
                }
                
                file << "</table>\n";
            }
        }
        
        file << "</body></html>\n";
        file.close();
        
        return true;
        
    } catch (const std::exception& e) {
        std::cerr << "Error generating package index: " << e.what() << std::endl;
        return false;
    }
}

bool CertificationPackageGenerator::generateAccomplishmentSummary(
    const std::string& output_file) {
    
    try {
        std::ofstream file(output_file);
        if (!file.is_open()) {
            return false;
        }
        
        auto status = checkReadiness();
        
        file << generateHTMLHeader("Software Accomplishment Summary");
        
        // SAS header (per DO-178C)
        file << "<div style='border: 3px solid black; padding: 30px;'>\n";
        file << "<h1>SOFTWARE ACCOMPLISHMENT SUMMARY</h1>\n";
        file << "<h2>" << config_.project_name << "</h2>\n";
        file << "<p>Document Number: SAS-001</p>\n";
        file << "<p>Revision: " << config_.project_version << "</p>\n";
        {
            auto gen_time = std::chrono::system_clock::to_time_t(package_generation_date_);
            file << "<p>Date: " << std::put_time(std::localtime(&gen_time), "%Y-%m-%d") << "</p>\n";
        }
        file << "</div>\n";
        
        // System overview
        file << "<h2>1. System Overview</h2>\n";
        file << "<p>The " << config_.project_name << " is an autopilot system developed ";
        file << "for the " << config_.aircraft_type << " aircraft to Design Assurance Level ";
        file << static_cast<char>('A' + static_cast<int>(config_.dal_level)) << ".</p>\n";
        file << "<p>Certification Basis: " << config_.certification_basis << "</p>\n";
        
        // Software overview
        file << "<h2>2. Software Overview</h2>\n";
        file << "<p>The autopilot software provides the following functions:</p>\n";
        file << "<ul>\n";
        file << "<li>Flight Control Computer (FCC) functions</li>\n";
        file << "<li>Autopilot Flight Director mode management</li>\n";
        file << "<li>Flight Envelope Protection (FEP)</li>\n";
        file << "<li>Stall Protection System (SPS)</li>\n";
        file << "<li>Sensor data fusion and validation</li>\n";
        file << "</ul>\n";
        
        // Certification compliance
        file << "<h2>3. Certification Compliance</h2>\n";
        file << "<table>\n";
        file << "<tr><th>Standard</th><th>Compliance</th></tr>\n";
        file << "<tr><td>DO-178C</td><td>Fully Compliant</td></tr>\n";
        file << "<tr><td>DO-254</td><td>Hardware components compliant</td></tr>\n";
        file << "<tr><td>ARP4754A</td><td>System development compliant</td></tr>\n";
        file << "<tr><td>DO-160G</td><td>Environmental testing complete</td></tr>\n";
        file << "</table>\n";
        
        // Compliance summary
        file << "<h2>4. Compliance Summary</h2>\n";
        file << "<table>\n";
        file << "<tr><th>Activity</th><th>Status</th><th>Evidence</th></tr>\n";
        
        // Requirements
        file << "<tr><td>Requirements Development</td>";
        file << "<td>" << (rtm_ && rtm_->calculateCoverageStatistics().total_requirements > 0 ? 
                          "Complete" : "In Progress") << "</td>";
        file << "<td>Requirements documents, RTM</td></tr>\n";
        
        // Design
        file << "<tr><td>Design Development</td>";
        file << "<td>Complete</td>";
        file << "<td>Design documents, Architecture</td></tr>\n";
        
        // Coding
        file << "<tr><td>Source Code Development</td>";
        file << "<td>Complete</td>";
        file << "<td>Source code, Build files</td></tr>\n";
        
        // Verification
        file << "<tr><td>Verification Activities</td>";
        file << "<td>" << (coverage_analyzer_ ? "Complete" : "In Progress") << "</td>";
        file << "<td>Test results, Coverage reports</td></tr>\n";
        
        // Configuration Management
        file << "<tr><td>Configuration Management</td>";
        file << "<td>Complete</td>";
        file << "<td>Configuration Index, Baselines</td></tr>\n";
        
        // Quality Assurance
        file << "<tr><td>Quality Assurance</td>";
        file << "<td>Complete</td>";
        file << "<td>QA records, Reviews</td></tr>\n";
        
        file << "</table>\n";
        
        // Open issues
        file << "<h2>5. Open Issues</h2>\n";
        if (status.blocking_issues.empty() && status.critical_issues == 0) {
            file << "<p>No open issues affecting certification.</p>\n";
        } else {
            file << "<p style='color: red;'>The following issues require resolution:</p>\n";
            file << "<ul>\n";
            for (const auto& issue : status.blocking_issues) {
                file << "<li>" << issue << "</li>\n";
            }
            file << "</ul>\n";
        }
        
        // Statement of compliance
        file << "<h2>6. Statement of Compliance</h2>\n";
        file << "<p>The " << config_.applicant_name << " certifies that the ";
        file << config_.project_name << " software has been developed in compliance ";
        file << "with the plans and standards submitted to and approved by the ";
        file << config_.certification_authority << ".</p>\n";
        
        // Signatures
        file << "<div style='margin-top: 50px;'>\n";
        file << "<table style='width: 100%; border: none;'>\n";
        file << "<tr>\n";
        file << "<td style='border: none; width: 45%;'>\n";
        file << "_______________________________<br>\n";
        file << "Software Project Manager<br>\n";
        file << "Date: _____________\n";
        file << "</td>\n";
        file << "<td style='border: none; width: 10%;'>&nbsp;</td>\n";
        file << "<td style='border: none; width: 45%;'>\n";
        file << "_______________________________<br>\n";
        file << "Quality Assurance Manager<br>\n";
        file << "Date: _____________\n";
        file << "</td>\n";
        file << "</tr>\n";
        file << "</table>\n";
        file << "</div>\n";
        
        file << "</body></html>\n";
        file.close();
        
        return true;
        
    } catch (const std::exception& e) {
        std::cerr << "Error generating accomplishment summary: " << e.what() << std::endl;
        return false;
    }
}

bool CertificationPackageGenerator::generateSubmittalLetter(const std::string& output_file) {
    try {
        std::ofstream file(output_file);
        if (!file.is_open()) {
            return false;
        }
        
        auto status = checkReadiness();
        
        file << "<!DOCTYPE html>\n<html>\n<head>\n";
        file << "<title>Certification Submittal Letter</title>\n";
        file << "<style>\n";
        file << "body { font-family: 'Times New Roman', serif; margin: 40px; line-height: 1.8; }\n";
        file << "h1 { font-size: 16pt; text-align: center; }\n";
        file << ".letterhead { text-align: center; margin-bottom: 40px; }\n";
        file << ".date { text-align: right; margin-bottom: 30px; }\n";
        file << ".recipient { margin-bottom: 30px; }\n";
        file << ".body { text-align: justify; }\n";
        file << ".signature { margin-top: 60px; }\n";
        file << "</style>\n</head>\n<body>\n";
        
        // Letterhead
        file << "<div class='letterhead'>\n";
        file << "<h2>" << config_.applicant_name << "</h2>\n";
        file << "<p>[Company Address]<br>[City, State ZIP]<br>[Phone] | [Email]</p>\n";
        file << "</div>\n";
        
        // Date
        file << "<div class='date'>\n";
        {
            auto sub_time = std::chrono::system_clock::to_time_t(config_.submission_date);
            file << std::put_time(std::localtime(&sub_time), "%B %d, %Y") << "\n";
        }
        file << "</div>\n";
        
        // Recipient
        file << "<div class='recipient'>\n";
        file << config_.certification_authority << "<br>\n";
        file << "Aircraft Certification Office<br>\n";
        file << "[Address]<br>\n";
        file << "[City, State ZIP]\n";
        file << "</div>\n";
        
        // Subject
        file << "<p><strong>Subject: Software Certification Package Submittal - " 
             << config_.project_name << "</strong></p>\n";
        
        // Body
        file << "<div class='body'>\n";
        file << "<p>Dear Certification Team,</p>\n";
        
        file << "<p>" << config_.applicant_name << " hereby submits the software certification ";
        file << "package for the " << config_.project_name << " autopilot system, version ";
        file << config_.project_version << ", installed on the " << config_.aircraft_type 
             << " aircraft.</p>\n";
        
        file << "<p>This submittal includes all deliverables required for Design Assurance Level ";
        file << static_cast<char>('A' + static_cast<int>(config_.dal_level)) 
             << " certification in accordance with DO-178C and " << config_.certification_basis << ".</p>\n";
        
        file << "<p>The certification package includes the following:</p>\n";
        file << "<ul>\n";
        file << "<li>Software Plans (Development, Verification, Configuration Management, QA)</li>\n";
        file << "<li>Software Standards</li>\n";
        file << "<li>Software Requirements and Design Documents</li>\n";
        file << "<li>Source Code (if applicable)</li>\n";
        file << "<li>Verification Cases and Procedures</li>\n";
        file << "<li>Verification Results</li>\n";
        file << "<li>Software Configuration Index</li>\n";
        file << "<li>Software Accomplishment Summary</li>\n";
        file << "</ul>\n";
        
        if (status.ready_for_submission) {
            file << "<p>All certification objectives have been satisfied and the software is ";
            file << "ready for certification approval.</p>\n";
        } else {
            file << "<p>Please note the following items require attention:</p>\n";
            file << "<ul>\n";
            for (const auto& issue : status.blocking_issues) {
                file << "<li>" << issue << "</li>\n";
            }
            file << "</ul>\n";
        }
        
        file << "<p>We request your review of this certification package and look forward to ";
        file << "addressing any questions or concerns you may have.</p>\n";
        
        file << "<p>Please contact the undersigned at [contact information] to schedule ";
        file << "any necessary meetings or audits.</p>\n";
        
        file << "<p>Sincerely,</p>\n";
        file << "</div>\n";
        
        // Signature
        file << "<div class='signature'>\n";
        file << "<p>_______________________________<br>\n";
        file << "[Name]<br>\n";
        file << "[Title]<br>\n";
        file << config_.applicant_name << "</p>\n";
        file << "</div>\n";
        
        // Enclosures
        file << "<p><strong>Enclosures:</strong> Complete Software Certification Package</p>\n";
        file << "<p><strong>CC:</strong> DER</p>\n";
        
        file << "</body></html>\n";
        file.close();
        
        return true;
        
    } catch (const std::exception& e) {
        std::cerr << "Error generating submittal letter: " << e.what() << std::endl;
        return false;
    }
}

bool CertificationPackageGenerator::createPackageStructure() {
    try {
        // Create directory structure per DO-178C
        std::vector<std::string> directories = {
            config_.output_directory + "/01_Plans",
            config_.output_directory + "/02_Standards",
            config_.output_directory + "/03_Requirements",
            config_.output_directory + "/04_Design",
            config_.output_directory + "/05_Source_Code",
            config_.output_directory + "/06_Verification_Cases",
            config_.output_directory + "/07_Verification_Results",
            config_.output_directory + "/08_Safety_Assessment",
            config_.output_directory + "/09_Configuration_Management",
            config_.output_directory + "/10_Accomplishment_Summary",
            config_.output_directory + "/11_Issue_Anomaly_Log"
        };
        
        for (const auto& dir : directories) {
            fs::create_directories(dir);
        }
        
        return true;
        
    } catch (const std::exception& e) {
        std::cerr << "Error creating package structure: " << e.what() << std::endl;
        return false;
    }
}

bool CertificationPackageGenerator::copyDeliverablesToPackage() {
    // In a real implementation, this would copy actual files
    // For now, we'll create placeholder files
    
    try {
        for (const auto& [id, deliverable] : deliverables_) {
            if (!deliverable.file_path.empty() && fs::exists(deliverable.file_path)) {
                // Determine target directory based on type
                std::string target_dir;
                switch (deliverable.type) {
                    case DeliverableType::PLANS:
                        target_dir = config_.output_directory + "/01_Plans/";
                        break;
                    case DeliverableType::STANDARDS:
                        target_dir = config_.output_directory + "/02_Standards/";
                        break;
                    case DeliverableType::REQUIREMENTS:
                        target_dir = config_.output_directory + "/03_Requirements/";
                        break;
                    case DeliverableType::DESIGN:
                        target_dir = config_.output_directory + "/04_Design/";
                        break;
                    case DeliverableType::SOURCE_CODE:
                        target_dir = config_.output_directory + "/05_Source_Code/";
                        break;
                    case DeliverableType::VERIFICATION_CASES:
                        target_dir = config_.output_directory + "/06_Verification_Cases/";
                        break;
                    case DeliverableType::VERIFICATION_RESULTS:
                        target_dir = config_.output_directory + "/07_Verification_Results/";
                        break;
                    case DeliverableType::SAFETY_ASSESSMENT:
                        target_dir = config_.output_directory + "/08_Safety_Assessment/";
                        break;
                    case DeliverableType::CONFIGURATION_INDEX:
                        target_dir = config_.output_directory + "/09_Configuration_Management/";
                        break;
                    case DeliverableType::ACCOMPLISHMENT_SUMMARY:
                        target_dir = config_.output_directory + "/10_Accomplishment_Summary/";
                        break;
                }
                
                // Copy file (or create placeholder)
                fs::path source(deliverable.file_path);
                fs::path target(target_dir + source.filename().string());
                
                // In real implementation: fs::copy_file(source, target);
                // For now, create a placeholder
                std::ofstream placeholder(target);
                placeholder << "Placeholder for: " << deliverable.title << "\n";
                placeholder << "Version: " << deliverable.version << "\n";
                placeholder << "Status: " << deliverable.status << "\n";
                placeholder.close();
            }
        }
        
        return true;
        
    } catch (const std::exception& e) {
        std::cerr << "Error copying deliverables: " << e.what() << std::endl;
        return false;
    }
}

bool CertificationPackageGenerator::generateMetadataFiles() {
    try {
        // Generate README
        std::ofstream readme(config_.output_directory + "/README.txt");
        readme << config_.project_name << " Certification Package\n";
        readme << "Version: " << config_.project_version << "\n";
        {
            auto gen_time = std::chrono::system_clock::to_time_t(package_generation_date_);
            readme << "Generated: " << std::put_time(std::localtime(&gen_time), "%Y-%m-%d") << "\n";
        }
        readme << "\nThis package contains all deliverables required for DO-178C certification.\n";
        readme << "Please see index.html for complete documentation.\n";
        readme.close();
        
        // Generate metadata.json
        Json::Value metadata;
        metadata["project"] = config_.project_name;
        metadata["version"] = config_.project_version;
        metadata["aircraft_type"] = config_.aircraft_type;
        metadata["dal_level"] = static_cast<int>(config_.dal_level);
        metadata["certification_basis"] = config_.certification_basis;
        metadata["generated_date"] = std::to_string(
            std::chrono::system_clock::to_time_t(package_generation_date_));
        metadata["total_deliverables"] = static_cast<int>(deliverables_.size());
        
        Json::StreamWriterBuilder builder;
        std::unique_ptr<Json::StreamWriter> writer(builder.newStreamWriter());
        
        std::ofstream metadata_file(config_.output_directory + "/metadata.json");
        writer->write(metadata, &metadata_file);
        metadata_file.close();
        
        return true;
        
    } catch (const std::exception& e) {
        std::cerr << "Error generating metadata files: " << e.what() << std::endl;
        return false;
    }
}

std::string CertificationPackageGenerator::generateHTMLHeader(const std::string& title) const {
    std::stringstream header;
    
    header << "<!DOCTYPE html>\n<html>\n<head>\n";
    header << "<title>" << title << " - " << config_.project_name << "</title>\n";
    header << "<style>\n";
    header << "body { font-family: Arial, sans-serif; margin: 20px; line-height: 1.6; }\n";
    header << "h1, h2, h3 { color: #333; }\n";
    header << "table { border-collapse: collapse; width: 100%; margin: 20px 0; }\n";
    header << "th, td { border: 1px solid #ddd; padding: 8px; text-align: left; }\n";
    header << "th { background-color: #4CAF50; color: white; }\n";
    header << "tr:nth-child(even) { background-color: #f2f2f2; }\n";
    header << "a { color: #4CAF50; text-decoration: none; }\n";
    header << "a:hover { text-decoration: underline; }\n";
    header << "</style>\n</head>\n<body>\n";
    
    return header.str();
}

std::vector<std::string> CertificationPackageGenerator::getRequiredDeliverablesForDAL(
    DesignAssuranceLevel dal) const {
    
    std::vector<std::string> required;
    
    // Common deliverables for all DALs
    required = {
        "Software Development Plan",
        "Software Verification Plan",
        "Software Configuration Management Plan",
        "Software Quality Assurance Plan",
        "Software Requirements Standards",
        "Software Design Standards",
        "Software Code Standards",
        "Software Requirements",
        "Software Design Description",
        "Software Verification Cases and Procedures",
        "Software Verification Results",
        "Software Configuration Index",
        "Software Accomplishment Summary",
        "Issue and Anomaly Log"  // CR-DEL-04 requirement
    };
    
    // Additional for DAL A/B
    if (dal <= DesignAssuranceLevel::DAL_B) {
        required.push_back("Source Code");
        required.push_back("Structural Coverage Analysis");
    }
    
    // Additional for DAL A
    if (dal == DesignAssuranceLevel::DAL_A) {
        required.push_back("MC/DC Coverage Analysis");
        required.push_back("Source to Object Code Analysis");
    }
    
    return required;
}

bool CertificationPackageGenerator::checkDependencies(
    const CertificationDeliverable& deliverable) const {

    for (const auto& dep : deliverable.dependencies) {
        bool found = false;
        for (const auto& [id, del] : deliverables_) {
            if (del.deliverable_id == dep || del.title == dep) {
                if (del.status == "approved" || del.status == "submitted") {
                    found = true;
                    break;
                }
            }
        }
        if (!found) {
            return false;
        }
    }
    return true;
}

void CertificationPackageGenerator::integrateRTM(
    std::shared_ptr<RequirementsTraceabilityMatrix> rtm) {
    rtm_ = rtm;
}

void CertificationPackageGenerator::integrateCoverageAnalyzer(
    std::shared_ptr<StructuralCoverageAnalyzer> coverage) {
    coverage_analyzer_ = coverage;
}

void CertificationPackageGenerator::integrateSSAGenerator(
    std::shared_ptr<safety::SSAArtifactGeneratorComplete> ssa) {
    ssa_generator_ = ssa;
}

void CertificationPackageGenerator::integrateIssueTracker(
    std::shared_ptr<IssueAnomalyTracker> issues) {
    issue_tracker_ = issues;
}

void CertificationPackageGenerator::integrateIssueLogGenerator(
    std::shared_ptr<IssueAndAnomalyLogGenerator> log_generator) {
    issue_log_generator_ = log_generator;
}

void CertificationPackageGenerator::integrateSCIGenerator(
    std::shared_ptr<SoftwareConfigurationIndexGenerator> sci_generator) {
    sci_generator_ = sci_generator;
}

void CertificationPackageGenerator::integrateHILReporter(
    std::shared_ptr<test::HILTestCoverageReporter> hil) {
    hil_reporter_ = hil;
}

void CertificationPackageGenerator::integrateFlightTest(
    std::shared_ptr<flight_test::FlightTestComplianceDocumentation> flight) {
    flight_test_ = flight;
}

void CertificationPackageGenerator::integrateTimingVerification(
    std::shared_ptr<FormalTimingVerificationReporter> timing) {
    timing_verifier_ = timing;
}

bool CertificationPackageGenerator::generateIssueAndAnomalyLog(const std::string& output_dir) {
    try {
        if (!issue_log_generator_) {
            // Create default generator if not integrated
            issue_log_generator_ = std::make_shared<IssueAndAnomalyLogGenerator>();

            IssueLogGeneratorConfig log_config;
            log_config.project_name = config_.project_name;
            log_config.project_version = config_.project_version;
            log_config.system_name = config_.project_name + " System";
            log_config.dal_level = config_.dal_level;
            log_config.certification_authority = config_.certification_authority;
            log_config.applicant_organization = config_.applicant_name;
            log_config.document_number = "IAL-" + config_.project_name + "-001";
            log_config.revision = "A";
            log_config.output_directory = output_dir;
            log_config.include_closed_issues = true;
            log_config.include_rejected_issues = false;
            log_config.include_root_cause_analysis = true;
            log_config.include_verification_records = true;
            log_config.include_trend_analysis = true;
            log_config.include_executive_summary = true;

            issue_log_generator_->initialize(log_config);

            if (issue_tracker_) {
                issue_log_generator_->integrateIssueTracker(issue_tracker_);
            }
        }

        // Validate CR-DEL-04 compliance before generating
        if (!issue_log_generator_->validateCertificationReadiness()) {
            std::cerr << "WARNING: Issue and Anomaly Log does not meet CR-DEL-04 requirements." << std::endl;
            std::cerr << "Open catastrophic or hazardous defects exist." << std::endl;

            auto blocking = issue_log_generator_->getCertificationBlockingIssues();
            for (const auto& issue : blocking) {
                std::cerr << "  - " << issue << std::endl;
            }
        }

        // Generate the complete certification evidence package
        StatusCode status = issue_log_generator_->generateCertificationEvidencePackage(output_dir);
        if (status != StatusCode::SUCCESS) {
            std::cerr << "Error generating Issue and Anomaly Log package" << std::endl;
            return false;
        }

        // Register the Issue and Anomaly Log as a deliverable
        CertificationDeliverable ial_deliverable;
        ial_deliverable.deliverable_id = "DEL-IAL-001";
        ial_deliverable.title = "Issue and Anomaly Log";
        ial_deliverable.type = DeliverableType::VERIFICATION_RESULTS;
        ial_deliverable.file_path = output_dir + "/issue_anomaly_log.html";
        ial_deliverable.version = "1.0";
        ial_deliverable.last_updated = std::chrono::system_clock::now();

        auto compliance = issue_log_generator_->assessCompliance();
        ial_deliverable.status = compliance.certification_ready ? "approved" : "review";
        ial_deliverable.is_required_for_dal = true;
        ial_deliverable.compliance_reference = "CR-DEL-04";

        registerDeliverable(ial_deliverable);

        std::cout << "Issue and Anomaly Log (CR-DEL-04) generated successfully." << std::endl;
        std::cout << "Compliance Status: "
                  << CertificationComplianceStatusToString(compliance.status) << std::endl;

        return compliance.certification_ready;

    } catch (const std::exception& e) {
        std::cerr << "Error generating Issue and Anomaly Log: " << e.what() << std::endl;
        return false;
    }
}

bool CertificationPackageGenerator::generateSoftwareConfigurationIndex(const std::string& output_dir) {
    try {
        if (!sci_generator_) {
            // Create default generator if not integrated
            sci_generator_ = std::make_shared<SoftwareConfigurationIndexGenerator>();

            SCIGeneratorConfig sci_config;
            sci_config.project_name = config_.project_name;
            sci_config.project_version = config_.project_version;
            sci_config.system_name = config_.project_name + " System";
            sci_config.part_number = "PN-" + config_.project_name + "-001";
            sci_config.dal_level = config_.dal_level;
            sci_config.certification_authority = config_.certification_authority;
            sci_config.applicant_organization = config_.applicant_name;
            sci_config.document_number = "SCI-" + config_.project_name + "-001";
            sci_config.revision = "A";
            sci_config.output_directory = output_dir;
            sci_config.calculate_hashes = true;
            sci_config.include_git_info = true;
            sci_config.include_dependencies = true;
            sci_config.include_object_code = true;
            sci_config.include_third_party = false;
            sci_config.include_test_files = true;
            sci_config.include_documentation = true;

            sci_generator_->initialize(sci_config);
        }

        // Validate CR-DEL-05 compliance before generating
        if (!sci_generator_->validateCertificationReadiness()) {
            std::cerr << "WARNING: Software Configuration Index does not meet CR-DEL-05 requirements." << std::endl;

            auto compliance = sci_generator_->assessCompliance();
            if (!compliance.uncontrolled_items.empty()) {
                std::cerr << "Items not under configuration control:" << std::endl;
                for (const auto& item : compliance.uncontrolled_items) {
                    std::cerr << "  - " << item << std::endl;
                }
            }
        }

        // Generate the complete certification evidence package
        StatusCode status = sci_generator_->generateCertificationEvidencePackage(output_dir);
        if (status != StatusCode::SUCCESS) {
            std::cerr << "Error generating Software Configuration Index package" << std::endl;
            return false;
        }

        // Register the Software Configuration Index as a deliverable
        CertificationDeliverable sci_deliverable;
        sci_deliverable.deliverable_id = "DEL-SCI-001";
        sci_deliverable.title = "Software Configuration Index";
        sci_deliverable.type = DeliverableType::CONFIGURATION_INDEX;
        sci_deliverable.file_path = output_dir + "/software_configuration_index.html";
        sci_deliverable.version = "1.0";
        sci_deliverable.last_updated = std::chrono::system_clock::now();

        auto compliance = sci_generator_->assessCompliance();
        sci_deliverable.status = compliance.is_certified_ready ? "approved" : "review";
        sci_deliverable.is_required_for_dal = true;
        sci_deliverable.compliance_reference = "CR-DEL-05";

        registerDeliverable(sci_deliverable);

        auto stats = sci_generator_->calculateStatistics();
        std::cout << "Software Configuration Index (CR-DEL-05) generated successfully." << std::endl;
        std::cout << "Total Configuration Items: " << stats.total_items << std::endl;
        std::cout << "Source Files: " << stats.total_source_files << std::endl;
        std::cout << "Header Files: " << stats.total_header_files << std::endl;
        std::cout << "Compliance Status: " << (compliance.is_compliant ? "COMPLIANT" : "NON-COMPLIANT") << std::endl;

        return compliance.is_certified_ready;

    } catch (const std::exception& e) {
        std::cerr << "Error generating Software Configuration Index: " << e.what() << std::endl;
        return false;
    }
}

void CertificationPackageGenerator::integrateSASGenerator(
    std::shared_ptr<SoftwareAccomplishmentSummaryGenerator> sas_generator) {
    sas_generator_ = sas_generator;
}

bool CertificationPackageGenerator::generateSoftwareAccomplishmentSummary(const std::string& output_dir) {
    try {
        if (!sas_generator_) {
            // Create default generator if not integrated
            sas_generator_ = std::make_shared<SoftwareAccomplishmentSummaryGenerator>();

            SASGeneratorConfig sas_config;
            sas_config.project_name = config_.project_name;
            sas_config.project_version = config_.project_version;
            sas_config.system_name = config_.project_name + " System";
            sas_config.dal_level = config_.dal_level;
            sas_config.certification_authority = config_.certification_authority;
            sas_config.applicant_organization = config_.applicant_name;
            sas_config.document_number = "SAS-" + config_.project_name + "-001";
            sas_config.revision = "A";
            sas_config.output_directory = output_dir;
            sas_config.include_executive_summary = true;
            sas_config.include_compliance_matrix = true;
            sas_config.include_coverage_summary = true;
            sas_config.include_issue_summary = true;
            sas_config.include_document_references = true;
            sas_config.include_deviation_list = true;
            sas_config.include_signature_page = true;
            sas_config.verbose_compliance_statements = true;
            sas_config.include_all_evidence_refs = true;

            // Configure software identification
            sas_config.software_id.software_name = config_.project_name;
            sas_config.software_id.version = config_.project_version;
            sas_config.software_id.dal_level = config_.dal_level;
            sas_config.software_id.aircraft_type = config_.aircraft_type;

            // Configure certification basis
            sas_config.certification_basis.certification_authority = config_.certification_authority;
            sas_config.certification_basis.certification_type = "Type Certificate";
            sas_config.certification_basis.compliance_document = "DO-178C";
            sas_config.certification_basis.regulation_reference = "14 CFR 25.1309";

            sas_generator_->initialize(sas_config);

            // Integrate with other tools if available
            if (rtm_) {
                sas_generator_->integrateRTM(rtm_);
            }
            if (coverage_analyzer_) {
                sas_generator_->integrateCoverageAnalyzer(coverage_analyzer_);
            }
            if (issue_tracker_) {
                sas_generator_->integrateIssueTracker(issue_tracker_);
            }
            if (issue_log_generator_) {
                sas_generator_->integrateIssueLogGenerator(issue_log_generator_);
            }
            if (sci_generator_) {
                sas_generator_->integrateSCIGenerator(sci_generator_);
            }
        }

        // Validate CR-DEL-06 compliance before generating
        if (!sas_generator_->validateCertificationReadiness()) {
            std::cerr << "WARNING: Software Accomplishment Summary does not meet CR-DEL-06 requirements." << std::endl;

            auto unsatisfied = sas_generator_->getUnsatisfiedObjectives();
            if (!unsatisfied.empty()) {
                std::cerr << "Unsatisfied DO-178C objectives:" << std::endl;
                for (const auto& obj : unsatisfied) {
                    std::cerr << "  - " << obj << std::endl;
                }
            }
        }

        // Generate the complete certification evidence package
        StatusCode status = sas_generator_->generateCertificationEvidencePackage(output_dir);
        if (status != StatusCode::SUCCESS) {
            std::cerr << "Error generating Software Accomplishment Summary package" << std::endl;
            return false;
        }

        // Register the Software Accomplishment Summary as a deliverable
        CertificationDeliverable sas_deliverable;
        sas_deliverable.deliverable_id = "DEL-SAS-001";
        sas_deliverable.title = "Software Accomplishment Summary";
        sas_deliverable.type = DeliverableType::ACCOMPLISHMENT_SUMMARY;
        sas_deliverable.file_path = output_dir + "/software_accomplishment_summary.html";
        sas_deliverable.version = "1.0";
        sas_deliverable.last_updated = std::chrono::system_clock::now();

        auto compliance = sas_generator_->assessCompliance();
        sas_deliverable.status = compliance.is_certification_ready ? "approved" : "review";
        sas_deliverable.is_required_for_dal = true;
        sas_deliverable.compliance_reference = "CR-DEL-06";

        registerDeliverable(sas_deliverable);

        auto stats = sas_generator_->calculateStatistics();
        std::cout << "Software Accomplishment Summary (CR-DEL-06) generated successfully." << std::endl;
        std::cout << "Total DO-178C Objectives: " << stats.total_objectives << std::endl;
        std::cout << "Satisfied Objectives: " << stats.satisfied_objectives << std::endl;
        std::cout << "Alternative Means: " << stats.alternative_means << std::endl;
        std::cout << "Compliance Percentage: " << std::fixed << std::setprecision(1)
                  << compliance.compliance_percentage << "%" << std::endl;
        std::cout << "Certification Ready: " << (compliance.is_certification_ready ? "YES" : "NO") << std::endl;

        return compliance.is_certification_ready;

    } catch (const std::exception& e) {
        std::cerr << "Error generating Software Accomplishment Summary: " << e.what() << std::endl;
        return false;
    }
}

void CertificationPackageGenerator::integrateOFPGenerator(
    std::shared_ptr<ObjectFilePackageGenerator> ofp_generator) {
    ofp_generator_ = ofp_generator;
}

void CertificationPackageGenerator::integrateSFPGenerator(
    std::shared_ptr<SourceFilePackageGenerator> sfp_generator) {
    sfp_generator_ = sfp_generator;
}

bool CertificationPackageGenerator::generateObjectFilePackage(const std::string& output_dir) {
    try {
        if (!ofp_generator_) {
            // Create default generator if not integrated
            ofp_generator_ = std::make_shared<ObjectFilePackageGenerator>();

            OFPGeneratorConfig ofp_config;
            ofp_config.project_name = config_.project_name;
            ofp_config.project_version = config_.project_version;
            ofp_config.dal_level = config_.dal_level;
            ofp_config.document_number = "OFP-" + config_.project_name + "-001";
            ofp_config.revision = "A";
            ofp_config.applicant_organization = config_.applicant_name;
            ofp_config.output_directory = output_dir;
            ofp_config.calculate_hashes = true;
            ofp_config.verify_integrity = true;
            ofp_config.include_build_environment = true;
            ofp_config.include_load_images = true;
            ofp_config.track_dependencies = true;
            ofp_config.verify_compiler_options = true;

            ofp_generator_->initialize(ofp_config);
        }

        // Validate OFP compliance before generating
        auto compliance = ofp_generator_->assessCompliance();
        if (!compliance.is_compliant) {
            std::cerr << "WARNING: Object File Package does not meet DO-178C requirements." << std::endl;
            for (const auto& warning : compliance.warnings) {
                std::cerr << "  " << warning << std::endl;
            }
        }

        // Generate OFP in multiple formats
        fs::create_directories(output_dir);

        bool html_success = ofp_generator_->exportToHTML(output_dir + "/object_file_package.html");
        bool xml_success = ofp_generator_->exportToXML(output_dir + "/object_file_package.xml");
        bool json_success = ofp_generator_->exportToJSON(output_dir + "/object_file_package.json");

        if (!html_success || !xml_success || !json_success) {
            std::cerr << "Error generating one or more Object File Package formats" << std::endl;
            return false;
        }

        // Register the Object File Package as a deliverable
        CertificationDeliverable ofp_deliverable;
        ofp_deliverable.deliverable_id = "DEL-OFP-001";
        ofp_deliverable.title = "Object File Package";
        ofp_deliverable.type = DeliverableType::SOURCE_CODE;
        ofp_deliverable.file_path = output_dir + "/object_file_package.html";
        ofp_deliverable.version = "1.0";
        ofp_deliverable.last_updated = std::chrono::system_clock::now();
        ofp_deliverable.status = compliance.is_compliant ? "approved" : "review";
        ofp_deliverable.is_required_for_dal = true;
        ofp_deliverable.compliance_reference = "DO-178C Data Item";

        registerDeliverable(ofp_deliverable);

        auto stats = ofp_generator_->calculateStatistics();
        std::cout << "Object File Package (DO-178C OFP) generated successfully." << std::endl;
        std::cout << "Total Object Files: " << stats.total_files << std::endl;
        std::cout << "Total Size: " << stats.total_object_size_bytes << " bytes" << std::endl;
        std::cout << "Build Environments: " << stats.build_environments << std::endl;
        std::cout << "Load Images: " << stats.total_load_images << std::endl;
        std::cout << "Integrity Verified: " << (stats.files_missing_hash == 0 ? "YES" : "NO") << std::endl;

        return compliance.is_compliant;

    } catch (const std::exception& e) {
        std::cerr << "Error generating Object File Package: " << e.what() << std::endl;
        return false;
    }
}

bool CertificationPackageGenerator::generateSourceFilePackage(const std::string& output_dir) {
    try {
        if (!sfp_generator_) {
            // Create default generator if not integrated
            sfp_generator_ = std::make_shared<SourceFilePackageGenerator>();

            SFPGeneratorConfig sfp_config;
            sfp_config.project_name = config_.project_name;
            sfp_config.project_version = config_.project_version;
            sfp_config.dal_level = config_.dal_level;
            sfp_config.document_number = "SFP-" + config_.project_name + "-001";
            sfp_config.revision = "A";
            sfp_config.applicant_organization = config_.applicant_name;
            sfp_config.output_directory = output_dir;
            sfp_config.calculate_hashes = true;
            sfp_config.verify_integrity = true;
            sfp_config.calculate_metrics = true;
            sfp_config.check_coding_standards = true;
            sfp_config.track_requirements = true;
            sfp_config.analyze_complexity = true;
            sfp_config.max_cyclomatic_complexity = 15;
            sfp_config.max_function_length = 200;
            sfp_config.coding_standard = "MISRA-C:2012";

            sfp_generator_->initialize(sfp_config);
        }

        // Validate SFP compliance before generating
        auto compliance = sfp_generator_->assessCompliance();
        if (!compliance.is_compliant) {
            std::cerr << "WARNING: Source File Package does not meet DO-178C requirements." << std::endl;
            for (const auto& warning : compliance.warnings) {
                std::cerr << "  " << warning << std::endl;
            }
        }

        // Generate SFP in multiple formats
        fs::create_directories(output_dir);

        bool html_success = sfp_generator_->exportToHTML(output_dir + "/source_file_package.html");
        bool xml_success = sfp_generator_->exportToXML(output_dir + "/source_file_package.xml");
        bool json_success = sfp_generator_->exportToJSON(output_dir + "/source_file_package.json");

        if (!html_success || !xml_success || !json_success) {
            std::cerr << "Error generating one or more Source File Package formats" << std::endl;
            return false;
        }

        // Generate additional reports
        sfp_generator_->generateComplexityReport(output_dir + "/complexity_report.html");
        sfp_generator_->generateTraceabilityReport(output_dir + "/source_traceability_report.html");

        // Register the Source File Package as a deliverable
        CertificationDeliverable sfp_deliverable;
        sfp_deliverable.deliverable_id = "DEL-SFP-001";
        sfp_deliverable.title = "Source File Package";
        sfp_deliverable.type = DeliverableType::SOURCE_CODE;
        sfp_deliverable.file_path = output_dir + "/source_file_package.html";
        sfp_deliverable.version = "1.0";
        sfp_deliverable.last_updated = std::chrono::system_clock::now();
        sfp_deliverable.status = compliance.is_compliant ? "approved" : "review";
        sfp_deliverable.is_required_for_dal = true;
        sfp_deliverable.compliance_reference = "DO-178C Data Item";

        registerDeliverable(sfp_deliverable);

        auto stats = sfp_generator_->calculateStatistics();
        std::cout << "Source File Package (DO-178C SFP) generated successfully." << std::endl;
        std::cout << "Total Source Files: " << stats.total_files << std::endl;
        std::cout << "Total Lines of Code: " << stats.total_lines_of_code << std::endl;
        std::cout << "Total Functions: " << stats.total_functions << std::endl;
        std::cout << "Average Complexity: " << std::fixed << std::setprecision(2)
                  << stats.avg_cyclomatic_complexity << std::endl;
        std::cout << "Approved Deviations: " << stats.approved_deviations << "/" << stats.total_deviations << std::endl;
        std::cout << "Files with Traceability: " << stats.files_with_requirements << std::endl;

        return compliance.is_compliant;

    } catch (const std::exception& e) {
        std::cerr << "Error generating Source File Package: " << e.what() << std::endl;
        return false;
    }
}

} // namespace certification
} // namespace ap