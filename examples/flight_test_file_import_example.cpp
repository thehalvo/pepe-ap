/**
 * @file flight_test_file_import_example.cpp
 * @brief Example demonstrating real flight test data file import and correlation
 *
 * This example shows how to:
 * 1. Import actual CSV flight test data files
 * 2. Import actual DAT (FDR) flight recorder files
 * 3. Validate imported data against timing requirements
 * 4. Correlate HIL simulation with flight test data
 * 5. Generate certification evidence from real flight data
 *
 * Requirements demonstrated:
 * - VR-FCC-01: Lab and HIL tests with actual flight test correlation
 * - VR-FCC-03: Latency tests with real aircraft timing validation
 * - VR-FCC-05: Requirements traceability from actual flight test data
 * - CR-PT-03: Flight test timing compliance demonstration
 * - CR-DEL-01: Requirements Traceability Matrix with flight test evidence
 */

#include "flight_test_data_correlation.h"
#include "flight_test_file_parser.h"
#include <iostream>
#include <iomanip>

using namespace flight_test_correlation;

void printDivider(const std::string& title) {
    std::cout << "\n" << std::string(60, '=') << "\n";
    std::cout << title << "\n";
    std::cout << std::string(60, '=') << "\n";
}

void demonstrateCSVImport() {
    printDivider("CSV Flight Test Data Import");

    // Create parser with standard configuration
    FlightTestFileParser parser;

    FileParserConfig config;
    config.format = FlightDataFileFormat::CSV_STANDARD;
    config.test_id_prefix = "FLT";
    config.compute_chain_of_custody_hash = true;
    config.normalize_timestamps = true;
    config.expected_sample_rate_hz = 50.0;  // PR-FCC-01 requirement
    parser.setConfig(config);

    // Note: Replace with actual flight test data file path
    std::string csv_path = "/path/to/flight_test_data.csv";

    std::cout << "Attempting to parse: " << csv_path << "\n";

    // Extract metadata first
    auto metadata = parser.extractMetadata(csv_path);
    if (!metadata.filename.empty()) {
        std::cout << "\nFile Metadata:\n";
        std::cout << "  Filename: " << metadata.filename << "\n";
        std::cout << "  Aircraft: " << metadata.aircraft_registration << "\n";
        std::cout << "  Flight: " << metadata.flight_number << "\n";
        std::cout << "  Campaign: " << metadata.test_campaign_id << "\n";
        std::cout << "  File Size: " << metadata.file_size_bytes << " bytes\n";
        std::cout << "  SHA-256: " << metadata.sha256_hash << "\n";
    }

    // Parse the file
    ParseResult result = parser.parseCSV(csv_path, TestScenarioType::FCC_LATENCY,
        [](double percent, uint64_t rows, const std::string& msg) {
            std::cout << "\r  Progress: " << std::fixed << std::setprecision(1)
                      << percent << "% (" << rows << " rows) " << msg << std::flush;
        });

    std::cout << "\n\nParse Result:\n";
    std::cout << "  Success: " << (result.success ? "YES" : "NO") << "\n";
    std::cout << "  Test ID: " << result.data.test_id << "\n";
    std::cout << "  Total Rows: " << result.total_rows_processed << "\n";
    std::cout << "  Valid Rows: " << result.valid_rows << "\n";
    std::cout << "  Invalid Rows: " << result.invalid_rows << "\n";
    std::cout << "  Sample Rate: " << std::fixed << std::setprecision(2)
              << result.sample_rate_hz << " Hz\n";
    std::cout << "  Duration: " << result.end_time_sec - result.start_time_sec << " sec\n";
    std::cout << "  Chain of Custody: " << result.chain_of_custody_hash << "\n";

    if (!result.parse_warnings.empty()) {
        std::cout << "\nWarnings:\n";
        for (const auto& warning : result.parse_warnings) {
            std::cout << "  - " << warning << "\n";
        }
    }

    // Validate against timing requirements
    if (result.success) {
        auto validation = parser.validateData(result.data);
        std::cout << "\nData Validation:\n";
        std::cout << "  Valid: " << (validation.valid ? "YES" : "NO") << "\n";
        std::cout << "  Timing Valid: " << (validation.timing_valid ? "YES" : "NO") << "\n";
        std::cout << "  Meets 50Hz Req (PR-FCC-01): "
                  << (validation.meets_50hz_requirement ? "YES" : "NO") << "\n";
        std::cout << "  Measured Rate: " << validation.measured_sample_rate_hz << " Hz\n";
        std::cout << "  Max Interval: " << validation.max_sample_interval_ms << " ms\n";
        std::cout << "  Data Gaps: " << validation.gap_count << "\n";
    }
}

void demonstrateDATImport() {
    printDivider("DAT Flight Recorder Data Import");

    FlightTestFileParser parser;

    FileParserConfig config;
    config.format = FlightDataFileFormat::DAT_ARINC_717;
    config.test_id_prefix = "FDR";
    config.compute_chain_of_custody_hash = true;
    config.expected_sample_rate_hz = 64.0;  // ARINC 717 base rate
    parser.setConfig(config);

    // Note: Replace with actual FDR data file path
    std::string dat_path = "/path/to/flight_data_recorder.dat";

    std::cout << "Attempting to parse: " << dat_path << "\n";

    ParseResult result = parser.parseDAT(dat_path, TestScenarioType::FCC_LATENCY,
        [](double percent, uint64_t rows, const std::string& msg) {
            if (static_cast<int>(percent) % 10 == 0) {
                std::cout << "  Progress: " << std::fixed << std::setprecision(0)
                          << percent << "%\n";
            }
        });

    std::cout << "\nParse Result:\n";
    std::cout << "  Success: " << (result.success ? "YES" : "NO") << "\n";
    std::cout << "  Frames Parsed: " << result.valid_rows << "\n";
}

void demonstrateARINC717DecodedCSV() {
    printDivider("ARINC 717 Decoded CSV Import");

    FlightTestFileParser parser;

    // Use ARINC 717 column mapping
    parser.setColumnMapping(CSVColumnMapping::createARINC717Mapping());

    FileParserConfig config = CSVFormatPresets::getARINC717DecodedConfig();
    parser.setConfig(config);

    // Note: Replace with actual decoded FDR CSV path
    std::string csv_path = "/path/to/arinc717_decoded.csv";

    std::cout << "Using ARINC 717 decoded CSV format\n";
    std::cout << "Column mapping configured for standard FDR parameters\n";

    ParseResult result = parser.parseCSV(csv_path, TestScenarioType::FCC_LATENCY);

    if (result.success) {
        std::cout << "\nParsed " << result.valid_rows << " records at "
                  << result.sample_rate_hz << " Hz\n";
    }
}

void demonstrateCorrelationWithRealData() {
    printDivider("HIL to Flight Test Correlation");

    FlightTestDataCorrelationEngine engine;

    // Import HIL simulation data
    std::string hil_csv = "/path/to/hil_simulation_results.csv";
    auto hil_result = engine.importHILTestCSV(hil_csv, TestScenarioType::FEP_INTERVENTION);

    std::cout << "HIL Import: " << (hil_result.success ? "SUCCESS" : "FAILED") << "\n";
    if (hil_result.success) {
        std::cout << "  Test ID: " << hil_result.test_id << "\n";
        std::cout << "  Rows: " << hil_result.rows_imported << "\n";
    }

    // Import actual flight test data
    std::string flight_csv = "/path/to/flight_test_results.csv";
    auto flight_result = engine.importFlightTestCSV(flight_csv, TestScenarioType::FEP_INTERVENTION);

    std::cout << "Flight Test Import: " << (flight_result.success ? "SUCCESS" : "FAILED") << "\n";
    if (flight_result.success) {
        std::cout << "  Test ID: " << flight_result.test_id << "\n";
        std::cout << "  Rows: " << flight_result.rows_imported << "\n";
        std::cout << "  Completeness: " << flight_result.data_completeness_percent << "%\n";
    }

    // Find matching scenarios
    if (hil_result.success && flight_result.success) {
        auto matches = engine.findMatchingScenarios(0.7);
        std::cout << "\nFound " << matches.size() << " matching scenarios\n";

        for (const auto& match : matches) {
            std::cout << "\nCorrelating: " << match.hil_test_id
                      << " <-> " << match.flight_test_id << "\n";
            std::cout << "Match Score: " << match.match_score << "\n";

            auto corr_result = engine.correlateScenarios(
                match.hil_test_id, match.flight_test_id);

            std::cout << "Correlation Score: " << corr_result.overall_correlation_score << "\n";
            std::cout << "RMSE (normalized): " << corr_result.overall_rmse_normalized << "\n";
            std::cout << "Suitable for Certification: "
                      << (corr_result.suitable_for_certification_credit ? "YES" : "NO") << "\n";

            // Check timing requirements
            for (const auto& timing : corr_result.timing_validations) {
                std::cout << "  Timing " << timing.timing_requirement << ": "
                          << (timing.meets_requirement ? "PASS" : "FAIL")
                          << " (HIL: " << timing.hil_timing_ms << "ms, "
                          << "Flight: " << timing.flight_timing_ms << "ms)\n";
            }
        }

        // Generate certification report
        auto report = engine.generateCertificationReport();
        std::cout << "\nCertification Report Generated:\n";
        std::cout << "  Report ID: " << report.report_id << "\n";
        std::cout << "  Overall Suitable: "
                  << (report.overall_suitability_for_cert ? "YES" : "NO") << "\n";
        std::cout << "  Scenarios Analyzed: " << report.statistics.total_scenarios_analyzed << "\n";
        std::cout << "  Meeting Criteria: " << report.statistics.scenarios_meeting_criteria << "\n";

        // Export reports
        engine.exportReportToMarkdown(report, "correlation_report.md");
        engine.exportReportToJSON(report, "correlation_report.json");
        std::cout << "\nReports exported to correlation_report.md and correlation_report.json\n";
    }
}

void demonstrateBatchImport() {
    printDivider("Batch Directory Import");

    FlightTestDataCorrelationEngine engine;

    // Import all flight test files from a directory
    std::string flight_test_dir = "/path/to/flight_test_data/";

    auto results = engine.importFlightTestDirectory(
        flight_test_dir, TestScenarioType::FCC_LATENCY);

    std::cout << "Imported " << results.size() << " files:\n";

    int successful = 0;
    uint64_t total_rows = 0;
    for (const auto& result : results) {
        if (result.success) {
            successful++;
            total_rows += result.rows_imported;
            std::cout << "  [OK] " << result.test_id
                      << " (" << result.rows_imported << " rows)\n";
        } else {
            std::cout << "  [FAIL] " << result.error_message << "\n";
        }
    }

    std::cout << "\nSummary: " << successful << "/" << results.size()
              << " successful, " << total_rows << " total rows\n";
}

void demonstrateCertificationEvidence() {
    printDivider("Certification Evidence Generation");

    FlightTestFileParser parser;

    // Parse multiple test files
    std::vector<std::string> test_files = {
        "/path/to/fcc_latency_test.csv",
        "/path/to/fep_intervention_test.csv",
        "/path/to/sps_activation_test.csv"
    };

    std::vector<TestScenarioType> scenarios = {
        TestScenarioType::FCC_LATENCY,
        TestScenarioType::FEP_INTERVENTION,
        TestScenarioType::SPS_WARNING_ACTIVATION
    };

    auto results = parser.parseBatch(test_files, scenarios,
        [](double percent, uint64_t rows, const std::string& msg) {
            std::cout << msg << " (" << percent << "%)\n";
        });

    // Generate certification evidence
    std::string evidence_path = "flight_test_certification_evidence.md";
    auto status = parser.generateCertificationEvidence(results, evidence_path);

    if (status == ap::StatusCode::OK) {
        std::cout << "\nCertification evidence generated: " << evidence_path << "\n";
        std::cout << "This document provides:\n";
        std::cout << "  - Chain of custody hashes for all data files\n";
        std::cout << "  - Data validation results\n";
        std::cout << "  - Requirement traceability (VR-FCC-01, VR-FCC-03, etc.)\n";
        std::cout << "  - Timing compliance evidence (PR-FCC-01)\n";
    }
}

int main() {
    std::cout << "Flight Test Data File Import and Correlation Example\n";
    std::cout << "=====================================================\n";
    std::cout << "\nThis example demonstrates importing actual flight test data\n";
    std::cout << "from CSV and DAT files for DO-178C certification correlation.\n";
    std::cout << "\nNote: Replace file paths with actual flight test data files.\n";

    try {
        // Demonstrate different import capabilities
        demonstrateCSVImport();
        demonstrateDATImport();
        demonstrateARINC717DecodedCSV();
        demonstrateCorrelationWithRealData();
        demonstrateBatchImport();
        demonstrateCertificationEvidence();

        printDivider("Example Complete");
        std::cout << "\nThe flight test file parser supports:\n";
        std::cout << "  - Standard CSV files\n";
        std::cout << "  - EUROCAE ED-112A compliant CSV\n";
        std::cout << "  - ARINC 717 decoded CSV\n";
        std::cout << "  - Telemetry ground station exports\n";
        std::cout << "  - Raw ARINC 717/767 DAT files\n";
        std::cout << "  - Quick Access Recorder (QAR) raw format\n";
        std::cout << "  - IRIG 106 telemetry format\n";
        std::cout << "\nAll data is validated against timing requirements:\n";
        std::cout << "  - PR-FCC-01: 20ms FCC cycle time\n";
        std::cout << "  - PR-SIF-01: 40Hz sensor processing rate\n";
        std::cout << "  - PR-FEP-01: 200ms FEP response time\n";
        std::cout << "  - PR-SP-03: 1s stick pusher response\n";

    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << "\n";
        return 1;
    }

    return 0;
}
