#include "flight_test_file_parser.h"
#include "flight_test_data_correlation.h"
#include <gtest/gtest.h>
#include <fstream>
#include <filesystem>
#include <cmath>

using namespace flight_test_correlation;

class FlightTestFileParserTest : public ::testing::Test {
protected:
    void SetUp() override {
        parser_ = std::make_unique<FlightTestFileParser>();

        // Create test data directory
        test_dir_ = std::filesystem::temp_directory_path() / "flight_test_parser_tests";
        std::filesystem::create_directories(test_dir_);
    }

    void TearDown() override {
        // Clean up test directory
        std::filesystem::remove_all(test_dir_);
    }

    // Create a sample CSV flight test file
    std::string createSampleCSVFile(const std::string& filename, int num_rows = 100) {
        std::string filepath = (test_dir_ / filename).string();
        std::ofstream file(filepath);

        // Write header
        file << "timestamp,airspeed_kias,altitude_ft,aoa_deg,pitch_deg,roll_deg,"
             << "yaw_deg,pitch_rate_dps,roll_rate_dps,yaw_rate_dps,"
             << "vertical_speed_fpm,load_factor_g,elevator_deg,aileron_deg,rudder_deg,"
             << "fep_active,sps_active,stick_shaker_active,stick_pusher_active,"
             << "oat_celsius,turbulence_level,fcc_cycle_time_ms,fep_response_time_ms\n";

        // Write data rows at 50 Hz
        double dt = 0.02;  // 50 Hz
        for (int i = 0; i < num_rows; ++i) {
            double t = i * dt;
            double phase = 2.0 * M_PI * 0.1 * t;

            file << std::fixed << std::setprecision(4)
                 << t << ","                                    // timestamp
                 << (250.0 + 10.0 * std::sin(phase)) << ","    // airspeed
                 << (10000.0 + 50.0 * std::cos(phase)) << ","  // altitude
                 << (5.0 + 2.0 * std::sin(phase * 2)) << ","   // aoa
                 << (3.0 + 2.0 * std::sin(phase)) << ","       // pitch
                 << (0.0 + 5.0 * std::sin(phase * 1.5)) << "," // roll
                 << "0.0,"                                      // yaw
                 << (2.0 * std::cos(phase)) << ","             // pitch rate
                 << (3.0 * std::cos(phase * 1.5)) << ","       // roll rate
                 << "0.5,"                                      // yaw rate
                 << (100.0 * std::sin(phase)) << ","           // vertical speed
                 << (1.0 + 0.1 * std::sin(phase * 3)) << ","   // load factor
                 << (-2.0 + 1.0 * std::sin(phase)) << ","      // elevator
                 << (1.0 * std::sin(phase * 1.5)) << ","       // aileron
                 << "0.0,"                                      // rudder
                 << "0,"                                        // fep_active
                 << "0,"                                        // sps_active
                 << "0,"                                        // stick_shaker
                 << "0,"                                        // stick_pusher
                 << "-5.0,"                                     // temperature
                 << "0.2,"                                      // turbulence
                 << "18.5,"                                     // fcc_cycle_time
                 << "145.0\n";                                  // fep_response_time
        }

        file.close();
        return filepath;
    }

    // Create a CSV file with protection system activation
    std::string createProtectionActivationCSV(const std::string& filename) {
        std::string filepath = (test_dir_ / filename).string();
        std::ofstream file(filepath);

        file << "timestamp,airspeed_kias,altitude_ft,aoa_deg,pitch_deg,roll_deg,"
             << "fep_active,sps_active,stick_shaker_active,stick_pusher_active,"
             << "fep_response_time_ms,sps_response_time_ms\n";

        double dt = 0.02;
        for (int i = 0; i <= 200; ++i) {
            double t = i * dt;

            // Simulate approaching stall
            double aoa = 5.0 + (t / 4.0) * 10.0;  // Increasing AoA
            aoa = std::min(aoa, 18.0);

            bool fep_active = aoa > 12.0;
            bool sps_active = aoa > 14.0;
            bool stick_shaker = aoa >= 15.0;
            bool stick_pusher = aoa > 17.0;

            double airspeed = 250.0 - (t / 4.0) * 50.0;  // Decreasing airspeed
            airspeed = std::max(airspeed, 120.0);

            file << std::fixed << std::setprecision(4)
                 << t << ","
                 << airspeed << ","
                 << "10000.0,"
                 << aoa << ","
                 << (aoa / 3.0) << ","
                 << "0.0,"
                 << (fep_active ? "1" : "0") << ","
                 << (sps_active ? "1" : "0") << ","
                 << (stick_shaker ? "1" : "0") << ","
                 << (stick_pusher ? "1" : "0") << ","
                 << (fep_active ? "165.0" : "0.0") << ","
                 << (sps_active ? "890.0" : "0.0") << "\n";
        }

        file.close();
        return filepath;
    }

    // Create an ARINC 717 decoded CSV file
    std::string createARINC717DecodedCSV(const std::string& filename) {
        std::string filepath = (test_dir_ / filename).string();
        std::ofstream file(filepath);

        // ARINC 717 standard column names
        file << "elapsed_time,computed_airspeed,baro_corrected_altitude,"
             << "angle_of_attack_1,pitch_attitude,roll_attitude,magnetic_heading,"
             << "pitch_rate,roll_rate,yaw_rate,vertical_speed,normal_acceleration,"
             << "elevator_position,aileron_position_left,rudder_position,"
             << "stick_shaker,stick_pusher\n";

        double dt = 1.0 / 64.0;  // 64 Hz ARINC 717 base rate
        for (int i = 0; i < 320; ++i) {  // 5 seconds of data
            double t = i * dt;
            double phase = 2.0 * M_PI * 0.2 * t;

            file << std::fixed << std::setprecision(6)
                 << t << ","
                 << (220.0 + 5.0 * std::sin(phase)) << ","
                 << (35000.0 + 100.0 * std::cos(phase)) << ","
                 << (4.0 + 1.5 * std::sin(phase)) << ","
                 << (2.0 + 1.0 * std::sin(phase)) << ","
                 << (0.0 + 3.0 * std::sin(phase * 0.5)) << ","
                 << "270.0,"
                 << (1.0 * std::cos(phase)) << ","
                 << (1.5 * std::cos(phase * 0.5)) << ","
                 << "0.2,"
                 << (50.0 * std::sin(phase)) << ","
                 << (1.0 + 0.05 * std::sin(phase * 2)) << ","
                 << (-1.0 + 0.5 * std::sin(phase)) << ","
                 << (0.5 * std::sin(phase * 0.5)) << ","
                 << "0.0,"
                 << "0,"
                 << "0\n";
        }

        file.close();
        return filepath;
    }

    // Create a CSV with metadata comments
    std::string createCSVWithMetadata(const std::string& filename) {
        std::string filepath = (test_dir_ / filename).string();
        std::ofstream file(filepath);

        // Metadata comments
        file << "# Flight Test Data Export\n";
        file << "# Aircraft: TESTREG01\n";
        file << "# Flight: FLT-2024-001\n";
        file << "# Campaign: CERT-FCC-2024\n";
        file << "# Pilot: Flight Crew A\n";
        file << "# Date: 2024-03-15\n";
        file << "timestamp,airspeed_kias,altitude_ft,aoa_deg,pitch_deg,roll_deg\n";

        for (int i = 0; i < 50; ++i) {
            double t = i * 0.02;
            file << t << ",250.0,10000.0,5.0,3.0,0.0\n";
        }

        file.close();
        return filepath;
    }

    // Create a binary DAT file (simplified ARINC 717 format)
    std::string createSampleDATFile(const std::string& filename, int num_frames = 100) {
        std::string filepath = (test_dir_ / filename).string();
        std::ofstream file(filepath, std::ios::binary);

        // Create simplified ARINC 717 frames
        const size_t FRAME_SIZE = 64;

        for (int i = 0; i < num_frames; ++i) {
            std::vector<uint8_t> frame(FRAME_SIZE, 0);

            // Set sync word (0x247)
            frame[0] = 0x24;
            frame[1] = 0x70;

            // Set some sample data values
            // These are simplified; actual ARINC 717 has specific word positions
            int16_t airspeed = static_cast<int16_t>((250.0 + i * 0.1) * 2);  // 0.5 kt LSB
            frame[10] = (airspeed >> 8) & 0xFF;
            frame[11] = airspeed & 0xFF;

            int16_t altitude = static_cast<int16_t>(10000.0 / 4);  // 4 ft LSB
            frame[12] = (altitude >> 8) & 0xFF;
            frame[13] = altitude & 0xFF;

            file.write(reinterpret_cast<char*>(frame.data()), FRAME_SIZE);
        }

        file.close();
        return filepath;
    }

    std::unique_ptr<FlightTestFileParser> parser_;
    std::filesystem::path test_dir_;
};

// Test 1: Basic CSV parsing
TEST_F(FlightTestFileParserTest, BasicCSVParsing) {
    std::string filepath = createSampleCSVFile("basic_test.csv", 100);

    ParseResult result = parser_->parseCSV(filepath, TestScenarioType::FCC_LATENCY);

    EXPECT_TRUE(result.success);
    EXPECT_EQ(result.valid_rows, 100);
    EXPECT_EQ(result.invalid_rows, 0);
    EXPECT_GT(result.data_completeness_percent, 99.0);
    EXPECT_NEAR(result.sample_rate_hz, 50.0, 1.0);  // 50 Hz expected
}

// Test 2: Data validation
TEST_F(FlightTestFileParserTest, DataValidation) {
    std::string filepath = createSampleCSVFile("validation_test.csv", 500);

    ParseResult parse_result = parser_->parseCSV(filepath, TestScenarioType::FCC_LATENCY);
    ASSERT_TRUE(parse_result.success);

    auto validation = parser_->validateData(parse_result.data);

    EXPECT_TRUE(validation.valid);
    EXPECT_TRUE(validation.timing_valid);
    EXPECT_TRUE(validation.range_valid);
    EXPECT_TRUE(validation.continuity_valid);
    EXPECT_TRUE(validation.meets_50hz_requirement);
    EXPECT_NEAR(validation.measured_sample_rate_hz, 50.0, 2.0);
    EXPECT_LT(validation.max_sample_interval_ms, 25.0);  // Should be ~20ms
}

// Test 3: Timestamp normalization
TEST_F(FlightTestFileParserTest, TimestampNormalization) {
    std::string filepath = createSampleCSVFile("timestamp_test.csv", 50);

    FileParserConfig config;
    config.normalize_timestamps = true;
    parser_->setConfig(config);

    ParseResult result = parser_->parseCSV(filepath, TestScenarioType::FCC_LATENCY);

    ASSERT_TRUE(result.success);
    EXPECT_NEAR(result.data.data_points.front().timestamp_sec, 0.0, 0.001);
}

// Test 4: ARINC 717 decoded CSV parsing
TEST_F(FlightTestFileParserTest, ARINC717DecodedParsing) {
    std::string filepath = createARINC717DecodedCSV("arinc717_test.csv");

    // Set ARINC 717 column mapping
    parser_->setColumnMapping(CSVColumnMapping::createARINC717Mapping());

    ParseResult result = parser_->parseCSV(filepath, TestScenarioType::FCC_LATENCY);

    ASSERT_TRUE(result.success);
    EXPECT_GT(result.valid_rows, 0);
    EXPECT_NEAR(result.sample_rate_hz, 64.0, 2.0);  // 64 Hz ARINC 717

    // Verify data was mapped correctly
    ASSERT_FALSE(result.data.data_points.empty());
    const auto& first_point = result.data.data_points.front();
    EXPECT_GT(first_point.state.airspeed_kias, 200.0);
    EXPECT_GT(first_point.state.altitude_ft, 30000.0);
}

// Test 5: Protection system activation detection
TEST_F(FlightTestFileParserTest, ProtectionSystemDetection) {
    std::string filepath = createProtectionActivationCSV("protection_test.csv");

    ParseResult result = parser_->parseCSV(filepath, TestScenarioType::SPS_WARNING_ACTIVATION);

    ASSERT_TRUE(result.success);

    // Find points where protection systems were active
    int fep_active_count = 0;
    int sps_active_count = 0;
    int stick_shaker_count = 0;

    for (const auto& point : result.data.data_points) {
        if (point.state.fep_active) fep_active_count++;
        if (point.state.sps_active) sps_active_count++;
        if (point.state.stick_shaker_active) stick_shaker_count++;
    }

    EXPECT_GT(fep_active_count, 0);
    EXPECT_GT(sps_active_count, 0);
    EXPECT_GT(stick_shaker_count, 0);
}

// Test 6: Timing metrics extraction
TEST_F(FlightTestFileParserTest, TimingMetricsExtraction) {
    std::string filepath = createSampleCSVFile("timing_test.csv", 100);

    ParseResult result = parser_->parseCSV(filepath, TestScenarioType::FCC_LATENCY);

    ASSERT_TRUE(result.success);

    // Verify timing metrics were extracted
    bool found_fcc_cycle = false;
    bool found_fep_response = false;

    for (const auto& point : result.data.data_points) {
        if (point.metrics.count("fcc_cycle_time_ms") > 0) {
            found_fcc_cycle = true;
            EXPECT_LT(point.metrics.at("fcc_cycle_time_ms"), 20.0);  // PR-FCC-01
        }
        if (point.metrics.count("fep_response_time_ms") > 0) {
            found_fep_response = true;
            EXPECT_LT(point.metrics.at("fep_response_time_ms"), 200.0);  // PR-FEP-01
        }
    }

    EXPECT_TRUE(found_fcc_cycle);
    EXPECT_TRUE(found_fep_response);
}

// Test 7: File format detection
TEST_F(FlightTestFileParserTest, FormatDetection) {
    std::string csv_file = createSampleCSVFile("detect_csv.csv", 10);
    std::string dat_file = createSampleDATFile("detect_dat.dat", 10);

    FlightDataFileFormat csv_format = parser_->detectFormat(csv_file);
    FlightDataFileFormat dat_format = parser_->detectFormat(dat_file);

    EXPECT_EQ(csv_format, FlightDataFileFormat::CSV_STANDARD);
    EXPECT_EQ(dat_format, FlightDataFileFormat::DAT_ARINC_717);
}

// Test 8: Metadata extraction
TEST_F(FlightTestFileParserTest, MetadataExtraction) {
    std::string filepath = createCSVWithMetadata("metadata_test.csv");

    auto metadata = parser_->extractMetadata(filepath);

    EXPECT_EQ(metadata.filename, "metadata_test.csv");
    EXPECT_EQ(metadata.aircraft_registration, "TESTREG01");
    EXPECT_EQ(metadata.flight_number, "FLT-2024-001");
    EXPECT_EQ(metadata.test_campaign_id, "CERT-FCC-2024");
    EXPECT_GT(metadata.file_size_bytes, 0);
    EXPECT_FALSE(metadata.sha256_hash.empty());
}

// Test 9: Chain of custody hash
TEST_F(FlightTestFileParserTest, ChainOfCustodyHash) {
    std::string filepath = createSampleCSVFile("hash_test.csv", 50);

    FileParserConfig config;
    config.compute_chain_of_custody_hash = true;
    parser_->setConfig(config);

    ParseResult result = parser_->parseFile(filepath, TestScenarioType::FCC_LATENCY);

    EXPECT_TRUE(result.success);
    EXPECT_FALSE(result.chain_of_custody_hash.empty());
    EXPECT_EQ(result.chain_of_custody_hash.length(), 64);  // SHA-256 hex length
}

// Test 10: DAT file parsing
TEST_F(FlightTestFileParserTest, DATFileParsing) {
    std::string filepath = createSampleDATFile("binary_test.dat", 100);

    ParseResult result = parser_->parseDAT(filepath, TestScenarioType::FCC_LATENCY);

    EXPECT_TRUE(result.success);
    EXPECT_GT(result.valid_rows, 0);
}

// Test 11: Batch file parsing
TEST_F(FlightTestFileParserTest, BatchParsing) {
    // Create multiple test files
    std::vector<std::string> files;
    std::vector<TestScenarioType> scenarios;

    files.push_back(createSampleCSVFile("batch_1.csv", 50));
    scenarios.push_back(TestScenarioType::FCC_LATENCY);

    files.push_back(createSampleCSVFile("batch_2.csv", 50));
    scenarios.push_back(TestScenarioType::FEP_INTERVENTION);

    files.push_back(createProtectionActivationCSV("batch_3.csv"));
    scenarios.push_back(TestScenarioType::SPS_WARNING_ACTIVATION);

    auto results = parser_->parseBatch(files, scenarios);

    ASSERT_EQ(results.size(), 3);
    for (const auto& result : results) {
        EXPECT_TRUE(result.success);
        EXPECT_GT(result.valid_rows, 0);
    }
}

// Test 12: CSV string parsing
TEST_F(FlightTestFileParserTest, CSVStringParsing) {
    std::string csv_data =
        "timestamp,airspeed_kias,altitude_ft,aoa_deg,pitch_deg,roll_deg\n"
        "0.0,250.0,10000.0,5.0,3.0,0.0\n"
        "0.02,251.0,10001.0,5.1,3.1,0.1\n"
        "0.04,252.0,10002.0,5.2,3.2,0.2\n";

    ParseResult result = parser_->parseCSVString(csv_data, TestScenarioType::FCC_LATENCY);

    EXPECT_TRUE(result.success);
    EXPECT_EQ(result.valid_rows, 3);
    EXPECT_NEAR(result.data.data_points[0].state.airspeed_kias, 250.0, 0.1);
}

// Test 13: Flight phase detection
TEST_F(FlightTestFileParserTest, FlightPhaseDetection) {
    std::string filepath = createSampleCSVFile("phase_test.csv", 100);

    ParseResult result = parser_->parseCSV(filepath, TestScenarioType::FCC_LATENCY);

    ASSERT_TRUE(result.success);

    // At high altitude cruise conditions, should detect CRUISE phase
    EXPECT_EQ(result.data.primary_phase, FlightPhase::CRUISE);
}

// Test 14: Invalid data handling
TEST_F(FlightTestFileParserTest, InvalidDataHandling) {
    std::string filepath = (test_dir_ / "invalid_test.csv").string();
    std::ofstream file(filepath);

    file << "timestamp,airspeed_kias,altitude_ft,aoa_deg\n";
    file << "0.0,250.0,10000.0,5.0\n";        // Valid
    file << "0.02,NaN,10001.0,5.1\n";          // Invalid airspeed
    file << "0.04,252.0,10002.0,50.0\n";       // Invalid AoA (out of range)
    file << "0.06,253.0,10003.0,5.3\n";        // Valid
    file << "invalid_row\n";                    // Completely invalid
    file << "0.08,254.0,10004.0,5.4\n";        // Valid
    file.close();

    FileParserConfig config;
    config.skip_invalid_rows = true;
    config.validate_ranges = true;
    config.max_aoa_deg = 30.0;
    parser_->setConfig(config);

    ParseResult result = parser_->parseCSV(filepath, TestScenarioType::FCC_LATENCY);

    EXPECT_TRUE(result.success);
    EXPECT_GT(result.valid_rows, 0);
    EXPECT_GT(result.invalid_rows, 0);
}

// Test 15: Empty file handling
TEST_F(FlightTestFileParserTest, EmptyFileHandling) {
    std::string filepath = (test_dir_ / "empty_test.csv").string();
    std::ofstream file(filepath);
    file << "timestamp,airspeed_kias,altitude_ft\n";  // Header only
    file.close();

    ParseResult result = parser_->parseCSV(filepath, TestScenarioType::FCC_LATENCY);

    EXPECT_FALSE(result.success);
    EXPECT_EQ(result.valid_rows, 0);
}

// Test 16: File not found handling
TEST_F(FlightTestFileParserTest, FileNotFoundHandling) {
    ParseResult result = parser_->parseFile(
        "/nonexistent/path/file.csv",
        TestScenarioType::FCC_LATENCY);

    EXPECT_FALSE(result.success);
    EXPECT_FALSE(result.error_message.empty());
}

// Test 17: Progress callback
TEST_F(FlightTestFileParserTest, ProgressCallback) {
    std::string filepath = createSampleCSVFile("progress_test.csv", 5000);

    std::vector<double> progress_values;
    auto callback = [&progress_values](double percent, uint64_t rows, const std::string& msg) {
        progress_values.push_back(percent);
    };

    ParseResult result = parser_->parseCSV(filepath, TestScenarioType::FCC_LATENCY, callback);

    EXPECT_TRUE(result.success);
    EXPECT_GT(progress_values.size(), 0);
    // Last progress should be 100%
    EXPECT_NEAR(progress_values.back(), 100.0, 1.0);
}

// Test 18: Correlation engine file import
TEST_F(FlightTestFileParserTest, CorrelationEngineImport) {
    std::string hil_file = createSampleCSVFile("hil_test.csv", 100);
    std::string flight_file = createSampleCSVFile("flight_test.csv", 100);

    FlightTestDataCorrelationEngine engine;

    auto hil_result = engine.importHILTestCSV(hil_file, TestScenarioType::FEP_INTERVENTION);
    auto flight_result = engine.importFlightTestCSV(flight_file, TestScenarioType::FEP_INTERVENTION);

    EXPECT_TRUE(hil_result.success);
    EXPECT_TRUE(flight_result.success);
    EXPECT_GT(hil_result.rows_imported, 0);
    EXPECT_GT(flight_result.rows_imported, 0);

    // Verify data was loaded
    auto hil_data = engine.getHILTestData();
    auto flight_data = engine.getFlightTestData();

    EXPECT_EQ(hil_data.size(), 1);
    EXPECT_EQ(flight_data.size(), 1);
}

TEST_F(FlightTestFileParserTest, RecordedFlightRequirementVerification) {
    const std::string filepath = (test_dir_ / "recorded_requirement_data.csv").string();
    std::ofstream file(filepath);
    file << "# actual_flight_recording: true\n";
    file << "# Aircraft: TESTREG02\n";
    file << "# Flight: CAMPAIGN_FLIGHT_07\n";
    file << "# Recorder: FDR_UNIT_02\n";
    file << "# Reference Instrument: REF_INS_02\n";
    file << "timestamp,airspeed_kias,altitude_ft,aoa_deg,pitch_deg,roll_deg,"
         << "reference_airspeed_kias,reference_altitude_ft,reference_pitch_deg,"
         << "reference_roll_deg,reference_instrument_valid,"
         << "fep_active,sps_active,stick_shaker_active,stick_pusher_active,"
         << "vmo_kias,stall_aoa_deg,stall_speed_kias,speed_margin_knots\n";

    for (int sample = 0; sample <= 250; ++sample) {
        const double time = sample * 0.02;
        const double aoa = 5.0 + 10.0 * time / 5.0;
        const double airspeed = 180.0 - 40.0 * time / 5.0;
        const bool warning = time >= 1.0;
        file << time << "," << airspeed << ",10000.0," << aoa << ",3.0,0.0,"
             << airspeed + 0.5 << ",10020.0,3.2,0.2,1,"
             << (warning ? 1 : 0) << "," << (warning ? 1 : 0) << ","
             << (warning ? 1 : 0) << ",0,350.0,15.0,140.0,40.0\n";
    }
    file.close();

    FlightTestDataCorrelationEngine engine;
    const auto import_result = engine.importFlightTestCSV(
        filepath, TestScenarioType::SPS_WARNING_ACTIVATION);

    ASSERT_TRUE(import_result.success);
    EXPECT_EQ(import_result.aircraft_registration, "TESTREG02");
    EXPECT_EQ(import_result.flight_number, "CAMPAIGN_FLIGHT_07");
    EXPECT_EQ(import_result.reference_instrument_identifier, "REF_INS_02");
    EXPECT_TRUE(import_result.actual_flight_recording);
    EXPECT_TRUE(import_result.provenance_complete);
    EXPECT_FALSE(import_result.chain_of_custody_hash.empty());

    const auto verification = engine.verifyFlightTestRequirements(
        import_result.test_id);
    ASSERT_EQ(verification.size(), 3U);
    for (const auto& item : verification) {
        EXPECT_TRUE(item.evaluated) << item.requirement_id;
        EXPECT_TRUE(item.passed) << item.requirement_id << ": " << item.details;
    }
}

// Test 19: Directory batch import
TEST_F(FlightTestFileParserTest, DirectoryImport) {
    // Create multiple files in test directory
    createSampleCSVFile("test_1.csv", 50);
    createSampleCSVFile("test_2.csv", 50);
    createSampleCSVFile("test_3.csv", 50);

    FlightTestDataCorrelationEngine engine;

    auto results = engine.importFlightTestDirectory(
        test_dir_.string(),
        TestScenarioType::FCC_LATENCY);

    EXPECT_GE(results.size(), 3);

    int successful = 0;
    for (const auto& result : results) {
        if (result.success) successful++;
    }
    EXPECT_GE(successful, 3);
}

// Test 20: Data validation through correlation engine
TEST_F(FlightTestFileParserTest, CorrelationEngineValidation) {
    std::string filepath = createSampleCSVFile("validate_test.csv", 500);

    FlightTestDataCorrelationEngine engine;
    auto import_result = engine.importFlightTestCSV(filepath, TestScenarioType::FCC_LATENCY);

    ASSERT_TRUE(import_result.success);

    auto validation = engine.validateImportedData(import_result.test_id);

    EXPECT_TRUE(validation.valid);
    EXPECT_TRUE(validation.timing_valid);
    EXPECT_TRUE(validation.meets_50hz_requirement);
    EXPECT_NEAR(validation.measured_sample_rate_hz, 50.0, 2.0);
}

// Test 21: Certification evidence generation
TEST_F(FlightTestFileParserTest, CertificationEvidenceGeneration) {
    std::string filepath = createSampleCSVFile("cert_test.csv", 100);

    ParseResult result = parser_->parseCSV(filepath, TestScenarioType::FCC_LATENCY);
    ASSERT_TRUE(result.success);

    std::string output_path = (test_dir_ / "cert_evidence.md").string();
    std::vector<ParseResult> results = {result};

    ap::StatusCode status = parser_->generateCertificationEvidence(results, output_path);

    EXPECT_EQ(status, ap::StatusCode::OK);
    EXPECT_TRUE(std::filesystem::exists(output_path));

    // Verify file contents
    std::ifstream evidence_file(output_path);
    std::string content((std::istreambuf_iterator<char>(evidence_file)),
                        std::istreambuf_iterator<char>());

    EXPECT_TRUE(content.find("Flight Test Data Certification Evidence") != std::string::npos);
    EXPECT_TRUE(content.find("VR-FCC-01") != std::string::npos);
    EXPECT_TRUE(content.find("CR-PT-03") != std::string::npos);
}

// Test 22: Custom column mapping
TEST_F(FlightTestFileParserTest, CustomColumnMapping) {
    // Create file with non-standard column names
    std::string filepath = (test_dir_ / "custom_columns.csv").string();
    std::ofstream file(filepath);
    file << "time,ias,alt,alpha,theta,phi\n";
    for (int i = 0; i < 50; ++i) {
        double t = i * 0.02;
        file << t << ",250.0,10000.0,5.0,3.0,0.0\n";
    }
    file.close();

    // Set custom column mapping
    CSVColumnMapping mapping;
    mapping.timestamp_column = "time";
    mapping.airspeed_column = "ias";
    mapping.altitude_column = "alt";
    mapping.aoa_column = "alpha";
    mapping.pitch_column = "theta";
    mapping.roll_column = "phi";
    parser_->setColumnMapping(mapping);

    ParseResult result = parser_->parseCSV(filepath, TestScenarioType::FCC_LATENCY);

    EXPECT_TRUE(result.success);
    EXPECT_EQ(result.valid_rows, 50);
    EXPECT_NEAR(result.data.data_points[0].state.airspeed_kias, 250.0, 0.1);
}

// Test 23: FDR frame conversion
TEST_F(FlightTestFileParserTest, FDRFrameConversion) {
    // Create mock FDR frames
    std::vector<ap::flight_test::FDRDataFrame> frames;

    for (int i = 0; i < 100; ++i) {
        ap::flight_test::FDRDataFrame frame;
        frame.frame_number = i;
        frame.elapsed_time_sec = i * 0.02;
        frame.frame_valid = true;

        ap::flight_test::FDRParameterValue airspeed_param;
        airspeed_param.parameter_name = "computed_airspeed";
        airspeed_param.value = 250.0 + i * 0.1;
        airspeed_param.is_valid = true;
        frame.parameters.push_back(airspeed_param);

        ap::flight_test::FDRParameterValue altitude_param;
        altitude_param.parameter_name = "baro_corrected_altitude";
        altitude_param.value = 10000.0;
        altitude_param.is_valid = true;
        frame.parameters.push_back(altitude_param);

        frames.push_back(frame);
    }

    TestDataTimeSeries series = parser_->convertFDRFrames(
        frames, "FDR_TEST_001", TestScenarioType::FCC_LATENCY);

    EXPECT_EQ(series.test_id, "FDR_TEST_001");
    EXPECT_EQ(series.scenario_type, TestScenarioType::FCC_LATENCY);
    EXPECT_EQ(series.data_points.size(), 100);
    EXPECT_NEAR(series.data_points[0].state.airspeed_kias, 250.0, 0.5);
}

// Test 24: Telemetry frame conversion
TEST_F(FlightTestFileParserTest, TelemetryFrameConversion) {
    // Create mock telemetry frames
    std::vector<ap::flight_test::TelemetryFrame> frames;

    for (int i = 0; i < 100; ++i) {
        ap::flight_test::TelemetryFrame frame;
        frame.frame_id = i;
        frame.elapsed_time_sec = i * 0.02;
        frame.frame_valid = true;

        frame.flight_data.airspeed_kias = 250.0 + i * 0.1;
        frame.flight_data.altitude_ft = 10000.0;
        frame.flight_data.angle_of_attack_deg = 5.0;
        frame.attitude.pitch_deg = 3.0;
        frame.attitude.roll_deg = 0.0;
        frame.accelerations.load_factor = 1.0;

        frame.protection.fep_active = false;
        frame.protection.sps_active = false;
        frame.protection.stick_shaker_active = false;

        frame.timing.fcc_cycle_time_ms = 18.5;
        frame.timing.fep_response_time_ms = 145.0;

        frames.push_back(frame);
    }

    TestDataTimeSeries series = parser_->convertTelemetryFrames(
        frames, "TLM_TEST_001", TestScenarioType::FCC_LATENCY);

    EXPECT_EQ(series.test_id, "TLM_TEST_001");
    EXPECT_EQ(series.data_points.size(), 100);
    EXPECT_NEAR(series.data_points[0].state.airspeed_kias, 250.0, 0.5);
    EXPECT_GT(series.data_points[0].metrics.count("fcc_cycle_time_ms"), 0);
}

// Test 25: Sample rate requirement validation (PR-FCC-01)
TEST_F(FlightTestFileParserTest, SampleRateRequirement) {
    // Create file with insufficient sample rate (25 Hz instead of 50 Hz)
    std::string filepath = (test_dir_ / "slow_rate.csv").string();
    std::ofstream file(filepath);
    file << "timestamp,airspeed_kias,altitude_ft\n";
    for (int i = 0; i < 100; ++i) {
        double t = i * 0.04;  // 25 Hz
        file << t << ",250.0,10000.0\n";
    }
    file.close();

    ParseResult result = parser_->parseCSV(filepath, TestScenarioType::FCC_LATENCY);
    ASSERT_TRUE(result.success);

    auto validation = parser_->validateData(result.data);

    EXPECT_FALSE(validation.meets_50hz_requirement);
    EXPECT_NEAR(validation.measured_sample_rate_hz, 25.0, 2.0);
}

TEST_F(FlightTestFileParserTest, RejectsNonIncreasingTimestamps) {
    TestDataTimeSeries data;
    for (int index = 0; index < 3; ++index) {
        GenericTestDataPoint point;
        point.timestamp_sec = index == 2 ? 0.02 : index * 0.02;
        point.state.timestamp_sec = point.timestamp_sec;
        point.state.airspeed_kias = 250.0;
        point.state.altitude_ft = 10000.0;
        data.data_points.push_back(point);
    }
    data.test_duration_sec = 0.02;

    const auto validation = parser_->validateData(data);

    EXPECT_FALSE(validation.continuity_valid);
    EXPECT_FALSE(validation.valid);
    EXPECT_FALSE(validation.timing_valid);
}

int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
