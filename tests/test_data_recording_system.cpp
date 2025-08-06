/**
 * @file test_data_recording_system.cpp
 * @brief Comprehensive tests for data recording system components
 * 
 * Tests cover:
 * - Quick Access Recorder (QAR) interface and functionality
 * - Maintenance data download manager
 * - Wireless data offload manager
 * - Integration between components
 * - Performance and reliability
 */

#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include <chrono>
#include <thread>
#include <fstream>
#include <filesystem>
#include "quick_access_recorder_interface.h"
#include "drivers/quick_access_recorder_sim_driver.h"
#include "maintenance_data_download_manager.h"
#include "wireless_data_offload_manager.h"
#include "flight_data_recorder_interface.h"
#include "maintenance_computer_interface.h"

using namespace avionics;
using namespace avionics::interfaces;
using namespace avionics::drivers;
using namespace avionics::maintenance;
using namespace avionics::wireless;
using namespace std::chrono_literals;

namespace fs = std::filesystem;

/**
 * @brief Test fixture for QAR tests
 */
class QuickAccessRecorderTest : public ::testing::Test {
protected:
    void SetUp() override {
        qar_ = std::make_unique<QuickAccessRecorderSimDriver>();
        ASSERT_TRUE(qar_->initialize({}));
    }

    void TearDown() override {
        qar_->shutdown();
    }

    std::unique_ptr<QuickAccessRecorderSimDriver> qar_;
};

/**
 * @brief Test QAR initialization and basic operations
 */
TEST_F(QuickAccessRecorderTest, InitializationAndBasicOps) {
    EXPECT_TRUE(qar_->isOperational());
    EXPECT_EQ(qar_->getStatus(), QARStatus::IDLE);
    
    // Verify version info
    std::string version = qar_->getVersionInfo();
    EXPECT_TRUE(version.find("QAR") != std::string::npos);
    EXPECT_TRUE(version.find("DO-178C") != std::string::npos);
}

/**
 * @brief Test QAR recording functionality
 */
TEST_F(QuickAccessRecorderTest, RecordingOperations) {
    // Start recording
    EXPECT_TRUE(qar_->startRecording("TEST001"));
    EXPECT_EQ(qar_->getStatus(), QARStatus::RECORDING);
    
    // Mark flight segments
    EXPECT_TRUE(qar_->markFlightSegment(FlightSegment::ENGINE_START));
    std::this_thread::sleep_for(100ms);
    EXPECT_TRUE(qar_->markFlightSegment(FlightSegment::TAXI_OUT));
    std::this_thread::sleep_for(100ms);
    EXPECT_TRUE(qar_->markFlightSegment(FlightSegment::TAKEOFF));
    
    // Mark events
    std::map<std::string, std::string> event_data = {
        {"type", "autopilot_engaged"},
        {"altitude", "10000"},
        {"mode", "ALT_HOLD"}
    };
    EXPECT_TRUE(qar_->markEvent("AP_ENGAGE", event_data));
    
    // Stop recording
    EXPECT_TRUE(qar_->stopRecording());
    EXPECT_EQ(qar_->getStatus(), QARStatus::IDLE);
    
    // Verify flight was recorded
    auto flights = qar_->getAvailableFlights();
    EXPECT_TRUE(std::find(flights.begin(), flights.end(), "TEST001") != flights.end());
}

/**
 * @brief Test QAR parameter configuration
 */
TEST_F(QuickAccessRecorderTest, ParameterConfiguration) {
    // Get default parameters
    auto params = qar_->getParameterList();
    size_t initial_count = params.size();
    EXPECT_GT(initial_count, 0);
    
    // Add custom parameter
    QARParameterConfig custom_param = {
        .parameter_id = "custom_param",
        .source_bus = "ARINC429",
        .label = 999,
        .sample_rate_hz = 1.0f,
        .compression_enabled = true,
        .engineering_units = "degrees",
        .min_value = -180.0f,
        .max_value = 180.0f,
        .resolution = 0.1f
    };
    
    EXPECT_TRUE(qar_->configureParameter(custom_param));
    
    // Verify parameter was added
    params = qar_->getParameterList();
    EXPECT_EQ(params.size(), initial_count + 1);
    
    // Remove parameter
    EXPECT_TRUE(qar_->removeParameter("custom_param"));
    params = qar_->getParameterList();
    EXPECT_EQ(params.size(), initial_count);
}

/**
 * @brief Test QAR data query functionality
 */
TEST_F(QuickAccessRecorderTest, DataQuery) {
    // Record a test flight
    qar_->startRecording("QUERY001");
    std::this_thread::sleep_for(500ms);
    qar_->stopRecording();
    
    // Query the data
    QARQueryParams query;
    query.start_time = std::chrono::system_clock::now() - 1h;
    query.end_time = std::chrono::system_clock::now();
    query.flight_numbers.push_back("QUERY001");
    query.include_events = true;
    query.include_faults = true;
    
    bool data_received = false;
    size_t total_bytes = 0;
    
    EXPECT_TRUE(qar_->queryData(query, [&](const uint8_t* data, size_t size) {
        data_received = true;
        total_bytes += size;
        EXPECT_GT(size, 0);
        EXPECT_NE(data, nullptr);
    }));
    
    EXPECT_TRUE(data_received);
    EXPECT_GT(total_bytes, 0);
    
    // Verify estimated size is reasonable
    uint64_t estimated = qar_->getEstimatedDataSize(query);
    EXPECT_GT(estimated, 0);
}

/**
 * @brief Test QAR download operations
 */
TEST_F(QuickAccessRecorderTest, DownloadOperations) {
    // Record test data
    qar_->startRecording("DL001");
    std::this_thread::sleep_for(200ms);
    qar_->stopRecording();
    
    // Start download
    QARQueryParams query;
    query.flight_numbers.push_back("DL001");
    
    std::string test_file = "/tmp/qar_test_download.dat";
    EXPECT_TRUE(qar_->startDownload(query, QARProtocol::USB_3_0, 
                                    QARDataFormat::COMPRESSED, test_file));
    
    // Monitor progress
    int checks = 0;
    while (qar_->getStatus() == QARStatus::DOWNLOADING && checks < 50) {
        float progress = qar_->getDownloadProgress();
        EXPECT_GE(progress, 0.0f);
        EXPECT_LE(progress, 100.0f);
        std::this_thread::sleep_for(100ms);
        checks++;
    }
    
    // Verify download completed
    EXPECT_EQ(qar_->getStatus(), QARStatus::IDLE);
    EXPECT_FLOAT_EQ(qar_->getDownloadProgress(), 100.0f);
    
    // Check download session
    auto session = qar_->getCurrentDownloadSession();
    EXPECT_FALSE(session.session_id.empty());
    
    // Verify download history
    auto history = qar_->getDownloadHistory(10);
    EXPECT_GE(history.size(), 1);
}

/**
 * @brief Test QAR wireless offload configuration
 */
TEST_F(QuickAccessRecorderTest, WirelessOffloadConfig) {
    WirelessOffloadConfig config = {
        .auto_offload_enabled = true,
        .preferred_protocol = QARProtocol::WIFI_802_11AC,
        .ssid = "TestNetwork",
        .apn = "",
        .max_bandwidth_kbps = 10000,
        .retry_interval = 30s,
        .max_retries = 3,
        .encrypt_transmission = true,
        .encryption_key_id = "test_key"
    };
    
    EXPECT_TRUE(qar_->configureWirelessOffload(config));
    
    // Start offload
    EXPECT_TRUE(qar_->startWirelessOffload());
    EXPECT_TRUE(qar_->isWirelessOffloadActive());
    
    // Stop offload
    EXPECT_TRUE(qar_->stopWirelessOffload());
    EXPECT_FALSE(qar_->isWirelessOffloadActive());
}

/**
 * @brief Test QAR maintenance report export
 */
TEST_F(QuickAccessRecorderTest, MaintenanceReportExport) {
    // Record test flight
    qar_->startRecording("MAINT001");
    qar_->markFlightSegment(FlightSegment::TAKEOFF);
    qar_->markEvent("FAULT_001", {{"system", "hydraulic"}, {"severity", "minor"}});
    std::this_thread::sleep_for(300ms);
    qar_->stopRecording();
    
    // Export maintenance report
    std::vector<uint8_t> report_data;
    EXPECT_TRUE(qar_->exportMaintenanceReport("MAINT001", QARDataFormat::CSV_EXPORT,
        [&](const uint8_t* data, size_t size) {
            report_data.insert(report_data.end(), data, data + size);
        }));
    
    EXPECT_GT(report_data.size(), 0);
    
    // Verify report contains expected content
    std::string report(report_data.begin(), report_data.end());
    EXPECT_TRUE(report.find("Maintenance Report") != std::string::npos);
    EXPECT_TRUE(report.find("MAINT001") != std::string::npos);
}

/**
 * @brief Test QAR performance metrics
 */
TEST_F(QuickAccessRecorderTest, PerformanceMetrics) {
    // Start recording to generate metrics
    qar_->startRecording("PERF001");
    std::this_thread::sleep_for(500ms);
    
    // Check recording rate
    float rate = qar_->getRecordingDataRate();
    EXPECT_GT(rate, 0.0f);
    
    // Check compression ratio
    float compression = qar_->getCompressionRatio();
    EXPECT_GT(compression, 1.0f);
    EXPECT_LT(compression, 10.0f);
    
    qar_->stopRecording();
    
    // Check access time
    auto access_time = qar_->getAverageAccessTime();
    EXPECT_LT(access_time.count(), 1000); // Less than 1 second
}

/**
 * @brief Test QAR built-in test
 */
TEST_F(QuickAccessRecorderTest, BuiltInTest) {
    EXPECT_TRUE(qar_->performBuiltInTest());
    
    // Check for alerts
    auto alerts = qar_->getActiveAlerts();
    EXPECT_EQ(alerts.size(), 0); // No alerts in healthy system
    
    // Simulate storage failure
    qar_->simulateStorageFailure(true);
    EXPECT_FALSE(qar_->performBuiltInTest());
    
    alerts = qar_->getActiveAlerts();
    EXPECT_GT(alerts.size(), 0);
    EXPECT_TRUE(std::find(alerts.begin(), alerts.end(), "STORAGE_FAILURE") != alerts.end());
}

/**
 * @brief Test fixture for Maintenance Data Download Manager tests
 */
class MaintenanceDataDownloadTest : public ::testing::Test {
protected:
    void SetUp() override {
        manager_ = createMaintenanceDataDownloadManager();
        qar_ = std::make_unique<QuickAccessRecorderSimDriver>();
        
        ASSERT_TRUE(manager_->initialize({}));
        ASSERT_TRUE(qar_->initialize({}));
        
        // Connect QAR to download manager
        manager_->connectToQAR(qar_);
    }

    void TearDown() override {
        manager_->shutdown();
        qar_->shutdown();
        
        // Clean up test files
        cleanupTestFiles();
    }

    void cleanupTestFiles() {
        try {
            fs::remove_all("/tmp/maintenance_test/");
        } catch (...) {
            // Ignore cleanup errors
        }
    }

    std::unique_ptr<MaintenanceDataDownloadManager> manager_;
    std::shared_ptr<QuickAccessRecorderSimDriver> qar_;
};

/**
 * @brief Test maintenance data download basic operations
 */
TEST_F(MaintenanceDataDownloadTest, BasicOperations) {
    EXPECT_TRUE(manager_->isOperational());
    
    // Verify version info
    std::string version = manager_->getVersionInfo();
    EXPECT_TRUE(version.find("Maintenance") != std::string::npos);
    EXPECT_TRUE(version.find("DO-178C") != std::string::npos);
}

/**
 * @brief Test data filtering and download
 */
TEST_F(MaintenanceDataDownloadTest, DataFilteringAndDownload) {
    // Record test data
    qar_->startRecording("FILTER001");
    std::this_thread::sleep_for(200ms);
    qar_->stopRecording();
    
    // Create filter
    DataFilter filter;
    filter.start_date = std::chrono::system_clock::now() - 1h;
    filter.end_date = std::chrono::system_clock::now();
    filter.flight_numbers.push_back("FILTER001");
    filter.categories.insert(DataCategory::FLIGHT_DATA);
    filter.include_normal_data = true;
    
    // Create test directory
    fs::create_directories("/tmp/maintenance_test");
    
    // Start download
    std::string job_id = manager_->startDownload(filter, ExportFormat::JSON,
                                                "/tmp/maintenance_test/test.json");
    EXPECT_FALSE(job_id.empty());
    
    // Wait for completion
    DownloadJob job;
    int checks = 0;
    do {
        job = manager_->getDownloadStatus(job_id);
        std::this_thread::sleep_for(100ms);
        checks++;
    } while (job.status != DownloadStatus::COMPLETE && 
             job.status != DownloadStatus::ERROR && 
             checks < 50);
    
    EXPECT_EQ(job.status, DownloadStatus::COMPLETE);
    EXPECT_GT(job.transferred_bytes, 0);
}

/**
 * @brief Test export formats
 */
TEST_F(MaintenanceDataDownloadTest, ExportFormats) {
    // Test each export format
    std::vector<ExportFormat> formats = {
        ExportFormat::CSV,
        ExportFormat::JSON,
        ExportFormat::XML,
        ExportFormat::PARQUET
    };
    
    for (auto format : formats) {
        std::vector<uint8_t> exported_data;
        
        EXPECT_TRUE(manager_->exportFlightData("TEST001", format,
            [&](const uint8_t* data, size_t size) {
                exported_data.insert(exported_data.end(), data, data + size);
            }));
        
        EXPECT_GT(exported_data.size(), 0);
    }
}

/**
 * @brief Test quick export functions
 */
TEST_F(MaintenanceDataDownloadTest, QuickExportFunctions) {
    fs::create_directories("/tmp/maintenance_test");
    
    // Test last flight export
    EXPECT_TRUE(manager_->downloadLastFlightData(ExportFormat::CSV,
                                                 "/tmp/maintenance_test/last_flight.csv"));
    
    // Test today's data export
    EXPECT_TRUE(manager_->downloadTodaysData(ExportFormat::JSON,
                                            "/tmp/maintenance_test/today.json"));
    
    // Verify active downloads
    auto active = manager_->getActiveDownloads();
    EXPECT_GE(active.size(), 0);
}

/**
 * @brief Test download manager performance
 */
TEST_F(MaintenanceDataDownloadTest, PerformanceMetrics) {
    // Generate some download activity
    DataFilter filter;
    filter.categories.insert(DataCategory::ALL_CATEGORIES);
    
    fs::create_directories("/tmp/maintenance_test");
    
    for (int i = 0; i < 3; ++i) {
        manager_->startDownload(filter, ExportFormat::CSV,
                               "/tmp/maintenance_test/perf_" + std::to_string(i) + ".csv");
        std::this_thread::sleep_for(100ms);
    }
    
    // Wait for some downloads to complete
    std::this_thread::sleep_for(1s);
    
    // Check metrics
    float avg_speed = manager_->getAverageDownloadSpeed();
    EXPECT_GE(avg_speed, 0.0f);
    
    uint64_t total_exported = manager_->getTotalDataExported();
    EXPECT_GT(total_exported, 0);
}

/**
 * @brief Test fixture for Wireless Data Offload Manager tests
 */
class WirelessDataOffloadTest : public ::testing::Test {
protected:
    void SetUp() override {
        offload_mgr_ = createWirelessDataOffloadManager();
        ASSERT_TRUE(offload_mgr_->initialize({}));
    }

    void TearDown() override {
        offload_mgr_->shutdown();
    }

    std::unique_ptr<WirelessDataOffloadManager> offload_mgr_;
};

/**
 * @brief Test wireless offload basic operations
 */
TEST_F(WirelessDataOffloadTest, BasicOperations) {
    EXPECT_TRUE(offload_mgr_->isOperational());
    
    // Check version
    std::string version = offload_mgr_->getVersionInfo();
    EXPECT_TRUE(version.find("Wireless") != std::string::npos);
}

/**
 * @brief Test network configuration
 */
TEST_F(WirelessDataOffloadTest, NetworkConfiguration) {
    // Add network config
    NetworkConfig wifi_config = {
        .type = NetworkType::WIFI_80211AX,
        .ssid = "TestWiFi6",
        .password = "test_password",
        .apn = "",
        .satellite_id = "",
        .auto_connect = true,
        .max_bandwidth_kbps = 200000,
        .timeout = 30s,
        .max_retries = 5
    };
    
    EXPECT_TRUE(offload_mgr_->addNetworkConfig(wifi_config));
    
    // Get configured networks
    auto networks = offload_mgr_->getConfiguredNetworks();
    EXPECT_GT(networks.size(), 0);
}

/**
 * @brief Test data queuing
 */
TEST_F(WirelessDataOffloadTest, DataQueuing) {
    // Queue items with different priorities
    TransferItem critical_item = {
        .item_id = "",
        .source_path = "/data/critical.dat",
        .destination_url = "https://ground.airline.com/critical",
        .priority = DataPriority::CRITICAL,
        .size_bytes = 1024 * 1024,
        .created_time = std::chrono::system_clock::now(),
        .deadline = std::chrono::system_clock::now() + 1h,
        .metadata = {{"type", "safety_event"}},
        .compress = true,
        .encrypt = true
    };
    
    std::string id1 = offload_mgr_->queueDataForTransfer(critical_item);
    EXPECT_FALSE(id1.empty());
    
    TransferItem normal_item = critical_item;
    normal_item.priority = DataPriority::NORMAL;
    normal_item.source_path = "/data/normal.dat";
    
    std::string id2 = offload_mgr_->queueDataForTransfer(normal_item);
    EXPECT_FALSE(id2.empty());
    
    // Verify queue
    auto queued = offload_mgr_->getQueuedItems();
    EXPECT_EQ(queued.size(), 2);
    
    uint64_t queue_size = offload_mgr_->getQueueSize();
    EXPECT_GT(queue_size, 0);
}

/**
 * @brief Test transfer operations
 */
TEST_F(WirelessDataOffloadTest, TransferOperations) {
    // Queue test data
    TransferItem item = {
        .source_path = "/data/test.dat",
        .destination_url = "https://ground.airline.com/test",
        .priority = DataPriority::HIGH,
        .size_bytes = 5 * 1024 * 1024, // 5MB
        .created_time = std::chrono::system_clock::now()
    };
    
    offload_mgr_->queueDataForTransfer(item);
    
    // Check initial status
    EXPECT_EQ(offload_mgr_->getOffloadStatus(), OffloadStatus::IDLE);
    
    // Network should connect automatically in simulation
    std::this_thread::sleep_for(2s);
    
    auto network_status = offload_mgr_->getCurrentNetworkStatus();
    if (network_status.connected) {
        // Start offload
        EXPECT_TRUE(offload_mgr_->startOffload());
        
        // Monitor progress
        int checks = 0;
        while (offload_mgr_->getOffloadStatus() == OffloadStatus::TRANSFERRING && 
               checks < 50) {
            float progress = offload_mgr_->getTransferProgress();
            EXPECT_GE(progress, 0.0f);
            EXPECT_LE(progress, 100.0f);
            std::this_thread::sleep_for(200ms);
            checks++;
        }
    }
}

/**
 * @brief Test auto-offload functionality
 */
TEST_F(WirelessDataOffloadTest, AutoOffload) {
    // Enable auto-offload
    EXPECT_TRUE(offload_mgr_->enableAutoOffload(true));
    
    // Queue some data
    for (int i = 0; i < 3; ++i) {
        TransferItem item;
        item.source_path = "/data/auto_" + std::to_string(i) + ".dat";
        item.priority = DataPriority::NORMAL;
        item.size_bytes = 1024 * 1024; // 1MB each
        offload_mgr_->queueDataForTransfer(item);
    }
    
    // Wait for auto-offload to start (if network available)
    std::this_thread::sleep_for(3s);
    
    // Check if transfer started
    auto status = offload_mgr_->getOffloadStatus();
    EXPECT_TRUE(status == OffloadStatus::TRANSFERRING || 
                status == OffloadStatus::COMPLETE ||
                status == OffloadStatus::IDLE);
}

/**
 * @brief Test bandwidth management
 */
TEST_F(WirelessDataOffloadTest, BandwidthManagement) {
    // Set bandwidth limit
    EXPECT_TRUE(offload_mgr_->setBandwidthLimit(10000)); // 10 Mbps
    EXPECT_EQ(offload_mgr_->getBandwidthLimit(), 10000);
    
    // Set priority allocation
    std::map<DataPriority, uint32_t> allocation = {
        {DataPriority::CRITICAL, 50},
        {DataPriority::HIGH, 30},
        {DataPriority::NORMAL, 15},
        {DataPriority::LOW, 5}
    };
    
    EXPECT_TRUE(offload_mgr_->setPriorityBandwidthAllocation(allocation));
}

/**
 * @brief Test security configuration
 */
TEST_F(WirelessDataOffloadTest, SecurityConfiguration) {
    SecurityConfig sec_config = {
        .enable_encryption = true,
        .encryption_algorithm = "AES-256-GCM",
        .key_management_system = "HSM",
        .enable_authentication = true,
        .auth_method = "X.509",
        .certificate_path = "/etc/certs/offload.pem",
        .verify_destination = true,
        .trusted_servers = {"server1.airline.com", "server2.airline.com"}
    };
    
    EXPECT_TRUE(offload_mgr_->setSecurityConfig(sec_config));
    
    auto retrieved = offload_mgr_->getSecurityConfig();
    EXPECT_EQ(retrieved.encryption_algorithm, sec_config.encryption_algorithm);
    EXPECT_EQ(retrieved.auth_method, sec_config.auth_method);
}

/**
 * @brief Test session history
 */
TEST_F(WirelessDataOffloadTest, SessionHistory) {
    // Perform some transfers to generate history
    for (int i = 0; i < 3; ++i) {
        TransferItem item;
        item.source_path = "/data/hist_" + std::to_string(i) + ".dat";
        item.size_bytes = 512 * 1024;
        offload_mgr_->queueDataForTransfer(item);
    }
    
    // Wait for network and start transfer
    std::this_thread::sleep_for(2s);
    
    if (offload_mgr_->getCurrentNetworkStatus().connected) {
        offload_mgr_->startOffload();
        std::this_thread::sleep_for(3s);
        offload_mgr_->stopOffload();
    }
    
    // Check history
    auto history = offload_mgr_->getSessionHistory(10);
    EXPECT_GE(history.size(), 0);
    
    for (const auto& session : history) {
        EXPECT_FALSE(session.session_id.empty());
        EXPECT_GE(session.items_completed + session.items_failed, 0);
    }
}

/**
 * @brief Integration test combining all data recording components
 */
class DataRecordingIntegrationTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create all components
        qar_ = std::make_unique<QuickAccessRecorderSimDriver>();
        download_mgr_ = createMaintenanceDataDownloadManager();
        offload_mgr_ = createWirelessDataOffloadManager();
        
        // Initialize
        ASSERT_TRUE(qar_->initialize({}));
        ASSERT_TRUE(download_mgr_->initialize({}));
        ASSERT_TRUE(offload_mgr_->initialize({}));
        
        // Connect components
        download_mgr_->connectToQAR(qar_);
        offload_mgr_->linkToQAR(qar_);
        offload_mgr_->linkToDownloadManager(download_mgr_);
    }

    void TearDown() override {
        offload_mgr_->shutdown();
        download_mgr_->shutdown();
        qar_->shutdown();
    }

    std::shared_ptr<QuickAccessRecorderSimDriver> qar_;
    std::shared_ptr<MaintenanceDataDownloadManager> download_mgr_;
    std::shared_ptr<WirelessDataOffloadManager> offload_mgr_;
};

/**
 * @brief Test full data recording workflow
 */
TEST_F(DataRecordingIntegrationTest, FullWorkflow) {
    // Step 1: Record flight data
    EXPECT_TRUE(qar_->startRecording("INTEG001"));
    
    // Simulate flight phases
    qar_->markFlightSegment(FlightSegment::ENGINE_START);
    std::this_thread::sleep_for(100ms);
    qar_->markFlightSegment(FlightSegment::TAXI_OUT);
    std::this_thread::sleep_for(100ms);
    qar_->markFlightSegment(FlightSegment::TAKEOFF);
    std::this_thread::sleep_for(200ms);
    qar_->markFlightSegment(FlightSegment::CRUISE);
    std::this_thread::sleep_for(300ms);
    qar_->markFlightSegment(FlightSegment::LANDING);
    
    // Mark some events
    qar_->markEvent("TURB_001", {{"severity", "moderate"}, {"duration", "30s"}});
    qar_->markEvent("AP_MODE", {{"mode", "ILS"}, {"runway", "27L"}});
    
    EXPECT_TRUE(qar_->stopRecording());
    
    // Step 2: Download data for maintenance
    DataFilter filter;
    filter.flight_numbers.push_back("INTEG001");
    filter.categories.insert(DataCategory::ALL_CATEGORIES);
    filter.include_normal_data = true;
    filter.include_fault_data = true;
    filter.include_exceedances = true;
    
    fs::create_directories("/tmp/integration_test");
    
    std::string job_id = download_mgr_->startDownload(filter, ExportFormat::JSON,
                                                     "/tmp/integration_test/flight.json");
    EXPECT_FALSE(job_id.empty());
    
    // Wait for download to complete
    DownloadJob job;
    int checks = 0;
    do {
        job = download_mgr_->getDownloadStatus(job_id);
        std::this_thread::sleep_for(100ms);
        checks++;
    } while (job.status != DownloadStatus::COMPLETE && checks < 50);
    
    EXPECT_EQ(job.status, DownloadStatus::COMPLETE);
    
    // Step 3: Queue for wireless offload
    TransferItem offload_item = {
        .source_path = "/tmp/integration_test/flight.json",
        .destination_url = "https://ground.airline.com/flights/INTEG001",
        .priority = DataPriority::HIGH,
        .size_bytes = job.transferred_bytes,
        .created_time = std::chrono::system_clock::now(),
        .compress = true,
        .encrypt = true
    };
    
    std::string transfer_id = offload_mgr_->queueDataForTransfer(offload_item);
    EXPECT_FALSE(transfer_id.empty());
    
    // Enable auto-offload
    offload_mgr_->enableAutoOffload(true);
    
    // Wait for network connection and transfer
    std::this_thread::sleep_for(5s);
    
    // Verify complete workflow
    EXPECT_GT(qar_->getTotalStorageCapacity(), 0);
    EXPECT_GT(download_mgr_->getTotalDataExported(), 0);
    
    // Clean up
    fs::remove_all("/tmp/integration_test");
}

/**
 * @brief Test performance under load
 */
TEST_F(DataRecordingIntegrationTest, PerformanceUnderLoad) {
    // Record multiple flights
    for (int i = 0; i < 5; ++i) {
        std::string flight_num = "LOAD" + std::to_string(1000 + i);
        qar_->startRecording(flight_num);
        
        // Simulate varying flight durations
        std::this_thread::sleep_for(std::chrono::milliseconds(200 + i * 50));
        
        // Add events
        for (int j = 0; j < 10; ++j) {
            qar_->markEvent("EVENT_" + std::to_string(j), 
                           {{"value", std::to_string(j * 10)}});
        }
        
        qar_->stopRecording();
    }
    
    // Queue multiple downloads
    fs::create_directories("/tmp/load_test");
    
    std::vector<std::string> job_ids;
    for (int i = 0; i < 5; ++i) {
        DataFilter filter;
        filter.flight_numbers.push_back("LOAD" + std::to_string(1000 + i));
        filter.categories.insert(DataCategory::ALL_CATEGORIES);
        
        std::string job_id = download_mgr_->startDownload(
            filter, ExportFormat::CSV,
            "/tmp/load_test/flight_" + std::to_string(i) + ".csv");
        
        if (!job_id.empty()) {
            job_ids.push_back(job_id);
        }
    }
    
    // Wait for all downloads
    std::this_thread::sleep_for(3s);
    
    // Check performance metrics
    float qar_rate = qar_->getRecordingDataRate();
    EXPECT_GT(qar_rate, 0.0f);
    
    float dl_speed = download_mgr_->getAverageDownloadSpeed();
    EXPECT_GT(dl_speed, 0.0f);
    
    // Verify no excessive dropped frames
    uint32_t dropped = qar_->getDroppedFrameCount();
    EXPECT_LT(dropped, 100);
    
    // Clean up
    fs::remove_all("/tmp/load_test");
}

/**
 * @brief Test error handling and recovery
 */
TEST_F(DataRecordingIntegrationTest, ErrorHandlingAndRecovery) {
    // Simulate QAR storage failure
    qar_->simulateStorageFailure(true);
    
    // Try to record - should fail
    EXPECT_FALSE(qar_->startRecording("FAIL001"));
    
    // Check alerts
    auto qar_alerts = qar_->getActiveAlerts();
    EXPECT_GT(qar_alerts.size(), 0);
    
    // Recover storage
    qar_->simulateStorageFailure(false);
    
    // Should work now
    EXPECT_TRUE(qar_->startRecording("RECOVER001"));
    EXPECT_TRUE(qar_->stopRecording());
    
    // Test download with invalid path
    DataFilter filter;
    filter.flight_numbers.push_back("RECOVER001");
    
    std::string job_id = download_mgr_->startDownload(
        filter, ExportFormat::JSON, "/invalid/path/test.json");
    
    if (!job_id.empty()) {
        // Wait for failure
        std::this_thread::sleep_for(1s);
        
        auto job = download_mgr_->getDownloadStatus(job_id);
        EXPECT_EQ(job.status, DownloadStatus::ERROR);
        EXPECT_FALSE(job.error_message.empty());
    }
    
    // Test wireless offload with no network
    offload_mgr_->disconnectFromNetwork();
    
    TransferItem item;
    item.source_path = "/tmp/test.dat";
    item.size_bytes = 1024;
    offload_mgr_->queueDataForTransfer(item);
    
    EXPECT_FALSE(offload_mgr_->startOffload()); // Should fail with no network
    
    auto offload_alerts = offload_mgr_->getActiveAlerts();
    EXPECT_GT(offload_alerts.size(), 0);
}

// Main test runner
int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}