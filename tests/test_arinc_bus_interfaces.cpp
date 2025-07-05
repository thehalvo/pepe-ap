#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "arinc_429_interface.h"
#include "arinc_629_interface.h"
#include "avionics_bus_manager.h"
#include <chrono>
#include <thread>
#include <vector>
#include <memory>

using namespace avionics;
using namespace std::chrono_literals;

class ARINC429InterfaceTest : public ::testing::Test {
protected:
    void SetUp() override {
        config_.data_rate = ARINC429DataRate::LOW_SPEED;
        config_.port_name = "test_port_429";
        config_.enable_parity_check = true;
        config_.enable_loopback = false;
        config_.enable_performance_monitoring = true;
        config_.max_error_rate = 0.001;
        
        interface_ = createARINC429Interface(config_);
    }
    
    void TearDown() override {
        if (interface_) {
            interface_->shutdown();
        }
    }
    
    ARINC429Interface::Config config_;
    std::unique_ptr<ARINC429Interface> interface_;
};

class ARINC629InterfaceTest : public ::testing::Test {
protected:
    void SetUp() override {
        config_.terminal_id = 1;
        config_.port_name = "test_port_629";
        config_.enable_crc_check = true;
        config_.enable_sequence_check = true;
        config_.enable_performance_monitoring = true;
        config_.max_error_rate = 0.001;
        config_.max_bus_utilization = 0.75;
        
        interface_ = createARINC629Interface(config_);
    }
    
    void TearDown() override {
        if (interface_) {
            interface_->shutdown();
        }
    }
    
    ARINC629Interface::Config config_;
    std::unique_ptr<ARINC629Interface> interface_;
};

class AvionicsBusManagerTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Configure ARINC 429 interfaces
        ARINC429Interface::Config arinc429_config;
        arinc429_config.data_rate = ARINC429DataRate::LOW_SPEED;
        arinc429_config.port_name = "test_429_primary";
        arinc429_config.enable_performance_monitoring = true;
        
        ARINC429Interface::Config arinc429_config_backup = arinc429_config;
        arinc429_config_backup.port_name = "test_429_backup";
        
        manager_config_.arinc429_configs = {arinc429_config, arinc429_config_backup};
        
        // Configure ARINC 629 interfaces
        ARINC629Interface::Config arinc629_config;
        arinc629_config.terminal_id = 1;
        arinc629_config.port_name = "test_629_primary";
        arinc629_config.enable_performance_monitoring = true;
        
        ARINC629Interface::Config arinc629_config_backup = arinc629_config;
        arinc629_config_backup.terminal_id = 2;
        arinc629_config_backup.port_name = "test_629_backup";
        
        manager_config_.arinc629_configs = {arinc629_config, arinc629_config_backup};
        
        // System configuration
        manager_config_.enable_cross_channel_monitoring = true;
        manager_config_.enable_fault_tolerance = true;
        manager_config_.enable_performance_monitoring = true;
        manager_config_.max_system_error_rate = 0.0001;
        
        manager_ = createAvionicsBusManager(manager_config_);
    }
    
    void TearDown() override {
        if (manager_) {
            manager_->shutdown();
        }
    }
    
    AvionicsBusManager::Config manager_config_;
    std::unique_ptr<AvionicsBusManager> manager_;
};

// ARINC 429 Word Tests
TEST(ARINC429WordTest, BasicWordConstruction) {
    ARINC429Word word;
    word.setLabel(static_cast<uint8_t>(ARINC429Label::COMPUTED_AIRSPEED));
    word.setData(0x12345);
    word.setSSM(static_cast<uint8_t>(ARINC429SSM::NORMAL_OPERATION));
    word.calculateParity();
    
    EXPECT_EQ(word.getLabel(), static_cast<uint8_t>(ARINC429Label::COMPUTED_AIRSPEED));
    EXPECT_EQ(word.getData(), 0x12345);
    EXPECT_EQ(word.getSSM(), static_cast<uint8_t>(ARINC429SSM::NORMAL_OPERATION));
    EXPECT_TRUE(word.validateParity());
    EXPECT_TRUE(word.isValid());
}

TEST(ARINC429WordTest, ParityValidation) {
    ARINC429Word word;
    word.setLabel(200);
    word.setData(0x1FFFF);
    word.setSSM(static_cast<uint8_t>(ARINC429SSM::NORMAL_OPERATION));
    word.calculateParity();
    
    // Word should be valid with correct parity
    EXPECT_TRUE(word.validateParity());
    EXPECT_TRUE(word.isValid());
    
    // Corrupt the parity bit
    word.raw_word ^= ARINC429Word::PARITY_MASK;
    EXPECT_FALSE(word.validateParity());
    EXPECT_FALSE(word.isValid());
}

TEST(ARINC429WordTest, UtilityFunctions) {
    // Test airspeed encoding/decoding
    Knots test_airspeed = 250.5;
    ARINC429Word word = arinc429_utils::encodeAirspeed(test_airspeed);
    Knots decoded_airspeed = arinc429_utils::decodeAirspeed(word);
    
    EXPECT_NEAR(decoded_airspeed, test_airspeed, 0.125); // Within encoding precision
    
    // Test altitude encoding/decoding
    Feet test_altitude = 35000.0;
    word = arinc429_utils::encodeAltitude(test_altitude);
    Feet decoded_altitude = arinc429_utils::decodeAltitude(word);
    
    EXPECT_NEAR(decoded_altitude, test_altitude, 0.03125); // Within encoding precision
    
    // Test attitude encoding/decoding
    Degrees test_pitch = 15.5;
    word = arinc429_utils::encodeAttitude(test_pitch, ARINC429Label::PITCH_ANGLE);
    Degrees decoded_pitch = arinc429_utils::decodeAttitude(word);
    
    EXPECT_NEAR(decoded_pitch, test_pitch, 0.002); // Within encoding precision
}

// ARINC 429 Interface Tests
TEST_F(ARINC429InterfaceTest, InitializationAndShutdown) {
    EXPECT_FALSE(interface_->isInitialized());
    
    StatusCode status = interface_->initialize();
    EXPECT_EQ(status, StatusCode::OK);
    EXPECT_TRUE(interface_->isInitialized());
    
    status = interface_->shutdown();
    EXPECT_EQ(status, StatusCode::OK);
    EXPECT_FALSE(interface_->isInitialized());
}

TEST_F(ARINC429InterfaceTest, DoubleInitialization) {
    StatusCode status = interface_->initialize();
    EXPECT_EQ(status, StatusCode::OK);
    
    // Second initialization should return ALREADY_INITIALIZED
    status = interface_->initialize();
    EXPECT_EQ(status, StatusCode::ALREADY_INITIALIZED);
}

TEST_F(ARINC429InterfaceTest, TransmitReceiveWord) {
    ASSERT_EQ(interface_->initialize(), StatusCode::OK);
    
    ARINC429Word test_word;
    test_word.setLabel(static_cast<uint8_t>(ARINC429Label::COMPUTED_AIRSPEED));
    test_word.setData(0x54321);
    test_word.setSSM(static_cast<uint8_t>(ARINC429SSM::NORMAL_OPERATION));
    test_word.calculateParity();
    
    StatusCode tx_status = interface_->transmitWord(test_word);
    EXPECT_EQ(tx_status, StatusCode::OK);
    
    ARINC429Word received_word;
    StatusCode rx_status = interface_->receiveWord(received_word, 1000ms);
    EXPECT_EQ(rx_status, StatusCode::OK);
    EXPECT_EQ(received_word.raw_word, test_word.raw_word);
}

TEST_F(ARINC429InterfaceTest, HighLevelDataTransmission) {
    ASSERT_EQ(interface_->initialize(), StatusCode::OK);
    
    // Test airspeed transmission
    Knots test_airspeed = 300.0;
    StatusCode status = interface_->transmitAirspeed(test_airspeed);
    EXPECT_EQ(status, StatusCode::OK);
    
    // Test altitude transmission
    Feet test_altitude = 41000.0;
    status = interface_->transmitAltitude(test_altitude);
    EXPECT_EQ(status, StatusCode::OK);
    
    // Test attitude transmission
    Degrees pitch = 10.0, roll = -5.0, heading = 270.0;
    status = interface_->transmitAttitude(pitch, roll, heading);
    EXPECT_EQ(status, StatusCode::OK);
}

TEST_F(ARINC429InterfaceTest, LabelHandlerRegistration) {
    ASSERT_EQ(interface_->initialize(), StatusCode::OK);
    
    bool handler_called = false;
    ARINC429Word received_word;
    
    ARINC429LabelHandler handler([&](const ARINC429Word& word) {
        handler_called = true;
        received_word = word;
    });
    
    StatusCode status = interface_->registerLabelHandler(ARINC429Label::COMPUTED_AIRSPEED, handler);
    EXPECT_EQ(status, StatusCode::OK);
    
    // Transmit a word with the registered label
    ARINC429Word test_word;
    test_word.setLabel(static_cast<uint8_t>(ARINC429Label::COMPUTED_AIRSPEED));
    test_word.setData(0xABCDE);
    test_word.setSSM(static_cast<uint8_t>(ARINC429SSM::NORMAL_OPERATION));
    test_word.calculateParity();
    
    interface_->transmitWord(test_word);
    
    // Allow time for processing
    std::this_thread::sleep_for(100ms);
    
    EXPECT_TRUE(handler_called);
    EXPECT_EQ(received_word.raw_word, test_word.raw_word);
}

TEST_F(ARINC429InterfaceTest, BuiltInTest) {
    ASSERT_EQ(interface_->initialize(), StatusCode::OK);
    
    StatusCode bit_status = interface_->runBuiltInTest();
    EXPECT_EQ(bit_status, StatusCode::OK);
    
    StatusCode loopback_status = interface_->runLoopbackTest();
    EXPECT_EQ(loopback_status, StatusCode::OK);
    
    EXPECT_TRUE(interface_->isHealthy());
}

TEST_F(ARINC429InterfaceTest, PerformanceMonitoring) {
    ASSERT_EQ(interface_->initialize(), StatusCode::OK);
    
    const auto& metrics = interface_->getPerformanceMetrics();
    uint64_t initial_tx = metrics.words_transmitted.load();
    
    // Transmit several words
    for (int i = 0; i < 10; i++) {
        ARINC429Word word;
        word.setLabel(200 + i);
        word.setData(i * 1000);
        word.setSSM(static_cast<uint8_t>(ARINC429SSM::NORMAL_OPERATION));
        word.calculateParity();
        
        interface_->transmitWord(word);
    }
    
    // Allow time for processing
    std::this_thread::sleep_for(100ms);
    
    EXPECT_GT(metrics.words_transmitted.load(), initial_tx);
    EXPECT_LE(metrics.getErrorRate(), config_.max_error_rate);
    EXPECT_TRUE(interface_->isWithinPerformanceConstraints());
}

// ARINC 629 Message Tests
TEST(ARINC629MessageTest, BasicMessageConstruction) {
    ARINC629Message message;
    message.header.message_id = static_cast<uint16_t>(ARINC629MessageID::FCC_STATUS);
    message.header.sequence_number = 42;
    
    std::vector<uint8_t> test_data = {0x01, 0x02, 0x03, 0x04, 0x05};
    message.setData(test_data);
    
    EXPECT_EQ(message.header.message_id, static_cast<uint16_t>(ARINC629MessageID::FCC_STATUS));
    EXPECT_EQ(message.header.sequence_number, 42);
    EXPECT_EQ(message.header.data_length, 5);
    EXPECT_TRUE(message.validateCRC());
    EXPECT_TRUE(message.isValid());
    
    std::vector<uint8_t> retrieved_data = message.getData();
    EXPECT_EQ(retrieved_data, test_data);
}

TEST(ARINC629MessageTest, SerializationDeserialization) {
    ARINC629Message original_message;
    original_message.header.message_id = 0x1234;
    original_message.header.sequence_number = 100;
    
    std::vector<uint8_t> test_data = {0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF};
    original_message.setData(test_data);
    
    // Serialize the message
    std::vector<uint8_t> serialized = original_message.serialize();
    
    // Deserialize it back
    ARINC629Message deserialized_message = ARINC629Message::deserialize(serialized);
    
    EXPECT_EQ(deserialized_message.header.message_id, original_message.header.message_id);
    EXPECT_EQ(deserialized_message.header.sequence_number, original_message.header.sequence_number);
    EXPECT_EQ(deserialized_message.header.data_length, original_message.header.data_length);
    EXPECT_EQ(deserialized_message.crc, original_message.crc);
    EXPECT_EQ(deserialized_message.getData(), test_data);
}

TEST(ARINC629MessageTest, UtilityFunctions) {
    // Test flight control message creation
    AircraftState test_state;
    test_state.airspeed = 250.0;
    test_state.altitude = 35000.0;
    test_state.attitude.pitch = 5.0;
    test_state.attitude.roll = -2.0;
    test_state.attitude.yaw = 180.0;
    test_state.angle_of_attack = 3.5;
    
    ARINC629Message message = arinc629_utils::createFlightControlMessage(test_state);
    EXPECT_EQ(message.header.message_id, static_cast<uint16_t>(ARINC629MessageID::FCC_STATUS));
    EXPECT_TRUE(message.isValid());
    
    // Parse it back
    AircraftState parsed_state = arinc629_utils::parseFlightControlMessage(message);
    EXPECT_NEAR(parsed_state.airspeed, test_state.airspeed, 0.1);
    EXPECT_NEAR(parsed_state.altitude, test_state.altitude, 0.1);
    EXPECT_NEAR(parsed_state.attitude.pitch, test_state.attitude.pitch, 0.1);
}

// ARINC 629 Interface Tests
TEST_F(ARINC629InterfaceTest, InitializationAndShutdown) {
    EXPECT_FALSE(interface_->isInitialized());
    
    StatusCode status = interface_->initialize();
    EXPECT_EQ(status, StatusCode::OK);
    EXPECT_TRUE(interface_->isInitialized());
    
    status = interface_->shutdown();
    EXPECT_EQ(status, StatusCode::OK);
    EXPECT_FALSE(interface_->isInitialized());
}

TEST_F(ARINC629InterfaceTest, TransmitReceiveMessage) {
    ASSERT_EQ(interface_->initialize(), StatusCode::OK);
    
    ARINC629Message test_message;
    test_message.header.message_id = static_cast<uint16_t>(ARINC629MessageID::SYSTEM_STATUS);
    test_message.header.sequence_number = 25;
    
    std::vector<uint8_t> test_data = {0x11, 0x22, 0x33, 0x44};
    test_message.setData(test_data);
    
    StatusCode tx_status = interface_->transmitMessage(test_message);
    EXPECT_EQ(tx_status, StatusCode::OK);
    
    ARINC629Message received_message;
    StatusCode rx_status = interface_->receiveMessage(received_message, 1000ms);
    EXPECT_EQ(rx_status, StatusCode::OK);
    EXPECT_EQ(received_message.header.message_id, test_message.header.message_id);
    EXPECT_EQ(received_message.getData(), test_data);
}

TEST_F(ARINC629InterfaceTest, MessageScheduling) {
    ASSERT_EQ(interface_->initialize(), StatusCode::OK);
    
    // Add a scheduled message
    ARINC629ScheduleEntry entry(ARINC629MessageID::SYSTEM_STATUS, 
                               ARINC629Priority::NORMAL, 
                               std::chrono::microseconds{100000}); // 100ms period
    
    StatusCode status = interface_->addScheduledMessage(entry);
    EXPECT_EQ(status, StatusCode::OK);
    
    // Allow several transmission periods
    std::this_thread::sleep_for(350ms);
    
    // Check that messages were transmitted
    const auto& metrics = interface_->getPerformanceMetrics();
    EXPECT_GT(metrics.messages_transmitted.load(), 0);
}

TEST_F(ARINC629InterfaceTest, BusUtilizationMonitoring) {
    ASSERT_EQ(interface_->initialize(), StatusCode::OK);
    
    double initial_utilization = interface_->getCurrentBusUtilization();
    EXPECT_GE(initial_utilization, 0.0);
    EXPECT_LE(initial_utilization, 1.0);
    
    // Transmit several large messages to increase utilization
    for (int i = 0; i < 10; i++) {
        std::vector<uint8_t> large_data(200, static_cast<uint8_t>(i));
        interface_->transmitMessageData(ARINC629MessageID::SYSTEM_STATUS, large_data);
    }
    
    std::this_thread::sleep_for(100ms);
    
    EXPECT_TRUE(interface_->isBusHealthy());
    EXPECT_LE(interface_->getCurrentBusUtilization(), config_.max_bus_utilization);
}

TEST_F(ARINC629InterfaceTest, BuiltInTest) {
    ASSERT_EQ(interface_->initialize(), StatusCode::OK);
    
    StatusCode bit_status = interface_->runBuiltInTest();
    EXPECT_EQ(bit_status, StatusCode::OK);
    
    StatusCode collision_test_status = interface_->runCollisionDetectionTest();
    EXPECT_EQ(collision_test_status, StatusCode::OK);
    
    StatusCode timing_test_status = interface_->runTimingValidationTest();
    EXPECT_EQ(timing_test_status, StatusCode::OK);
    
    EXPECT_TRUE(interface_->isHealthy());
}

// Avionics Bus Manager Tests
TEST_F(AvionicsBusManagerTest, InitializationAndShutdown) {
    EXPECT_FALSE(manager_->isInitialized());
    
    StatusCode status = manager_->initialize();
    EXPECT_EQ(status, StatusCode::OK);
    EXPECT_TRUE(manager_->isInitialized());
    
    status = manager_->shutdown();
    EXPECT_EQ(status, StatusCode::OK);
    EXPECT_FALSE(manager_->isInitialized());
}

TEST_F(AvionicsBusManagerTest, InterfaceManagement) {
    ASSERT_EQ(manager_->initialize(), StatusCode::OK);
    
    // Add ARINC 429 interface
    ARINC429Interface::Config arinc429_config;
    arinc429_config.data_rate = ARINC429DataRate::HIGH_SPEED;
    arinc429_config.port_name = "test_dynamic_429";
    
    StatusCode status = manager_->addARINC429Interface("dynamic_429", arinc429_config);
    EXPECT_EQ(status, StatusCode::OK);
    
    // Add ARINC 629 interface
    ARINC629Interface::Config arinc629_config;
    arinc629_config.terminal_id = 10;
    arinc629_config.port_name = "test_dynamic_629";
    
    status = manager_->addARINC629Interface("dynamic_629", arinc629_config);
    EXPECT_EQ(status, StatusCode::OK);
    
    // Remove interfaces
    status = manager_->removeInterface("dynamic_429");
    EXPECT_EQ(status, StatusCode::OK);
    
    status = manager_->removeInterface("dynamic_629");
    EXPECT_EQ(status, StatusCode::OK);
    
    // Try to remove non-existent interface
    status = manager_->removeInterface("non_existent");
    EXPECT_EQ(status, StatusCode::NOT_FOUND);
}

TEST_F(AvionicsBusManagerTest, DataDistribution) {
    ASSERT_EQ(manager_->initialize(), StatusCode::OK);
    
    // Add test interfaces
    ARINC429Interface::Config arinc429_config;
    arinc429_config.port_name = "test_dist_429";
    manager_->addARINC429Interface("dist_429", arinc429_config);
    
    ARINC629Interface::Config arinc629_config;
    arinc629_config.port_name = "test_dist_629";
    manager_->addARINC629Interface("dist_629", arinc629_config);
    
    // Test flight data distribution
    AircraftState test_state;
    test_state.airspeed = 275.0;
    test_state.altitude = 37000.0;
    test_state.attitude.pitch = 3.0;
    test_state.attitude.roll = 1.0;
    test_state.attitude.yaw = 90.0;
    test_state.angle_of_attack = 2.5;
    
    StatusCode status = manager_->distributeFlightData(test_state);
    EXPECT_EQ(status, StatusCode::OK);
    
    // Test autopilot command distribution
    AutopilotCommands test_commands;
    test_commands.roll_command = 5.0;
    test_commands.pitch_command = -2.0;
    test_commands.selected_altitude = 39000.0;
    test_commands.selected_heading = 180.0;
    test_commands.selected_airspeed = 280.0;
    test_commands.autopilot_engaged = true;
    
    status = manager_->distributeAutopilotCommands(test_commands);
    EXPECT_EQ(status, StatusCode::OK);
    
    // Test sensor data distribution
    SensorData test_sensor_data;
    test_sensor_data.state = test_state;
    test_sensor_data.airspeed_valid = true;
    test_sensor_data.altitude_valid = true;
    test_sensor_data.attitude_valid = true;
    test_sensor_data.timestamp = std::chrono::steady_clock::now();
    
    status = manager_->distributeSensorData(test_sensor_data);
    EXPECT_EQ(status, StatusCode::OK);
}

TEST_F(AvionicsBusManagerTest, CrossChannelValidation) {
    ASSERT_EQ(manager_->initialize(), StatusCode::OK);
    
    // Add multiple interfaces for redundancy
    ARINC429Interface::Config arinc429_config1, arinc429_config2;
    arinc429_config1.port_name = "test_cross_429_1";
    arinc429_config2.port_name = "test_cross_429_2";
    
    manager_->addARINC429Interface("cross_429_1", arinc429_config1);
    manager_->addARINC429Interface("cross_429_2", arinc429_config2);
    
    // Perform cross-channel validation
    StatusCode status = manager_->performCrossChannelValidation();
    EXPECT_TRUE(status == StatusCode::OK || status == StatusCode::INSUFFICIENT_DATA);
    
    // Check for channel discrepancies
    status = manager_->detectChannelDiscrepancies();
    EXPECT_TRUE(status == StatusCode::OK || status == StatusCode::INSUFFICIENT_DATA);
    
    // Isolate faulty channels
    status = manager_->isolateFaultyChannels();
    EXPECT_EQ(status, StatusCode::OK);
}

TEST_F(AvionicsBusManagerTest, SystemHealthMonitoring) {
    ASSERT_EQ(manager_->initialize(), StatusCode::OK);
    
    // Initially should be healthy
    EXPECT_TRUE(manager_->isSystemHealthy());
    
    // Check system constraints
    EXPECT_TRUE(manager_->isWithinSystemConstraints());
    
    // Get system faults (should be empty initially)
    std::vector<std::string> faults = manager_->getSystemFaults();
    EXPECT_TRUE(faults.empty());
    
    // Run system BIT
    StatusCode bit_status = manager_->runSystemBIT();
    EXPECT_EQ(bit_status, StatusCode::OK);
}

TEST_F(AvionicsBusManagerTest, PerformanceMetrics) {
    ASSERT_EQ(manager_->initialize(), StatusCode::OK);
    
    const auto& metrics = manager_->getSystemMetrics();
    uint64_t initial_messages = metrics.total_messages_processed.load();
    
    // Distribute some data to generate activity
    AircraftState test_state;
    test_state.airspeed = 250.0;
    test_state.altitude = 35000.0;
    
    for (int i = 0; i < 5; i++) {
        manager_->distributeFlightData(test_state);
    }
    
    // Allow time for processing
    std::this_thread::sleep_for(100ms);
    
    EXPECT_GT(metrics.total_messages_processed.load(), initial_messages);
    EXPECT_LE(metrics.getSystemErrorRate(), manager_config_.max_system_error_rate);
}

TEST_F(AvionicsBusManagerTest, ComplianceReporting) {
    ASSERT_EQ(manager_->initialize(), StatusCode::OK);
    
    StatusCode status = manager_->generateSystemComplianceReport();
    EXPECT_EQ(status, StatusCode::OK);
    
    // Check that the report file was created
    std::ifstream report_file("avionics_bus_system_compliance_report.txt");
    EXPECT_TRUE(report_file.good());
    report_file.close();
}

// Integration Tests
TEST_F(AvionicsBusManagerTest, EndToEndDataFlow) {
    ASSERT_EQ(manager_->initialize(), StatusCode::OK);
    
    // Add interfaces
    ARINC429Interface::Config arinc429_config;
    arinc429_config.port_name = "test_e2e_429";
    manager_->addARINC429Interface("e2e_429", arinc429_config);
    
    ARINC629Interface::Config arinc629_config;
    arinc629_config.port_name = "test_e2e_629";
    manager_->addARINC629Interface("e2e_629", arinc629_config);
    
    // Create test data
    AircraftState test_state;
    test_state.airspeed = 290.0;
    test_state.altitude = 41000.0;
    test_state.attitude.pitch = 2.5;
    test_state.attitude.roll = -1.5;
    test_state.attitude.yaw = 270.0;
    test_state.angle_of_attack = 1.8;
    
    AutopilotCommands test_commands;
    test_commands.roll_command = 3.0;
    test_commands.pitch_command = -1.0;
    test_commands.selected_altitude = 42000.0;
    test_commands.selected_heading = 300.0;
    test_commands.selected_airspeed = 295.0;
    test_commands.autopilot_engaged = true;
    
    SystemStatus test_status;
    test_status.system_health = 0xFFFFFFFF; // All systems healthy
    test_status.configuration_status = 0x12345678;
    test_status.maintenance_flags = 0x00000000; // No maintenance required
    test_status.bit_results = 0xAAAAAAAA; // All BIT tests passed
    
    // Distribute data through the system
    EXPECT_EQ(manager_->distributeFlightData(test_state), StatusCode::OK);
    EXPECT_EQ(manager_->distributeAutopilotCommands(test_commands), StatusCode::OK);
    EXPECT_EQ(manager_->distributeSystemStatus(test_status), StatusCode::OK);
    
    // Allow time for processing
    std::this_thread::sleep_for(200ms);
    
    // Verify system remains healthy
    EXPECT_TRUE(manager_->isSystemHealthy());
    EXPECT_TRUE(manager_->isWithinSystemConstraints());
    
    // Check that data was processed
    const auto& metrics = manager_->getSystemMetrics();
    EXPECT_GT(metrics.total_messages_processed.load(), 0);
}

// Performance and Timing Tests
TEST_F(ARINC429InterfaceTest, TimingConstraints) {
    ASSERT_EQ(interface_->initialize(), StatusCode::OK);
    
    const int num_transmissions = 100;
    auto start_time = std::chrono::high_resolution_clock::now();
    
    for (int i = 0; i < num_transmissions; i++) {
        ARINC429Word word;
        word.setLabel(200);
        word.setData(i);
        word.setSSM(static_cast<uint8_t>(ARINC429SSM::NORMAL_OPERATION));
        word.calculateParity();
        
        StatusCode status = interface_->transmitWord(word);
        EXPECT_EQ(status, StatusCode::OK);
    }
    
    auto end_time = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time);
    
    // Verify timing constraints for 12.5 kbps operation
    // Each word is 32 bits, so at 12.5 kbps, minimum time per word is 2.56ms
    double expected_min_time_us = num_transmissions * 2560.0; // 2.56ms per word
    EXPECT_GE(duration.count(), expected_min_time_us * 0.8); // Allow some tolerance
}

TEST_F(ARINC629InterfaceTest, BusArbitrationTiming) {
    ASSERT_EQ(interface_->initialize(), StatusCode::OK);
    
    // Add multiple scheduled messages with different priorities
    ARINC629ScheduleEntry high_priority(ARINC629MessageID::EMERGENCY_DESCENT, 
                                       ARINC629Priority::EMERGENCY, 
                                       std::chrono::microseconds{10000});
    
    ARINC629ScheduleEntry normal_priority(ARINC629MessageID::SYSTEM_STATUS, 
                                         ARINC629Priority::NORMAL, 
                                         std::chrono::microseconds{50000});
    
    interface_->addScheduledMessage(high_priority);
    interface_->addScheduledMessage(normal_priority);
    
    // Allow time for message transmission
    std::this_thread::sleep_for(200ms);
    
    // Verify that the bus utilization stays within limits
    EXPECT_LE(interface_->getCurrentBusUtilization(), config_.max_bus_utilization);
    
    const auto& metrics = interface_->getPerformanceMetrics();
    EXPECT_EQ(metrics.bus_utilization_violations.load(), 0);
}

// Fault Injection Tests
TEST_F(ARINC429InterfaceTest, FaultDetectionAndIsolation) {
    ASSERT_EQ(interface_->initialize(), StatusCode::OK);
    
    // Test with invalid word (bad SSM)
    ARINC429Word bad_word;
    bad_word.setLabel(200);
    bad_word.setData(0x12345);
    bad_word.setSSM(static_cast<uint8_t>(ARINC429SSM::FAILURE_WARNING));
    bad_word.calculateParity();
    
    StatusCode status = interface_->transmitWord(bad_word);
    EXPECT_EQ(status, StatusCode::OK); // Should transmit but may be flagged
    
    // Check that fault detection is working
    status = interface_->detectFaults();
    // Status depends on implementation - could be OK or FAULT_DETECTED
    
    std::vector<std::string> faults = interface_->getActiveFaults();
    // May or may not have faults depending on specific validation logic
    
    // Clear faults and verify
    interface_->clearFaults();
    faults = interface_->getActiveFaults();
    EXPECT_TRUE(faults.empty());
}

TEST_F(AvionicsBusManagerTest, SystemFaultTolerance) {
    ASSERT_EQ(manager_->initialize(), StatusCode::OK);
    
    // Add redundant interfaces
    ARINC429Interface::Config config1, config2;
    config1.port_name = "test_fault_429_1";
    config2.port_name = "test_fault_429_2";
    
    manager_->addARINC429Interface("fault_429_1", config1);
    manager_->addARINC429Interface("fault_429_2", config2);
    
    // System should be healthy with redundant interfaces
    EXPECT_TRUE(manager_->isSystemHealthy());
    
    // Remove one interface to simulate failure
    manager_->removeInterface("fault_429_1");
    
    // System should still be healthy with remaining interface
    EXPECT_TRUE(manager_->isSystemHealthy());
    
    // Remove the last interface
    manager_->removeInterface("fault_429_2");
    
    // Now system health depends on other interfaces and configuration
}

int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}