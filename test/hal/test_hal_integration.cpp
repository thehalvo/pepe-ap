#include <gtest/gtest.h>
#include "../../include/hal/hal_integration.h"
#include "../../include/hal/platform/platform_hal.h"
#include "../mock_sensors.h"
#include <thread>
#include <chrono>

namespace autopilot {
namespace hal {
namespace test {

class HALIntegrationTest : public ::testing::Test {
protected:
    void SetUp() override {
        integration_ = std::make_unique<HALIntegration>();
        
        HALIntegration::IntegrationConfig config;
        config.platform = HardwarePlatform::SIMULATION;
        config.board_type = BoardType::SIMULATION_BOARD;
        config.enable_redundancy = true;
        config.enable_hardware_monitoring = true;
        config.watchdog_timeout = std::chrono::milliseconds(100);
        
        ASSERT_EQ(integration_->initialize(config), HALResult::SUCCESS);
    }
    
    void TearDown() override {
        if (integration_ && integration_->is_initialized()) {
            integration_->shutdown();
        }
    }
    
    std::unique_ptr<HALIntegration> integration_;
};

TEST_F(HALIntegrationTest, InitializationTest) {
    EXPECT_TRUE(integration_->is_initialized());
    
    auto hal = integration_->get_hal();
    ASSERT_NE(hal, nullptr);
    EXPECT_EQ(hal->get_platform(), HardwarePlatform::SIMULATION);
    EXPECT_EQ(hal->get_board_type(), BoardType::SIMULATION_BOARD);
    
    auto bsp = integration_->get_bsp();
    ASSERT_NE(bsp, nullptr);
    
    auto config = bsp->get_configuration();
    EXPECT_EQ(config.board_type, BoardType::SIMULATION_BOARD);
}

TEST_F(HALIntegrationTest, HardwareVersionTest) {
    auto version = integration_->get_hardware_version();
    EXPECT_EQ(version.major, 1);
    EXPECT_EQ(version.minor, 0);
    EXPECT_EQ(version.patch, 0);
    EXPECT_GT(version.build_number, 0);
    EXPECT_FALSE(version.revision_string.empty());
}

TEST_F(HALIntegrationTest, HardwareCapabilitiesTest) {
    auto capabilities = integration_->get_capabilities();
    EXPECT_GT(capabilities.max_spi_frequency_hz, 0);
    EXPECT_GT(capabilities.max_i2c_frequency_hz, 0);
    EXPECT_GT(capabilities.max_uart_baudrate, 0);
    EXPECT_GT(capabilities.adc_resolution_bits, 0);
    EXPECT_GT(capabilities.dac_resolution_bits, 0);
    EXPECT_GT(capabilities.dma_channels, 0);
    EXPECT_GT(capabilities.timer_channels, 0);
    EXPECT_GT(capabilities.interrupt_priorities, 0);
}

TEST_F(HALIntegrationTest, SensorConnectionTest) {
    auto sensor = std::make_shared<autopilot::test::MockAirDataSensor>();
    sensor->set_sensor_id("TEST_AIR_DATA_001");
    
    uint32_t channel_id = 0;
    EXPECT_EQ(integration_->connect_sensor(sensor, channel_id), HALResult::SUCCESS);
    
    EXPECT_EQ(integration_->start_data_acquisition(channel_id), HALResult::SUCCESS);
    
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    
    SensorData data;
    EXPECT_EQ(integration_->read_sensor_data(channel_id, data), HALResult::SUCCESS);
    
    EXPECT_EQ(integration_->stop_data_acquisition(channel_id), HALResult::SUCCESS);
    
    EXPECT_EQ(integration_->disconnect_sensor(channel_id), HALResult::SUCCESS);
}

TEST_F(HALIntegrationTest, MultipleSensorTest) {
    auto air_data_sensor = std::make_shared<autopilot::test::MockAirDataSensor>();
    air_data_sensor->set_sensor_id("AIR_DATA_001");
    
    auto inertial_sensor = std::make_shared<autopilot::test::MockInertialSensor>();
    inertial_sensor->set_sensor_id("INERTIAL_001");
    
    EXPECT_EQ(integration_->connect_sensor(air_data_sensor, 0), HALResult::SUCCESS);
    EXPECT_EQ(integration_->connect_sensor(inertial_sensor, 1), HALResult::SUCCESS);
    
    EXPECT_EQ(integration_->start_data_acquisition(0), HALResult::SUCCESS);
    EXPECT_EQ(integration_->start_data_acquisition(1), HALResult::SUCCESS);
    
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    
    SensorData air_data, inertial_data;
    EXPECT_EQ(integration_->read_sensor_data(0, air_data), HALResult::SUCCESS);
    EXPECT_EQ(integration_->read_sensor_data(1, inertial_data), HALResult::SUCCESS);
    
    EXPECT_EQ(air_data.sensor_type, SensorType::AIR_DATA);
    EXPECT_EQ(inertial_data.sensor_type, SensorType::INERTIAL);
}

TEST_F(HALIntegrationTest, RedundancyConfigurationTest) {
    auto primary_sensor = std::make_shared<autopilot::test::MockAirDataSensor>();
    primary_sensor->set_sensor_id("PRIMARY_001");
    
    auto backup_sensor = std::make_shared<autopilot::test::MockAirDataSensor>();
    backup_sensor->set_sensor_id("BACKUP_001");
    
    EXPECT_EQ(integration_->connect_sensor(primary_sensor, 0), HALResult::SUCCESS);
    EXPECT_EQ(integration_->connect_sensor(backup_sensor, 1), HALResult::SUCCESS);
    
    EXPECT_EQ(integration_->configure_redundancy(0, 1), HALResult::SUCCESS);
    
    EXPECT_EQ(integration_->switch_to_backup(0), HALResult::SUCCESS);
}

TEST_F(HALIntegrationTest, SystemTestExecution) {
    EXPECT_EQ(integration_->perform_system_test(), HALResult::SUCCESS);
}

TEST_F(HALIntegrationTest, ErrorHandlingTest) {
    EXPECT_EQ(integration_->connect_sensor(nullptr, 0), HALResult::ERROR_INVALID_PARAMETER);
    
    EXPECT_EQ(integration_->start_data_acquisition(99), HALResult::ERROR_INVALID_PARAMETER);
    
    SensorData data;
    EXPECT_EQ(integration_->read_sensor_data(99, data), HALResult::ERROR_INVALID_PARAMETER);
}

TEST_F(HALIntegrationTest, ShutdownReinitializeTest) {
    EXPECT_EQ(integration_->shutdown(), HALResult::SUCCESS);
    EXPECT_FALSE(integration_->is_initialized());
    
    HALIntegration::IntegrationConfig config;
    config.platform = HardwarePlatform::SIMULATION;
    config.board_type = BoardType::SIMULATION_BOARD;
    config.enable_redundancy = false;
    config.enable_hardware_monitoring = false;
    
    EXPECT_EQ(integration_->initialize(config), HALResult::SUCCESS);
    EXPECT_TRUE(integration_->is_initialized());
}

TEST_F(HALIntegrationTest, HardwareResourceAccessTest) {
    auto hal = integration_->get_hal();
    ASSERT_NE(hal, nullptr);
    
    auto platform_hal = std::dynamic_pointer_cast<platform::SimulationHAL>(hal);
    ASSERT_NE(platform_hal, nullptr);
    
    auto timer = platform_hal->get_timer(TimerChannel::TIMER_0);
    ASSERT_NE(timer, nullptr);
    
    HardwareTimer::TimerConfig timer_config;
    timer_config.channel = TimerChannel::TIMER_0;
    timer_config.mode = HardwareTimer::TimerMode::PERIODIC;
    timer_config.period = 1000;
    timer_config.enable_interrupt = false;
    
    EXPECT_EQ(timer->configure(timer_config), HALResult::SUCCESS);
    EXPECT_EQ(timer->start(), HALResult::SUCCESS);
    EXPECT_TRUE(timer->is_running());
    EXPECT_EQ(timer->stop(), HALResult::SUCCESS);
    
    auto interrupt_controller = platform_hal->get_interrupt_controller();
    ASSERT_NE(interrupt_controller, nullptr);
    EXPECT_TRUE(interrupt_controller->are_interrupts_enabled());
    
    auto dma_controller = platform_hal->get_dma_controller();
    ASSERT_NE(dma_controller, nullptr);
    EXPECT_GT(dma_controller->get_available_channels(), 0);
}

TEST_F(HALIntegrationTest, MemoryProtectionTest) {
    auto hal = integration_->get_hal();
    auto platform_hal = std::dynamic_pointer_cast<platform::SimulationHAL>(hal);
    auto mpu = platform_hal->get_mpu();
    ASSERT_NE(mpu, nullptr);
    
    MemoryProtectionUnit::RegionConfig region;
    region.region_number = 0;
    region.base_address = 0x20000000;
    region.size = 0x10000;
    region.permission = MemoryProtectionUnit::AccessPermission::READ_WRITE;
    region.attribute = MemoryProtectionUnit::MemoryAttribute::NORMAL_CACHEABLE_WB;
    region.shareability = MemoryProtectionUnit::ShareabilityDomain::NON_SHAREABLE;
    region.enable = true;
    
    EXPECT_EQ(mpu->configure_region(region), HALResult::SUCCESS);
    EXPECT_EQ(mpu->enable_region(0), HALResult::SUCCESS);
    EXPECT_TRUE(mpu->is_region_enabled(0));
    
    EXPECT_TRUE(mpu->is_address_valid(0x20000000, MemoryProtectionUnit::AccessPermission::READ_WRITE));
    EXPECT_FALSE(mpu->is_address_valid(0x30000000, MemoryProtectionUnit::AccessPermission::READ_WRITE));
}

TEST_F(HALIntegrationTest, PerformanceMetricsTest) {
    auto sensor = std::make_shared<autopilot::test::MockInertialSensor>();
    sensor->set_sensor_id("PERF_TEST_001");
    
    ASSERT_EQ(integration_->connect_sensor(sensor, 0), HALResult::SUCCESS);
    ASSERT_EQ(integration_->start_data_acquisition(0), HALResult::SUCCESS);
    
    const int num_samples = 100;
    auto start_time = std::chrono::high_resolution_clock::now();
    
    for (int i = 0; i < num_samples; ++i) {
        SensorData data;
        EXPECT_EQ(integration_->read_sensor_data(0, data), HALResult::SUCCESS);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    
    auto end_time = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
    
    double samples_per_second = (num_samples * 1000.0) / duration.count();
    EXPECT_GT(samples_per_second, 40.0);
}

} // namespace test
} // namespace hal
} // namespace autopilot