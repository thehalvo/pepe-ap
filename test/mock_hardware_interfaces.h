#ifndef MOCK_HARDWARE_INTERFACES_H
#define MOCK_HARDWARE_INTERFACES_H

#include <chrono>
#include <functional>
#include <memory>
#include <random>
#include <vector>
#include <thread>

#include "ap_types.h"
#include "sensor_interface.h"
#include "control_laws.h"
#include "flight_control_computer.h"

namespace ap {
namespace test {

class MockAirDataSensor : public AirDataSensor {
public:
    MockAirDataSensor() : initialized_(false), valid_(true), fail_next_(false),
        airspeed_(250.0), altitude_(10000.0), aoa_(5.0), sideslip_(0.0),
        noise_enabled_(false), noise_std_dev_(0.0), read_delay_ms_(0) {
        last_update_time_ = std::chrono::steady_clock::now();
        sensor_name_ = "MockAirDataSensor";
        sensor_type_ = "AIR_DATA";
    }

    StatusCode initialize() override {
        initialized_ = true;
        return StatusCode::OK;
    }

    StatusCode read() override {
        if (read_delay_ms_ > 0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(read_delay_ms_));
        }

        if (fail_next_) {
            valid_ = false;
            fail_next_ = false;
            return StatusCode::ERROR_SENSOR_FAILURE;
        }

        last_update_time_ = std::chrono::steady_clock::now();
        return StatusCode::OK;
    }

    bool isValid() const override {
        return valid_ && initialized_;
    }

    std::chrono::steady_clock::time_point getLastUpdateTime() const override {
        return last_update_time_;
    }

    Knots getAirspeed() const override {
        return applyNoise(airspeed_);
    }

    Feet getAltitude() const override {
        return applyNoise(altitude_);
    }

    Degrees getAngleOfAttack() const override {
        return applyNoise(aoa_);
    }

    Degrees getSideslipAngle() const override {
        return applyNoise(sideslip_);
    }

    void setAirspeed(Knots speed) { airspeed_ = speed; }
    void setAltitude(Feet alt) { altitude_ = alt; }
    void setAngleOfAttack(Degrees aoa) { aoa_ = aoa; }
    void setSideslipAngle(Degrees sideslip) { sideslip_ = sideslip; }
    void setValid(bool valid) { valid_ = valid; }
    void setFailNext(bool fail) { fail_next_ = fail; }
    void setReadDelay(int ms) { read_delay_ms_ = ms; }
    void enableNoise(bool enable, double std_dev = 1.0) {
        noise_enabled_ = enable;
        noise_std_dev_ = std_dev;
    }
    void simulateFailure() { frozen_ = true; }
    void clearFailure() { frozen_ = false; }

private:
    double applyNoise(double value) const {
        if (!noise_enabled_) return value;
        static std::default_random_engine gen;
        std::normal_distribution<double> dist(0.0, noise_std_dev_);
        return value + dist(gen);
    }

    bool initialized_;
    bool valid_;
    bool fail_next_;
    bool frozen_ = false;
    Knots airspeed_;
    Feet altitude_;
    Degrees aoa_;
    Degrees sideslip_;
    bool noise_enabled_;
    double noise_std_dev_;
    int read_delay_ms_;
    std::chrono::steady_clock::time_point last_update_time_;
};

class MockInertialSensor : public InertialSensor {
public:
    MockInertialSensor() : initialized_(false), valid_(true), fail_next_(false),
        pitch_rate_(0.0), roll_rate_(0.0), yaw_rate_(0.0),
        nx_(0.0), ny_(0.0), nz_(1.0),
        noise_enabled_(false), noise_std_dev_(0.0), read_delay_ms_(0) {
        attitude_.pitch = 0.0;
        attitude_.roll = 0.0;
        attitude_.yaw = 0.0;
        last_update_time_ = std::chrono::steady_clock::now();
        sensor_name_ = "MockInertialSensor";
        sensor_type_ = "INERTIAL";
    }

    StatusCode initialize() override {
        initialized_ = true;
        return StatusCode::OK;
    }

    StatusCode read() override {
        if (read_delay_ms_ > 0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(read_delay_ms_));
        }

        if (fail_next_) {
            valid_ = false;
            fail_next_ = false;
            return StatusCode::ERROR_SENSOR_FAILURE;
        }

        last_update_time_ = std::chrono::steady_clock::now();
        return StatusCode::OK;
    }

    bool isValid() const override {
        return valid_ && initialized_;
    }

    std::chrono::steady_clock::time_point getLastUpdateTime() const override {
        return last_update_time_;
    }

    Attitude getAttitude() const override {
        Attitude att = attitude_;
        if (noise_enabled_) {
            static std::default_random_engine gen;
            std::normal_distribution<double> dist(0.0, noise_std_dev_);
            att.pitch += dist(gen);
            att.roll += dist(gen);
            att.yaw += dist(gen);
        }
        return att;
    }

    void getAngularRates(DegreesPerSecond& pitch_rate, DegreesPerSecond& roll_rate,
                         DegreesPerSecond& yaw_rate) const override {
        pitch_rate = pitch_rate_;
        roll_rate = roll_rate_;
        yaw_rate = yaw_rate_;
    }

    void getAccelerations(double& nx, double& ny, double& nz) const override {
        nx = nx_;
        ny = ny_;
        nz = nz_;
    }

    void setAttitude(const Attitude& att) { attitude_ = att; }
    void setAngularRates(double pitch, double roll, double yaw) {
        pitch_rate_ = pitch;
        roll_rate_ = roll;
        yaw_rate_ = yaw;
    }
    void setAccelerations(double nx, double ny, double nz) {
        nx_ = nx;
        ny_ = ny;
        nz_ = nz;
    }
    void setValid(bool valid) { valid_ = valid; }
    void setFailNext(bool fail) { fail_next_ = fail; }
    void setReadDelay(int ms) { read_delay_ms_ = ms; }
    void enableNoise(bool enable, double std_dev = 0.1) {
        noise_enabled_ = enable;
        noise_std_dev_ = std_dev;
    }
    void simulateFailure() { frozen_ = true; }
    void clearFailure() { frozen_ = false; }

private:
    bool initialized_;
    bool valid_;
    bool fail_next_;
    bool frozen_ = false;
    Attitude attitude_;
    DegreesPerSecond pitch_rate_;
    DegreesPerSecond roll_rate_;
    DegreesPerSecond yaw_rate_;
    double nx_, ny_, nz_;
    bool noise_enabled_;
    double noise_std_dev_;
    int read_delay_ms_;
    std::chrono::steady_clock::time_point last_update_time_;
};

class MockWeatherRadarSensor : public WeatherRadarSensor {
public:
    MockWeatherRadarSensor() : initialized_(false), valid_(true),
        radar_mode_("Weather"), radar_range_(160.0), radar_tilt_(0.0) {
        last_update_time_ = std::chrono::steady_clock::now();
        sensor_name_ = "MockWeatherRadar";
        sensor_type_ = "WEATHER_RADAR";
    }

    StatusCode initialize() override {
        initialized_ = true;
        return StatusCode::OK;
    }

    StatusCode read() override {
        last_update_time_ = std::chrono::steady_clock::now();
        return StatusCode::OK;
    }

    bool isValid() const override {
        return valid_ && initialized_;
    }

    std::chrono::steady_clock::time_point getLastUpdateTime() const override {
        return last_update_time_;
    }

    std::vector<WeatherCell> getWeatherCells() const override {
        return weather_cells_;
    }

    std::string getRadarMode() const override {
        return radar_mode_;
    }

    double getRadarRange() const override {
        return radar_range_;
    }

    Degrees getRadarTilt() const override {
        return radar_tilt_;
    }

    bool isWeatherHazardOnPath(double flight_path_azimuth, double lookahead_distance) const override {
        (void)flight_path_azimuth;
        (void)lookahead_distance;
        return hazard_on_path_;
    }

    int getMaxIntensityInSector(double azimuth_center, double azimuth_width, double max_range) const override {
        (void)azimuth_center;
        (void)azimuth_width;
        (void)max_range;
        return max_intensity_;
    }

    void setWeatherCells(const std::vector<WeatherCell>& cells) { weather_cells_ = cells; }
    void setRadarMode(const std::string& mode) { radar_mode_ = mode; }
    void setRadarRange(double range) { radar_range_ = range; }
    void setRadarTilt(Degrees tilt) { radar_tilt_ = tilt; }
    void setHazardOnPath(bool hazard) { hazard_on_path_ = hazard; }
    void setMaxIntensity(int intensity) { max_intensity_ = intensity; }
    void setValid(bool valid) { valid_ = valid; }

private:
    bool initialized_;
    bool valid_;
    std::vector<WeatherCell> weather_cells_;
    std::string radar_mode_;
    double radar_range_;
    Degrees radar_tilt_;
    bool hazard_on_path_ = false;
    int max_intensity_ = 0;
    std::chrono::steady_clock::time_point last_update_time_;
};

class MockRadioAltimeterSensor : public RadioAltimeterSensor {
public:
    MockRadioAltimeterSensor() : initialized_(false), valid_(true),
        radio_altitude_(0.0), altitude_rate_(0.0), in_valid_range_(true),
        confidence_(1.0), ground_proximity_warning_(false) {
        last_update_time_ = std::chrono::steady_clock::now();
        sensor_name_ = "MockRadioAltimeter";
        sensor_type_ = "RADIO_ALTIMETER";
    }

    StatusCode initialize() override {
        initialized_ = true;
        return StatusCode::OK;
    }

    StatusCode read() override {
        last_update_time_ = std::chrono::steady_clock::now();
        return StatusCode::OK;
    }

    bool isValid() const override {
        return valid_ && initialized_;
    }

    std::chrono::steady_clock::time_point getLastUpdateTime() const override {
        return last_update_time_;
    }

    Feet getRadioAltitude() const override {
        return radio_altitude_;
    }

    double getRadioAltitudeRate() const override {
        return altitude_rate_;
    }

    bool isInValidRange() const override {
        return in_valid_range_;
    }

    double getMeasurementConfidence() const override {
        return confidence_;
    }

    bool isAtDecisionHeight(Feet decision_height) const override {
        return radio_altitude_ <= decision_height;
    }

    bool getGroundProximityWarning() const override {
        return ground_proximity_warning_;
    }

    void setRadioAltitude(Feet alt) { radio_altitude_ = alt; }
    void setAltitudeRate(double rate) { altitude_rate_ = rate; }
    void setInValidRange(bool valid) { in_valid_range_ = valid; }
    void setConfidence(double conf) { confidence_ = conf; }
    void setGroundProximityWarning(bool warning) { ground_proximity_warning_ = warning; }
    void setValid(bool valid) { valid_ = valid; }

private:
    bool initialized_;
    bool valid_;
    Feet radio_altitude_;
    double altitude_rate_;
    bool in_valid_range_;
    double confidence_;
    bool ground_proximity_warning_;
    std::chrono::steady_clock::time_point last_update_time_;
};

class MockWindshearDetectionSensor : public WindshearDetectionSensor {
public:
    MockWindshearDetectionSensor() : initialized_(false), valid_(true) {
        windshear_data_.severity = NO_WINDSHEAR;
        windshear_data_.intensity_knots = 0.0;
        windshear_data_.gradient_per_100ft = 0.0;
        windshear_data_.wind_direction_deg = 0.0;
        windshear_data_.distance_nm = 0.0;
        windshear_data_.altitude_agl_ft = 0.0;
        windshear_data_.microburst_detected = false;
        windshear_data_.wind_gusts_detected = false;
        last_update_time_ = std::chrono::steady_clock::now();
        sensor_name_ = "MockWindshearDetection";
        sensor_type_ = "WINDSHEAR";
    }

    StatusCode initialize() override {
        initialized_ = true;
        return StatusCode::OK;
    }

    StatusCode read() override {
        last_update_time_ = std::chrono::steady_clock::now();
        return StatusCode::OK;
    }

    bool isValid() const override {
        return valid_ && initialized_;
    }

    std::chrono::steady_clock::time_point getLastUpdateTime() const override {
        return last_update_time_;
    }

    WindshearData getWindshearData() const override {
        return windshear_data_;
    }

    bool isWindshearWarningActive() const override {
        return windshear_data_.severity >= WARNING;
    }

    bool isWindshearCautionActive() const override {
        return windshear_data_.severity >= CAUTION;
    }

    std::string getWindshearEscapeGuidance(Knots current_airspeed, Feet current_altitude) const override {
        (void)current_airspeed;
        (void)current_altitude;
        if (windshear_data_.severity >= WARNING) {
            return "WINDSHEAR ESCAPE: Firewall thrust, rotate to 15 degrees pitch";
        }
        return "";
    }

    bool isInWindshearPronePhase(const std::string& flight_phase, Feet altitude_agl) const override {
        return (flight_phase == "TAKEOFF" || flight_phase == "APPROACH") && altitude_agl < 1500.0;
    }

    WindshearData getPredictiveWindshearData(double lookahead_distance) const override {
        (void)lookahead_distance;
        return predictive_data_;
    }

    void setWindshearData(const WindshearData& data) { windshear_data_ = data; }
    void setPredictiveData(const WindshearData& data) { predictive_data_ = data; }
    void setValid(bool valid) { valid_ = valid; }

private:
    bool initialized_;
    bool valid_;
    WindshearData windshear_data_;
    WindshearData predictive_data_;
    std::chrono::steady_clock::time_point last_update_time_;
};

class MockTimingSource {
public:
    explicit MockTimingSource(double rate_hz = 50.0)
        : rate_hz_(rate_hz), running_(false) {}

    void start() { running_ = true; }
    void stop() { running_ = false; }
    bool isRunning() const { return running_; }
    double getRateHz() const { return rate_hz_; }
    void setRateHz(double rate) { rate_hz_ = rate; }

private:
    double rate_hz_;
    bool running_;
};

class MockHardwareFactory {
public:
    static std::shared_ptr<MockAirDataSensor> createMockAirDataSensor(const std::string& config = "normal") {
        auto sensor = std::make_shared<MockAirDataSensor>();
        sensor->initialize();
        if (config == "normal") {
            sensor->setAirspeed(250.0);
            sensor->setAltitude(10000.0);
            sensor->setAngleOfAttack(5.0);
            sensor->setSideslipAngle(0.0);
        }
        return sensor;
    }

    static std::shared_ptr<MockInertialSensor> createMockInertialSensor(const std::string& config = "normal") {
        auto sensor = std::make_shared<MockInertialSensor>();
        sensor->initialize();
        if (config == "normal") {
            Attitude att;
            att.pitch = 2.0;
            att.roll = 0.0;
            att.yaw = 45.0;
            sensor->setAttitude(att);
            sensor->setAngularRates(0.0, 0.0, 0.0);
            sensor->setAccelerations(0.0, 0.0, 1.0);
        }
        return sensor;
    }

    static std::shared_ptr<FlightControlComputer> createMockFlightControlComputer(const std::string& config = "normal") {
        (void)config;
        return std::make_shared<FlightControlComputer>(50.0);
    }

    static std::shared_ptr<MockTimingSource> createMockTimingSource(double rate_hz) {
        return std::make_shared<MockTimingSource>(rate_hz);
    }

    static void configureForNormalFlight(
            std::shared_ptr<MockAirDataSensor> air_sensor,
            std::shared_ptr<MockInertialSensor> inertial_sensor,
            std::shared_ptr<FlightControlComputer> fcc) {
        (void)fcc;
        if (air_sensor) {
            air_sensor->setAirspeed(250.0);
            air_sensor->setAltitude(10000.0);
            air_sensor->setAngleOfAttack(5.0);
        }
        if (inertial_sensor) {
            Attitude att;
            att.pitch = 2.0;
            att.roll = 0.0;
            att.yaw = 45.0;
            inertial_sensor->setAttitude(att);
        }
    }

    static void configureForApproachToStall(
            std::shared_ptr<MockAirDataSensor> air_sensor,
            std::shared_ptr<MockInertialSensor> inertial_sensor,
            std::shared_ptr<FlightControlComputer> fcc) {
        (void)fcc;
        if (air_sensor) {
            air_sensor->setAirspeed(120.0);
            air_sensor->setAltitude(5000.0);
            air_sensor->setAngleOfAttack(14.0);
        }
        if (inertial_sensor) {
            Attitude att;
            att.pitch = 10.0;
            att.roll = 0.0;
            att.yaw = 45.0;
            inertial_sensor->setAttitude(att);
        }
    }

    static void configureForSensorFailure(
            std::shared_ptr<MockAirDataSensor> air_sensor,
            std::shared_ptr<MockInertialSensor> inertial_sensor,
            std::shared_ptr<FlightControlComputer> fcc) {
        (void)fcc;
        if (air_sensor) {
            air_sensor->setValid(false);
        }
        if (inertial_sensor) {
            inertial_sensor->setValid(false);
        }
    }
};

} // namespace test
} // namespace ap

#endif // MOCK_HARDWARE_INTERFACES_H
