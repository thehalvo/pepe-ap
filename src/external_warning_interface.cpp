#include "external_warning_interface.h"
#include "logger.h"
#include <algorithm>
#include <sstream>

namespace ap {

StandardExternalWarningInterface::StandardExternalWarningInterface() 
    : last_performance_check_(std::chrono::steady_clock::now()) {
}

StandardExternalWarningInterface::~StandardExternalWarningInterface() {
    if (initialized_) {
        shutdown();
    }
}

StatusCode StandardExternalWarningInterface::initialize(const ExternalWarningConfig& config) {
    std::lock_guard<std::mutex> lock(warnings_mutex_);
    
    if (initialized_) {
        LOG_WARNING("External warning interface already initialized");
        return StatusCode::ALREADY_INITIALIZED;
    }
    
    config_ = config;
    
    // Initialize ARINC 429 interface for external communication
    avionics::ARINC429Interface::Config arinc_config;
    arinc_config.data_rate = avionics::ARINC429DataRate::LOW_SPEED;
    arinc_config.port_name = "EXTERNAL_WARNING_BUS";
    arinc_config.enable_bit_monitoring = true;
    arinc_config.enable_performance_monitoring = config.enable_performance_monitoring;
    arinc_config.fault_detection_timeout = std::chrono::milliseconds(200);
    
    arinc429_ = avionics::createARINC429Interface(arinc_config);
    if (!arinc429_) {
        LOG_ERROR("Failed to create ARINC 429 interface");
        return StatusCode::INITIALIZATION_FAILED;
    }
    
    StatusCode status = arinc429_->initialize();
    if (status != StatusCode::SUCCESS) {
        LOG_ERROR("Failed to initialize ARINC 429 interface: " + toString(status));
        return status;
    }
    
    // Register handlers for crew acknowledgment messages
    avionics::ARINC429LabelHandler ack_handler(
        [this](const avionics::ARINC429Word& word) {
            processAcknowledgment(static_cast<avionics::ARINC429Label>(279), word);
        },
        std::chrono::milliseconds(100),
        true // Critical for crew acknowledgment
    );
    
    status = arinc429_->registerLabelHandler(
        static_cast<avionics::ARINC429Label>(279), // ACK label
        ack_handler
    );
    
    if (status != StatusCode::SUCCESS) {
        LOG_ERROR("Failed to register acknowledgment handler: " + toString(status));
        return status;
    }
    
    // Initialize performance metrics
    metrics_ = {};
    metrics_.timing_compliant = true;
    
    // Clear discrete state
    current_discrete_ = {};
    
    initialized_ = true;
    healthy_ = true;
    
    LOG_INFO("External warning interface initialized successfully");
    return StatusCode::SUCCESS;
}

StatusCode StandardExternalWarningInterface::shutdown() {
    std::lock_guard<std::mutex> lock(warnings_mutex_);
    
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    // Clear all active warnings
    active_warnings_.clear();
    
    // Clear discrete state
    current_discrete_ = {};
    updateDiscreteWord(current_discrete_);
    
    // Shutdown ARINC interface
    if (arinc429_) {
        arinc429_->shutdown();
        arinc429_.reset();
    }
    
    initialized_ = false;
    
    LOG_INFO("External warning interface shut down");
    return StatusCode::SUCCESS;
}

StatusCode StandardExternalWarningInterface::registerWarning(
    const std::string& warning_id,
    MasterCautionPriority priority,
    const std::string& message) {
    
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    std::lock_guard<std::mutex> lock(warnings_mutex_);
    
    MasterWarningEvent event;
    event.event_id = warning_id;
    event.priority = priority;
    event.message = message;
    event.system_id = "AUTOPILOT";
    event.source_subsystem = Subsystem::AUTOPILOT;
    
    registered_warnings_[warning_id] = event;
    
    LOG_INFO("Registered external warning: " + warning_id + " - " + message);
    return StatusCode::SUCCESS;
}

StatusCode StandardExternalWarningInterface::activateWarning(
    const std::string& warning_id,
    const std::unordered_map<std::string, std::string>& context) {
    
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    std::unique_lock<std::mutex> lock(warnings_mutex_);
    
    auto reg_it = registered_warnings_.find(warning_id);
    if (reg_it == registered_warnings_.end()) {
        LOG_ERROR("Attempting to activate unregistered warning: " + warning_id);
        return StatusCode::INVALID_PARAMETER;
    }
    
    // Create active warning event
    MasterWarningEvent event = reg_it->second;
    event.timestamp = std::chrono::steady_clock::now();
    event.active = true;
    event.acknowledged = false;
    
    // Add context information
    if (context.find("fault_code") != context.end()) {
        event.fault_code = context.at("fault_code");
    }
    
    // Store in active warnings
    active_warnings_[warning_id] = event;
    
    // Update discrete bits based on priority and type
    {
        std::lock_guard<std::mutex> discrete_lock(discrete_mutex_);
        
        if (event.priority == MasterCautionPriority::WARNING) {
            current_discrete_.discrete.bits.master_warning = 1;
            
            // Set specific warning bits based on warning ID
            if (warning_id.find("STALL") != std::string::npos) {
                current_discrete_.discrete.bits.stall_warning = 1;
            } else if (warning_id.find("OVERSPEED") != std::string::npos) {
                current_discrete_.discrete.bits.overspeed_warning = 1;
            } else if (warning_id.find("ENVELOPE") != std::string::npos) {
                current_discrete_.discrete.bits.envelope_alert = 1;
            } else {
                current_discrete_.discrete.bits.autopilot_warning = 1;
            }
        } else if (event.priority == MasterCautionPriority::CAUTION) {
            current_discrete_.discrete.bits.master_caution = 1;
            current_discrete_.discrete.bits.autopilot_caution = 1;
            
            if (warning_id.find("SENSOR") != std::string::npos) {
                current_discrete_.discrete.bits.sensor_fault = 1;
            } else if (warning_id.find("FCC") != std::string::npos) {
                current_discrete_.discrete.bits.fcc_fault = 1;
            }
        }
    }
    
    // Transmit warning status
    StatusCode status = transmitWarningStatus(event);
    if (status != StatusCode::SUCCESS) {
        LOG_ERROR("Failed to transmit warning status: " + toString(status));
        healthy_ = false;
    }
    
    // Update master lights
    status = updateMasterLights();
    if (status != StatusCode::SUCCESS) {
        LOG_ERROR("Failed to update master lights: " + toString(status));
    }
    
    // Update metrics
    {
        std::lock_guard<std::mutex> metrics_lock(metrics_mutex_);
        metrics_.warnings_transmitted++;
    }
    
    // Notify callbacks
    lock.unlock();
    {
        std::lock_guard<std::mutex> cb_lock(callback_mutex_);
        for (const auto& [id, callback] : callbacks_) {
            callback(event);
        }
    }
    
    LOG_WARNING("Activated external warning: " + warning_id + " - " + event.message);
    return StatusCode::SUCCESS;
}

StatusCode StandardExternalWarningInterface::deactivateWarning(const std::string& warning_id) {
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    std::unique_lock<std::mutex> lock(warnings_mutex_);
    
    auto it = active_warnings_.find(warning_id);
    if (it == active_warnings_.end()) {
        LOG_WARNING("Attempting to deactivate inactive warning: " + warning_id);
        return StatusCode::INVALID_STATE;
    }
    
    // Mark as inactive
    it->second.active = false;
    
    // Remove from active warnings
    MasterWarningEvent event = it->second;
    active_warnings_.erase(it);
    
    // Update discrete bits
    {
        std::lock_guard<std::mutex> discrete_lock(discrete_mutex_);
        
        // Clear specific warning bits
        if (warning_id.find("STALL") != std::string::npos) {
            current_discrete_.discrete.bits.stall_warning = 0;
        } else if (warning_id.find("OVERSPEED") != std::string::npos) {
            current_discrete_.discrete.bits.overspeed_warning = 0;
        } else if (warning_id.find("ENVELOPE") != std::string::npos) {
            current_discrete_.discrete.bits.envelope_alert = 0;
        } else if (warning_id.find("SENSOR") != std::string::npos) {
            current_discrete_.discrete.bits.sensor_fault = 0;
        } else if (warning_id.find("FCC") != std::string::npos) {
            current_discrete_.discrete.bits.fcc_fault = 0;
        }
        
        // Check if any warnings/cautions remain active
        bool has_warning = false;
        bool has_caution = false;
        
        for (const auto& [id, warning] : active_warnings_) {
            if (warning.active) {
                if (warning.priority == MasterCautionPriority::WARNING) {
                    has_warning = true;
                } else if (warning.priority == MasterCautionPriority::CAUTION) {
                    has_caution = true;
                }
            }
        }
        
        current_discrete_.discrete.bits.master_warning = has_warning ? 1 : 0;
        current_discrete_.discrete.bits.master_caution = has_caution ? 1 : 0;
        current_discrete_.discrete.bits.autopilot_warning = has_warning ? 1 : 0;
        current_discrete_.discrete.bits.autopilot_caution = has_caution ? 1 : 0;
    }
    
    // Transmit updated status
    StatusCode status = updateMasterLights();
    if (status != StatusCode::SUCCESS) {
        LOG_ERROR("Failed to update master lights after deactivation: " + toString(status));
    }
    
    // Notify callbacks
    lock.unlock();
    {
        std::lock_guard<std::mutex> cb_lock(callback_mutex_);
        for (const auto& [id, callback] : callbacks_) {
            callback(event);
        }
    }
    
    LOG_INFO("Deactivated external warning: " + warning_id);
    return StatusCode::SUCCESS;
}

StatusCode StandardExternalWarningInterface::acknowledgeWarning(const std::string& warning_id) {
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    std::lock_guard<std::mutex> lock(warnings_mutex_);
    
    auto it = active_warnings_.find(warning_id);
    if (it == active_warnings_.end()) {
        LOG_WARNING("Attempting to acknowledge inactive warning: " + warning_id);
        return StatusCode::INVALID_STATE;
    }
    
    // Calculate response time
    auto now = std::chrono::steady_clock::now();
    it->second.response_time = std::chrono::duration_cast<std::chrono::milliseconds>(
        now - it->second.timestamp);
    it->second.acknowledged = true;
    
    // Update metrics
    {
        std::lock_guard<std::mutex> metrics_lock(metrics_mutex_);
        metrics_.warnings_acknowledged++;
    }
    
    // Check timing compliance
    if (it->second.response_time > config_.max_acknowledgment_time) {
        LOG_WARNING("Warning acknowledgment exceeded maximum time: " + 
                   std::to_string(it->second.response_time.count()) + "ms");
    }
    
    LOG_INFO("Acknowledged external warning: " + warning_id + 
             " (response time: " + std::to_string(it->second.response_time.count()) + "ms)");
    
    return StatusCode::SUCCESS;
}

std::vector<MasterWarningEvent> StandardExternalWarningInterface::getActiveWarnings() const {
    std::lock_guard<std::mutex> lock(warnings_mutex_);
    
    std::vector<MasterWarningEvent> result;
    result.reserve(active_warnings_.size());
    
    for (const auto& [id, event] : active_warnings_) {
        if (event.active) {
            result.push_back(event);
        }
    }
    
    // Sort by priority and timestamp
    std::sort(result.begin(), result.end(), 
        [](const MasterWarningEvent& a, const MasterWarningEvent& b) {
            if (a.priority != b.priority) {
                return static_cast<int>(a.priority) > static_cast<int>(b.priority);
            }
            return a.timestamp < b.timestamp;
        });
    
    return result;
}

StatusCode StandardExternalWarningInterface::updateDiscreteWord(const MasterCautionDiscrete& discrete) {
    if (!initialized_ || !arinc429_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    std::lock_guard<std::mutex> lock(discrete_mutex_);
    current_discrete_ = discrete;
    
    // Transmit discrete word via ARINC 429
    avionics::ARINC429Word word;
    word.setLabel(static_cast<uint8_t>(config_.system_status_label));
    word.setData(discrete.discrete.raw);
    word.setSSM(static_cast<uint8_t>(avionics::ARINC429SSM::NORMAL_OPERATION));
    word.calculateParity();
    
    auto start_time = std::chrono::steady_clock::now();
    StatusCode status = arinc429_->transmitWord(word);
    auto end_time = std::chrono::steady_clock::now();
    
    if (status != StatusCode::SUCCESS) {
        LOG_ERROR("Failed to transmit discrete word: " + toString(status));
        {
            std::lock_guard<std::mutex> metrics_lock(metrics_mutex_);
            metrics_.transmission_errors++;
        }
        return status;
    }
    
    // Check timing compliance
    auto latency = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
    if (latency > config_.max_propagation_delay) {
        LOG_WARNING("Discrete word transmission exceeded maximum delay: " + 
                   std::to_string(latency.count()) + "ms");
        {
            std::lock_guard<std::mutex> metrics_lock(metrics_mutex_);
            metrics_.timing_compliant = false;
        }
    }
    
    return StatusCode::SUCCESS;
}

StatusCode StandardExternalWarningInterface::processCASCommands() {
    // Process any pending commands from Crew Alerting System
    // This would typically involve reading from ARINC 429 bus
    // and processing crew inputs (acknowledgments, inhibits, etc.)
    
    if (!initialized_ || !arinc429_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    // Check for any pending acknowledgments or commands
    avionics::ARINC429Word word;
    StatusCode status = arinc429_->receiveWord(word, std::chrono::milliseconds(10));
    
    while (status == StatusCode::SUCCESS) {
        // Process based on label
        avionics::ARINC429Label label = static_cast<avionics::ARINC429Label>(word.getLabel());
        
        if (label == static_cast<avionics::ARINC429Label>(279)) { // ACK label
            processAcknowledgment(label, word);
        }
        
        // Try to receive next word
        status = arinc429_->receiveWord(word, std::chrono::milliseconds(10));
    }
    
    return StatusCode::SUCCESS;
}

int StandardExternalWarningInterface::registerStateChangeCallback(
    std::function<void(const MasterWarningEvent&)> callback) {
    
    std::lock_guard<std::mutex> lock(callback_mutex_);
    int id = next_callback_id_++;
    callbacks_[id] = callback;
    return id;
}

bool StandardExternalWarningInterface::unregisterStateChangeCallback(int callback_id) {
    std::lock_guard<std::mutex> lock(callback_mutex_);
    return callbacks_.erase(callback_id) > 0;
}

StatusCode StandardExternalWarningInterface::performBuiltInTest() {
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    LOG_INFO("Starting external warning interface built-in test");
    test_mode_ = true;
    
    // Test ARINC 429 interface
    if (!arinc429_->isHealthy()) {
        LOG_ERROR("ARINC 429 interface health check failed");
        test_mode_ = false;
        return StatusCode::SELF_TEST_FAILED;
    }
    
    StatusCode status = arinc429_->runBuiltInTest();
    if (status != StatusCode::SUCCESS) {
        LOG_ERROR("ARINC 429 built-in test failed: " + toString(status));
        test_mode_ = false;
        return status;
    }
    
    // Test warning activation/deactivation cycle
    std::string test_id = "BIT_TEST_WARNING";
    status = registerWarning(test_id, MasterCautionPriority::CAUTION, "Built-in test warning");
    if (status != StatusCode::SUCCESS) {
        LOG_ERROR("Failed to register test warning: " + toString(status));
        test_mode_ = false;
        return status;
    }
    
    // Activate test warning
    status = activateWarning(test_id);
    if (status != StatusCode::SUCCESS) {
        LOG_ERROR("Failed to activate test warning: " + toString(status));
        test_mode_ = false;
        return status;
    }
    
    // Verify discrete bits are set
    {
        std::lock_guard<std::mutex> lock(discrete_mutex_);
        if (!current_discrete_.discrete.bits.master_caution || 
            !current_discrete_.discrete.bits.autopilot_caution) {
            LOG_ERROR("Discrete bits not properly set during test");
            test_mode_ = false;
            return StatusCode::SELF_TEST_FAILED;
        }
    }
    
    // Deactivate test warning
    status = deactivateWarning(test_id);
    if (status != StatusCode::SUCCESS) {
        LOG_ERROR("Failed to deactivate test warning: " + toString(status));
        test_mode_ = false;
        return status;
    }
    
    // Verify discrete bits are cleared
    {
        std::lock_guard<std::mutex> lock(discrete_mutex_);
        if (current_discrete_.discrete.bits.master_caution || 
            current_discrete_.discrete.bits.autopilot_caution) {
            LOG_ERROR("Discrete bits not properly cleared during test");
            test_mode_ = false;
            return StatusCode::SELF_TEST_FAILED;
        }
    }
    
    // Remove test warning
    {
        std::lock_guard<std::mutex> lock(warnings_mutex_);
        registered_warnings_.erase(test_id);
    }
    
    test_mode_ = false;
    LOG_INFO("External warning interface built-in test passed");
    return StatusCode::SUCCESS;
}

bool StandardExternalWarningInterface::isHealthy() const {
    if (!initialized_) {
        return false;
    }
    
    // Check ARINC interface health
    if (!arinc429_ || !arinc429_->isHealthy()) {
        return false;
    }
    
    // Check performance metrics
    {
        std::lock_guard<std::mutex> lock(metrics_mutex_);
        if (!metrics_.timing_compliant) {
            return false;
        }
        
        // Check error rate
        if (metrics_.warnings_transmitted > 0) {
            double error_rate = static_cast<double>(metrics_.transmission_errors) / 
                              static_cast<double>(metrics_.warnings_transmitted);
            if (error_rate > 0.01) { // 1% error rate threshold
                return false;
            }
        }
    }
    
    return healthy_.load();
}

StandardExternalWarningInterface::PerformanceMetrics 
StandardExternalWarningInterface::getPerformanceMetrics() const {
    std::lock_guard<std::mutex> lock(metrics_mutex_);
    return metrics_;
}

StatusCode StandardExternalWarningInterface::transmitWarningStatus(const MasterWarningEvent& event) {
    if (!arinc429_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    // Prepare ARINC 429 word for master caution/warning transmission
    avionics::ARINC429Word word;
    
    // Select label based on priority
    if (event.priority == MasterCautionPriority::WARNING) {
        word.setLabel(static_cast<uint8_t>(config_.master_warning_label));
    } else {
        word.setLabel(static_cast<uint8_t>(config_.master_caution_label));
    }
    
    // Encode warning data
    uint32_t data = 0;
    
    // Bits 0-7: Warning ID hash (simple hash for identification)
    uint8_t id_hash = 0;
    for (char c : event.event_id) {
        id_hash = static_cast<uint8_t>((id_hash * 31 + c) & 0xFF);
    }
    data |= id_hash;
    
    // Bits 8-9: Priority
    data |= (static_cast<uint32_t>(event.priority) & 0x3) << 8;
    
    // Bit 10: Active status
    data |= (event.active ? 1 : 0) << 10;
    
    // Bit 11: Acknowledged status
    data |= (event.acknowledged ? 1 : 0) << 11;
    
    // Bits 12-15: Source subsystem
    data |= (static_cast<uint32_t>(event.source_subsystem) & 0xF) << 12;
    
    // Bits 16-19: Reserved for fault code category
    if (!event.fault_code.empty()) {
        uint8_t fault_category = event.fault_code[0] & 0xF;
        data |= fault_category << 16;
    }
    
    word.setData(data);
    word.setSSM(static_cast<uint8_t>(avionics::ARINC429SSM::NORMAL_OPERATION));
    word.calculateParity();
    
    // Measure transmission latency
    auto start_time = std::chrono::steady_clock::now();
    StatusCode status = arinc429_->transmitWord(word);
    auto end_time = std::chrono::steady_clock::now();
    
    if (status != StatusCode::SUCCESS) {
        LOG_ERROR("Failed to transmit warning status: " + toString(status));
        return status;
    }
    
    // Update performance metrics
    auto latency_ms = std::chrono::duration<double, std::milli>(end_time - start_time).count();
    {
        std::lock_guard<std::mutex> metrics_lock(metrics_mutex_);
        metrics_.average_latency_ms = (metrics_.average_latency_ms * metrics_.warnings_transmitted + 
                                      latency_ms) / (metrics_.warnings_transmitted + 1);
        metrics_.max_latency_ms = std::max(metrics_.max_latency_ms, latency_ms);
        
        if (latency_ms > config_.max_propagation_delay.count()) {
            metrics_.timing_compliant = false;
            LOG_WARNING("Warning transmission exceeded maximum propagation delay: " + 
                       std::to_string(latency_ms) + "ms");
        }
    }
    
    // Transmit redundant copy if enabled
    if (config_.enable_redundant_transmission) {
        word.setSDI(1); // Mark as redundant copy
        status = arinc429_->transmitWord(word);
        if (status != StatusCode::SUCCESS) {
            LOG_WARNING("Failed to transmit redundant warning status: " + toString(status));
            // Don't fail the overall operation for redundant transmission failure
        }
    }
    
    return StatusCode::SUCCESS;
}

StatusCode StandardExternalWarningInterface::updateMasterLights() {
    if (!arinc429_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    std::lock_guard<std::mutex> lock(discrete_mutex_);
    
    // Update discrete word with current state
    return updateDiscreteWord(current_discrete_);
}

void StandardExternalWarningInterface::processAcknowledgment(
    avionics::ARINC429Label label, 
    const avionics::ARINC429Word& word) {
    
    // Extract acknowledgment data
    uint32_t data = word.getData();
    uint8_t id_hash = data & 0xFF;
    bool ack_all = (data >> 8) & 0x1;
    
    std::lock_guard<std::mutex> lock(warnings_mutex_);
    
    if (ack_all) {
        // Acknowledge all active warnings
        for (auto& [id, warning] : active_warnings_) {
            if (warning.active && !warning.acknowledged) {
                acknowledgeWarning(id);
            }
        }
        LOG_INFO("Acknowledged all active warnings via crew input");
    } else {
        // Find warning by hash
        for (auto& [id, warning] : active_warnings_) {
            uint8_t warning_hash = 0;
            for (char c : id) {
                warning_hash = static_cast<uint8_t>((warning_hash * 31 + c) & 0xFF);
            }
            
            if (warning_hash == id_hash && warning.active) {
                acknowledgeWarning(id);
                LOG_INFO("Acknowledged warning via crew input: " + id);
                break;
            }
        }
    }
}

void StandardExternalWarningInterface::monitorPerformance() {
    auto now = std::chrono::steady_clock::now();
    auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(
        now - last_performance_check_);
    
    if (elapsed.count() >= 60) { // Check every minute
        // Get ARINC 429 performance metrics
        auto arinc_metrics = arinc429_->getPerformanceMetrics();
        
        // Check for degraded performance
        if (arinc_metrics.getErrorRate() > config_.max_missed_update_rate) {
            LOG_WARNING("ARINC 429 error rate exceeds threshold: " + 
                       std::to_string(arinc_metrics.getErrorRate() * 100) + "%");
            healthy_ = false;
        }
        
        // Check timing compliance
        {
            std::lock_guard<std::mutex> lock(metrics_mutex_);
            if (metrics_.max_latency_ms > config_.max_latency_ms) {
                LOG_WARNING("Maximum latency exceeds configured limit: " + 
                           std::to_string(metrics_.max_latency_ms) + "ms");
                metrics_.timing_compliant = false;
            }
        }
        
        last_performance_check_ = now;
    }
}

bool StandardExternalWarningInterface::validateTiming(const MasterWarningEvent& event) const {
    auto now = std::chrono::steady_clock::now();
    auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
        now - event.timestamp);
    
    // Check if warning display is within timing requirements
    if (event.priority == MasterCautionPriority::WARNING) {
        // Critical warnings must be displayed within stricter time limits
        return elapsed <= std::chrono::milliseconds(200);
    } else {
        return elapsed <= config_.max_propagation_delay;
    }
}

std::unique_ptr<ExternalWarningInterface> createExternalWarningInterface() {
    return std::make_unique<StandardExternalWarningInterface>();
}

} // namespace ap