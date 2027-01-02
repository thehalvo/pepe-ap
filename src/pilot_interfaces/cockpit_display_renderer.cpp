#include "cockpit_display_renderer.h"
#include "annunciation_delivery.h"
#include "primary_flight_display.h"
#include "navigation_display.h"
#include <algorithm>
#include <cstring>
#include <iomanip>
#include <sstream>

namespace ap {

CockpitDisplayRenderer::CockpitDisplayRenderer()
    : last_flash_toggle_(std::chrono::steady_clock::now()) {
}

CockpitDisplayRenderer::~CockpitDisplayRenderer() {
    if (running_.load()) {
        stop();
    }
    if (initialized_.load()) {
        shutdown();
    }
}

StatusCode CockpitDisplayRenderer::initialize(
    const DisplayHardwareConfig& pfd_config,
    const DisplayHardwareConfig& nd_config) {

    if (initialized_.load()) {
        return StatusCode::ALREADY_INITIALIZED;
    }

    pfd_config_ = pfd_config;
    nd_config_ = nd_config;

    // Initialize PFD display hardware
    StatusCode result = initializeDisplayHardware(pfd_config_, DisplayType::PRIMARY_FLIGHT_DISPLAY);
    if (result != StatusCode::SUCCESS) {
        return result;
    }

    // Initialize ND display hardware
    result = initializeDisplayHardware(nd_config_, DisplayType::NAVIGATION_DISPLAY);
    if (result != StatusCode::SUCCESS) {
        return result;
    }

    // Initialize status tracking
    {
        std::lock_guard<std::mutex> lock(status_mutex_);
        hardware_status_[DisplayType::PRIMARY_FLIGHT_DISPLAY] = DisplayHardwareStatus::OPERATIONAL;
        hardware_status_[DisplayType::NAVIGATION_DISPLAY] = DisplayHardwareStatus::OPERATIONAL;
        brightness_[DisplayType::PRIMARY_FLIGHT_DISPLAY] = 100;
        brightness_[DisplayType::NAVIGATION_DISPLAY] = 100;
        rendering_mode_[DisplayType::PRIMARY_FLIGHT_DISPLAY] = RenderingMode::NORMAL;
        rendering_mode_[DisplayType::NAVIGATION_DISPLAY] = RenderingMode::NORMAL;
        test_pattern_active_[DisplayType::PRIMARY_FLIGHT_DISPLAY] = false;
        test_pattern_active_[DisplayType::NAVIGATION_DISPLAY] = false;
    }

    // Initialize statistics
    {
        std::lock_guard<std::mutex> lock(stats_mutex_);
        update_stats_[DisplayType::PRIMARY_FLIGHT_DISPLAY] = DisplayUpdateStats{};
        update_stats_[DisplayType::NAVIGATION_DISPLAY] = DisplayUpdateStats{};
    }

    initialized_ = true;
    return StatusCode::SUCCESS;
}

StatusCode CockpitDisplayRenderer::shutdown() {
    if (!initialized_.load()) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    if (running_.load()) {
        stop();
    }

    // Clear all annunciations and warnings
    {
        std::lock_guard<std::mutex> lock(annunciation_mutex_);
        active_annunciations_.clear();
    }

    {
        std::lock_guard<std::mutex> lock(warning_mutex_);
        active_warnings_.clear();
    }

    {
        std::lock_guard<std::mutex> lock(display_driver_mutex_);
        display_driver_.reset();
    }
    render_callback_.reset();

    initialized_ = false;
    return StatusCode::SUCCESS;
}

StatusCode CockpitDisplayRenderer::start() {
    if (!initialized_.load()) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    if (running_.load()) {
        return StatusCode::SUCCESS;
    }

    running_ = true;
    last_flash_toggle_ = std::chrono::steady_clock::now();

    return StatusCode::SUCCESS;
}

StatusCode CockpitDisplayRenderer::stop() {
    if (!running_.load()) {
        return StatusCode::SUCCESS;
    }

    running_ = false;
    return StatusCode::SUCCESS;
}

void CockpitDisplayRenderer::setDisplayDriver(
    std::shared_ptr<ARINC664DisplayDriver> driver) {
    std::lock_guard<std::mutex> lock(display_driver_mutex_);
    display_driver_ = std::move(driver);
}

StatusCode CockpitDisplayRenderer::renderPFDFrame(
    const pilot_interfaces::PFDData& pfd_data) {

    if (!running_.load()) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    auto frame_start = std::chrono::steady_clock::now();

    std::shared_ptr<ARINC664DisplayDriver> display_driver;
    {
        std::lock_guard<std::mutex> lock(display_driver_mutex_);
        display_driver = display_driver_;
    }
    if (display_driver) {
        if (!display_driver->isRunning()) {
            return StatusCode::ERROR_NOT_INITIALIZED;
        }
        const StatusCode transport_result = display_driver->transmitPFDData(pfd_data);
        if (transport_result != StatusCode::SUCCESS) {
            return transport_result;
        }
    }

    // Update flash states for annunciations
    updateFlashStates();

    // Process any expired annunciations
    processExpiredAnnunciations();

    // Update current displayed modes for integrity verification (SR-AFDM-05)
    {
        std::lock_guard<std::mutex> lock(annunciation_mutex_);
        current_lateral_mode_ = pfd_data.autopilot.lateral_mode;
        current_vertical_mode_ = pfd_data.autopilot.vertical_mode;
    }

    // Render mode annunciations in FMA region
    // This would interface with actual graphics hardware
    // For now, we notify the callback if registered
    if (render_callback_) {
        render_callback_->onDisplayUpdate(DisplayType::PRIMARY_FLIGHT_DISPLAY,
                                          pfd_data.status.data_valid);

        // Render active annunciations
        std::lock_guard<std::mutex> lock(annunciation_mutex_);
        for (const auto& annunciation : active_annunciations_) {
            // Apply flash state if flashing
            ModeAnnunciationDisplay ann_copy = annunciation;
            if (annunciation.flashing && !flash_state_) {
                // During flash off period, still call but with indication
                ann_copy.flashing = false;  // Temporarily disable for this render
            }
            render_callback_->onModeAnnunciation(ann_copy);
        }
    }

    // Render warnings
    {
        std::lock_guard<std::mutex> lock(warning_mutex_);
        for (const auto& warning : active_warnings_) {
            if (render_callback_) {
                render_callback_->onWarningDisplay(warning);
            }
        }
    }

    // Perform frame swap if double buffered
    StatusCode result = swapBuffers(DisplayType::PRIMARY_FLIGHT_DISPLAY);
    if (result != StatusCode::SUCCESS) {
        std::lock_guard<std::mutex> lock(stats_mutex_);
        update_stats_[DisplayType::PRIMARY_FLIGHT_DISPLAY].frames_dropped++;
    }

    // Update statistics
    auto frame_end = std::chrono::steady_clock::now();
    double frame_time_ms = std::chrono::duration<double, std::milli>(
        frame_end - frame_start).count();
    updateStats(DisplayType::PRIMARY_FLIGHT_DISPLAY, frame_time_ms);

    return StatusCode::SUCCESS;
}

StatusCode CockpitDisplayRenderer::renderNDFrame(
    const pilot_interfaces::NDDisplayData& nd_data) {

    if (!running_.load()) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    auto frame_start = std::chrono::steady_clock::now();

    std::shared_ptr<ARINC664DisplayDriver> display_driver;
    {
        std::lock_guard<std::mutex> lock(display_driver_mutex_);
        display_driver = display_driver_;
    }
    if (display_driver) {
        if (!display_driver->isRunning()) {
            return StatusCode::ERROR_NOT_INITIALIZED;
        }
        const StatusCode transport_result = display_driver->transmitNDData(nd_data);
        if (transport_result != StatusCode::SUCCESS) {
            return transport_result;
        }
    }

    // Notify callback
    if (render_callback_) {
        render_callback_->onDisplayUpdate(DisplayType::NAVIGATION_DISPLAY,
                                          nd_data.status.fms_valid);
    }

    // Perform frame swap if double buffered
    StatusCode result = swapBuffers(DisplayType::NAVIGATION_DISPLAY);
    if (result != StatusCode::SUCCESS) {
        std::lock_guard<std::mutex> lock(stats_mutex_);
        update_stats_[DisplayType::NAVIGATION_DISPLAY].frames_dropped++;
    }

    // Update statistics
    auto frame_end = std::chrono::steady_clock::now();
    double frame_time_ms = std::chrono::duration<double, std::milli>(
        frame_end - frame_start).count();
    updateStats(DisplayType::NAVIGATION_DISPLAY, frame_time_ms);

    return StatusCode::SUCCESS;
}

StatusCode CockpitDisplayRenderer::displayModeAnnunciation(
    AutopilotMode mode,
    AnnunciationRegion region,
    const std::string& text,
    bool flashing,
    bool active,
    std::shared_ptr<AnnunciationDelivery> delivery) {

    if (!running_.load()) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    if (!delivery) {
        delivery = std::make_shared<AnnunciationDelivery>(std::chrono::steady_clock::now());
    }

    AutopilotMode previous_mode = AutopilotMode::NONE;
    {
        std::lock_guard<std::mutex> lock(annunciation_mutex_);
        previous_mode = last_annunciated_mode_;
    }

    std::shared_ptr<ARINC664DisplayDriver> display_driver;
    {
        std::lock_guard<std::mutex> lock(display_driver_mutex_);
        display_driver = display_driver_;
    }
    if (display_driver) {
        if (!display_driver->isRunning()) {
            return StatusCode::ERROR_NOT_INITIALIZED;
        }
        const StatusCode transport_result = display_driver->transmitModeAnnunciation(
            mode,
            previous_mode,
            active ? 0U : 2U,
            text,
            false,
            delivery);
        if (transport_result != StatusCode::SUCCESS) {
            return transport_result;
        }
    }

    ModeAnnunciationDisplay annunciation{};
    annunciation.mode = mode;
    annunciation.region = region;
    annunciation.text = text;
    annunciation.color = calculateAnnunciationColor(mode, active);
    annunciation.flashing = flashing;
    annunciation.boxed = false;
    annunciation.flash_rate_ms = FLASH_RATE_MS;
    annunciation.display_duration_ms = 0;  // Persistent until removed
    annunciation.display_start_time = delivery->outputTime().value_or(TimePoint{});
    annunciation.delivery = delivery;
    annunciation.acknowledged = false;
    annunciation.active = active;

    {
        std::lock_guard<std::mutex> lock(annunciation_mutex_);

        // Remove any existing annunciation for this mode
        active_annunciations_.erase(
            std::remove_if(active_annunciations_.begin(), active_annunciations_.end(),
                [mode](const ModeAnnunciationDisplay& a) { return a.mode == mode; }),
            active_annunciations_.end());

        // Add new annunciation
        active_annunciations_.push_back(annunciation);
        last_annunciated_mode_ = mode;
        trackAnnunciationLocked(std::move(delivery));
    }

    // Notify callback
    if (render_callback_) {
        render_callback_->onModeAnnunciation(annunciation);
    }

    return StatusCode::SUCCESS;
}

StatusCode CockpitDisplayRenderer::removeModeAnnunciation(
    AutopilotMode mode,
    std::shared_ptr<AnnunciationDelivery> delivery,
    uint8_t transition_type) {
    if (!running_.load()) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    const auto requested_at = std::chrono::steady_clock::now();
    bool was_active = true;
    {
        std::lock_guard<std::mutex> lock(annunciation_mutex_);
        const auto it = std::find_if(active_annunciations_.begin(),
                                     active_annunciations_.end(),
            [mode](const ModeAnnunciationDisplay& a) { return a.mode == mode; });
        if (it != active_annunciations_.end()) {
            was_active = it->active;
        } else if (!delivery) {
            return StatusCode::NOT_FOUND;
        }
    }

    if (transition_type > 3U) {
        transition_type = was_active ? 1U : 3U;
    }

    if (!delivery) {
        delivery = std::make_shared<AnnunciationDelivery>(requested_at);
    }

    std::shared_ptr<ARINC664DisplayDriver> display_driver;
    {
        std::lock_guard<std::mutex> lock(display_driver_mutex_);
        display_driver = display_driver_;
    }
    if (display_driver) {
        if (!display_driver->isRunning()) {
            return StatusCode::ERROR_NOT_INITIALIZED;
        }
        const StatusCode transport_result = display_driver->transmitModeAnnunciation(
            mode,
            mode,
            transition_type,
            "",
            false,
            delivery);
        if (transport_result != StatusCode::SUCCESS) {
            return transport_result;
        }
    }

    std::lock_guard<std::mutex> lock(annunciation_mutex_);
    const auto it = std::find_if(active_annunciations_.begin(),
                                 active_annunciations_.end(),
        [mode](const ModeAnnunciationDisplay& a) { return a.mode == mode; });
    if (it != active_annunciations_.end()) {
        active_annunciations_.erase(it);
        if (last_annunciated_mode_ == mode) {
            last_annunciated_mode_ = AutopilotMode::NONE;
        }
    }
    trackAnnunciationLocked(std::move(delivery));
    return StatusCode::SUCCESS;
}

void CockpitDisplayRenderer::trackAnnunciationLocked(
    std::shared_ptr<AnnunciationDelivery> delivery) {
    if (annunciation_timing_history_.size() == 1000) {
        annunciation_timing_history_.pop_front();
    }
    annunciation_timing_history_.push_back(std::move(delivery));
}

StatusCode CockpitDisplayRenderer::displayWarning(const WarningDisplay& warning) {
    if (!running_.load()) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    {
        std::lock_guard<std::mutex> lock(warning_mutex_);

        // Check if warning already exists
        auto it = std::find_if(active_warnings_.begin(), active_warnings_.end(),
            [&warning](const WarningDisplay& w) { return w.message == warning.message; });

        if (it != active_warnings_.end()) {
            // Update existing warning
            *it = warning;
        } else {
            // Add new warning
            active_warnings_.push_back(warning);
        }
    }

    // Notify callback
    if (render_callback_) {
        render_callback_->onWarningDisplay(warning);
    }

    return StatusCode::SUCCESS;
}

StatusCode CockpitDisplayRenderer::clearWarning(const std::string& message) {
    if (!running_.load()) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(warning_mutex_);

    auto it = std::find_if(active_warnings_.begin(), active_warnings_.end(),
        [&message](const WarningDisplay& w) { return w.message == message; });

    if (it != active_warnings_.end()) {
        active_warnings_.erase(it);
        return StatusCode::SUCCESS;
    }

    return StatusCode::NOT_FOUND;
}

StatusCode CockpitDisplayRenderer::acknowledgeWarning(const std::string& message) {
    if (!running_.load()) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(warning_mutex_);

    auto it = std::find_if(active_warnings_.begin(), active_warnings_.end(),
        [&message](const WarningDisplay& w) { return w.message == message; });

    if (it != active_warnings_.end()) {
        it->acknowledged = true;
        it->flashing = false;  // Stop flashing after acknowledgment
        return StatusCode::SUCCESS;
    }

    return StatusCode::NOT_FOUND;
}

StatusCode CockpitDisplayRenderer::setBrightness(DisplayType display_type, uint8_t brightness) {
    if (!initialized_.load()) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(status_mutex_);
    brightness_[display_type] = std::min(brightness, uint8_t(100));
    return StatusCode::SUCCESS;
}

uint8_t CockpitDisplayRenderer::getBrightness(DisplayType display_type) const {
    std::lock_guard<std::mutex> lock(status_mutex_);
    auto it = brightness_.find(display_type);
    if (it != brightness_.end()) {
        return it->second;
    }
    return 100;
}

StatusCode CockpitDisplayRenderer::setRenderingMode(DisplayType display_type, RenderingMode mode) {
    if (!initialized_.load()) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(status_mutex_);
    rendering_mode_[display_type] = mode;
    return StatusCode::SUCCESS;
}

RenderingMode CockpitDisplayRenderer::getRenderingMode(DisplayType display_type) const {
    std::lock_guard<std::mutex> lock(status_mutex_);
    auto it = rendering_mode_.find(display_type);
    if (it != rendering_mode_.end()) {
        return it->second;
    }
    return RenderingMode::NORMAL;
}

StatusCode CockpitDisplayRenderer::activateTestPattern(DisplayType display_type, bool active) {
    if (!initialized_.load()) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(status_mutex_);
    test_pattern_active_[display_type] = active;

    if (active) {
        hardware_status_[display_type] = DisplayHardwareStatus::SELF_TEST;
    } else {
        hardware_status_[display_type] = DisplayHardwareStatus::OPERATIONAL;
    }

    return StatusCode::SUCCESS;
}

DisplayHardwareStatus CockpitDisplayRenderer::getHardwareStatus(DisplayType display_type) const {
    std::lock_guard<std::mutex> lock(status_mutex_);
    auto it = hardware_status_.find(display_type);
    if (it != hardware_status_.end()) {
        return it->second;
    }
    return DisplayHardwareStatus::FAILED;
}

DisplayUpdateStats CockpitDisplayRenderer::getUpdateStats(DisplayType display_type) const {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    auto it = update_stats_.find(display_type);
    if (it != update_stats_.end()) {
        return it->second;
    }
    return DisplayUpdateStats{};
}

bool CockpitDisplayRenderer::isUpdateRateCompliant(DisplayType display_type) const {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    auto it = update_stats_.find(display_type);
    if (it != update_stats_.end()) {
        return it->second.rate_compliant;
    }
    return false;
}

bool CockpitDisplayRenderer::isAnnunciationTimingCompliant() const {
    std::lock_guard<std::mutex> lock(annunciation_mutex_);

    return !annunciation_timing_history_.empty() &&
           std::all_of(annunciation_timing_history_.begin(), annunciation_timing_history_.end(),
                       [](const auto& delivery) { return delivery->metDeadline(); });
}

StatusCode CockpitDisplayRenderer::performBuiltInTest(DisplayType display_type) {
    if (!initialized_.load()) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    // Set test mode
    activateTestPattern(display_type, true);

    // Test 1: Verify brightness control
    uint8_t original_brightness = getBrightness(display_type);
    setBrightness(display_type, 50);
    if (getBrightness(display_type) != 50) {
        activateTestPattern(display_type, false);
        return StatusCode::ERROR_SELF_TEST_FAILURE;
    }
    setBrightness(display_type, original_brightness);

    // Test 2: Verify annunciation rendering
    StatusCode result = displayModeAnnunciation(
        AutopilotMode::ALTITUDE_HOLD,
        AnnunciationRegion::TOP_CENTER,
        "BIT TEST",
        false);

    if (result != StatusCode::SUCCESS) {
        activateTestPattern(display_type, false);
        return StatusCode::ERROR_SELF_TEST_FAILURE;
    }

    // Clean up test annunciation
    removeModeAnnunciation(AutopilotMode::ALTITUDE_HOLD);

    // Test 3: Verify warning display
    WarningDisplay test_warning{};
    test_warning.message = "BIT TEST WARNING";
    test_warning.severity = 3;  // Advisory
    test_warning.color = COLOR_AMBER;
    test_warning.flashing = false;
    test_warning.activation_time = std::chrono::steady_clock::now();

    result = displayWarning(test_warning);
    if (result != StatusCode::SUCCESS) {
        activateTestPattern(display_type, false);
        return StatusCode::ERROR_SELF_TEST_FAILURE;
    }

    clearWarning("BIT TEST WARNING");

    // End test mode
    activateTestPattern(display_type, false);

    return StatusCode::SUCCESS;
}

void CockpitDisplayRenderer::registerRenderCallback(
    std::shared_ptr<DisplayRenderCallback> callback) {
    render_callback_ = std::move(callback);
}

void CockpitDisplayRenderer::unregisterRenderCallback() {
    render_callback_.reset();
}

std::string CockpitDisplayRenderer::generateComplianceReport() const {
    std::ostringstream report;

    report << "================================================\n";
    report << "Cockpit Display Renderer Compliance Report\n";
    report << "IR-AFDM-03, PR-AFDM-03, SR-AFDM-05 Verification\n";
    report << "================================================\n\n";

    report << "REQUIREMENT: IR-AFDM-03\n";
    report << "Mode status information to PFD and ND.\n\n";

    // PFD Statistics
    {
        std::lock_guard<std::mutex> lock(stats_mutex_);
        auto pfd_it = update_stats_.find(DisplayType::PRIMARY_FLIGHT_DISPLAY);
        if (pfd_it != update_stats_.end()) {
            const auto& stats = pfd_it->second;
            report << "PRIMARY FLIGHT DISPLAY (PFD):\n";
            report << "  Total Frames Rendered: " << stats.total_frames_rendered << "\n";
            report << "  Frames Dropped: " << stats.frames_dropped << "\n";
            report << std::fixed << std::setprecision(2);
            report << "  Average Frame Time: " << stats.average_frame_time_ms << " ms\n";
            report << "  Maximum Frame Time: " << stats.max_frame_time_ms << " ms\n";
            report << "  Current Frame Rate: " << stats.current_frame_rate_hz << " Hz\n";
            report << "  Required Minimum: " << MIN_PFD_FRAME_RATE_HZ << " Hz\n";
            report << "  Rate Compliant: " << (stats.rate_compliant ? "YES" : "NO") << "\n\n";
        }

        auto nd_it = update_stats_.find(DisplayType::NAVIGATION_DISPLAY);
        if (nd_it != update_stats_.end()) {
            const auto& stats = nd_it->second;
            report << "NAVIGATION DISPLAY (ND):\n";
            report << "  Total Frames Rendered: " << stats.total_frames_rendered << "\n";
            report << "  Frames Dropped: " << stats.frames_dropped << "\n";
            report << "  Average Frame Time: " << stats.average_frame_time_ms << " ms\n";
            report << "  Maximum Frame Time: " << stats.max_frame_time_ms << " ms\n";
            report << "  Current Frame Rate: " << stats.current_frame_rate_hz << " Hz\n";
            report << "  Required Minimum: " << MIN_ND_FRAME_RATE_HZ << " Hz\n";
            report << "  Rate Compliant: " << (stats.rate_compliant ? "YES" : "NO") << "\n\n";
        }
    }

    // Annunciation timing compliance
    report << "REQUIREMENT: PR-AFDM-03 (0.5s Annunciation Timing)\n";
    {
        std::lock_guard<std::mutex> lock(annunciation_mutex_);
        size_t compliant_count = 0;
        size_t total_count = annunciation_timing_history_.size();

        for (const auto& delivery : annunciation_timing_history_) {
            if (delivery->metDeadline()) {
                compliant_count++;
            }
        }

        report << "  Total Annunciations: " << total_count << "\n";
        report << "  Within 0.5s Limit: " << compliant_count << "\n";
        report << "  Exceeded Limit: " << (total_count - compliant_count) << "\n";

        if (total_count > 0) {
            double compliance_rate = static_cast<double>(compliant_count) /
                                     static_cast<double>(total_count) * 100.0;
            report << "  Compliance Rate: " << compliance_rate << "%\n";
        }
        const bool timing_compliant = total_count > 0 && compliant_count == total_count;
        report << "  Status: " << (timing_compliant ? "COMPLIANT" : "NON-COMPLIANT") << "\n\n";
    }

    // Mode integrity
    report << "REQUIREMENT: SR-AFDM-05 (Mode Integrity)\n";
    {
        std::lock_guard<std::mutex> lock(annunciation_mutex_);
        report << "  Current Lateral Mode Displayed: " << static_cast<int>(current_lateral_mode_) << "\n";
        report << "  Current Vertical Mode Displayed: " << static_cast<int>(current_vertical_mode_) << "\n";
        report << "  Active Annunciations: " << active_annunciations_.size() << "\n";
    }

    // Active warnings
    report << "\nACTIVE WARNINGS:\n";
    {
        std::lock_guard<std::mutex> lock(warning_mutex_);
        if (active_warnings_.empty()) {
            report << "  None\n";
        } else {
            for (const auto& warning : active_warnings_) {
                report << "  " << warning.message;
                report << " (Severity: " << static_cast<int>(warning.severity);
                report << ", Ack: " << (warning.acknowledged ? "Yes" : "No") << ")\n";
            }
        }
    }

    report << "\n================================================\n";
    report << "End of Report\n";
    report << "================================================\n";

    return report.str();
}

bool CockpitDisplayRenderer::verifyModeIntegrity(
    AutopilotMode expected_mode,
    AutopilotMode displayed_mode) const {
    return expected_mode == displayed_mode;
}

std::pair<AutopilotMode, AutopilotMode> CockpitDisplayRenderer::getCurrentDisplayedModes() const {
    std::lock_guard<std::mutex> lock(annunciation_mutex_);
    return {current_lateral_mode_, current_vertical_mode_};
}

StatusCode CockpitDisplayRenderer::initializeDisplayHardware(
    const DisplayHardwareConfig& config,
    DisplayType display_type) {
    (void)display_type;

    // Validate configuration
    if (config.width_pixels == 0 || config.height_pixels == 0) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    if (config.refresh_rate_hz <= 0) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    // In a real system, this would initialize display hardware
    // For now, we just record the configuration
    return StatusCode::SUCCESS;
}

StatusCode CockpitDisplayRenderer::renderFrame(DisplayType display_type) {
    (void)display_type;
    // In a real system, this would trigger actual rendering
    return StatusCode::SUCCESS;
}

StatusCode CockpitDisplayRenderer::swapBuffers(DisplayType display_type) {
    (void)display_type;
    // In a real system with double buffering, this would swap front/back buffers
    return StatusCode::SUCCESS;
}

void CockpitDisplayRenderer::updateFlashStates() {
    auto now = std::chrono::steady_clock::now();
    auto since_toggle = std::chrono::duration_cast<std::chrono::milliseconds>(
        now - last_flash_toggle_);

    if (since_toggle.count() >= FLASH_RATE_MS) {
        flash_state_ = !flash_state_;
        last_flash_toggle_ = now;
    }
}

void CockpitDisplayRenderer::processExpiredAnnunciations() {
    auto now = std::chrono::steady_clock::now();

    std::lock_guard<std::mutex> lock(annunciation_mutex_);

    for (auto& annunciation : active_annunciations_) {
        if (annunciation.delivery && annunciation.display_start_time == TimePoint{}) {
            annunciation.display_start_time =
                annunciation.delivery->outputTime().value_or(TimePoint{});
        }
    }
    active_annunciations_.erase(
        std::remove_if(active_annunciations_.begin(), active_annunciations_.end(),
            [now](const ModeAnnunciationDisplay& a) {
                if (a.display_duration_ms == 0 || a.display_start_time == TimePoint{}) {
                    return false;  // Persistent, don't remove
                }
                auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
                    now - a.display_start_time);
                return elapsed.count() >= a.display_duration_ms;
            }),
        active_annunciations_.end());
}

uint32_t CockpitDisplayRenderer::calculateAnnunciationColor(
    AutopilotMode mode, bool active) const {

    if (!active) {
        return COLOR_WHITE;  // Armed modes in white
    }

    switch (mode) {
        case AutopilotMode::APPROACH:
        case AutopilotMode::APPROACH_LNAV:
        case AutopilotMode::APPROACH_VNAV:
        case AutopilotMode::AUTOLAND:
            return COLOR_MAGENTA;  // Approach modes in magenta

        case AutopilotMode::LNAV:
        case AutopilotMode::VNAV:
        case AutopilotMode::LNAV_VNAV:
        case AutopilotMode::NAVIGATION:
            return COLOR_CYAN;  // Navigation modes in cyan

        case AutopilotMode::GO_AROUND:
        case AutopilotMode::WINDSHEAR_ESCAPE:
        case AutopilotMode::EMERGENCY_DESCENT:
            return COLOR_AMBER;  // Critical modes in amber

        default:
            return COLOR_GREEN;  // Normal active modes in green
    }
}

void CockpitDisplayRenderer::getRegionCoordinates(
    AnnunciationRegion region,
    uint16_t& x, uint16_t& y,
    uint16_t& width, uint16_t& height) const {

    // Based on typical PFD layout (1024x768 assumed)
    uint16_t display_width = pfd_config_.width_pixels;
    uint16_t display_height = pfd_config_.height_pixels;

    switch (region) {
        case AnnunciationRegion::TOP_CENTER:
            x = display_width / 3;
            y = 20;
            width = display_width / 3;
            height = 60;
            break;

        case AnnunciationRegion::TOP_LEFT:
            x = 20;
            y = 20;
            width = display_width / 4;
            height = 60;
            break;

        case AnnunciationRegion::TOP_RIGHT:
            x = display_width * 3 / 4;
            y = 20;
            width = display_width / 4 - 20;
            height = 60;
            break;

        case AnnunciationRegion::BOTTOM_CENTER:
            x = display_width / 3;
            y = display_height - 80;
            width = display_width / 3;
            height = 60;
            break;

        case AnnunciationRegion::BOTTOM_LEFT:
            x = 20;
            y = display_height - 80;
            width = display_width / 4;
            height = 60;
            break;

        case AnnunciationRegion::BOTTOM_RIGHT:
            x = display_width * 3 / 4;
            y = display_height - 80;
            width = display_width / 4 - 20;
            height = 60;
            break;

        case AnnunciationRegion::CENTER:
            x = display_width / 3;
            y = display_height / 3;
            width = display_width / 3;
            height = display_height / 3;
            break;

        default:
            x = 0;
            y = 0;
            width = 100;
            height = 30;
    }
}

StatusCode CockpitDisplayRenderer::renderAnnunciationText(
    const ModeAnnunciationDisplay& annunciation) {

    // In a real system, this would render text to the display buffer
    // using a graphics library or direct hardware access

    uint16_t x, y, width, height;
    getRegionCoordinates(annunciation.region, x, y, width, height);

    // Would call graphics primitives here, such as:
    // graphics_draw_text(x, y, annunciation.text, annunciation.color);
    // if (annunciation.boxed) {
    //     graphics_draw_rect(x-2, y-2, width+4, height+4, annunciation.color);
    // }

    return StatusCode::SUCCESS;
}

void CockpitDisplayRenderer::updateStats(DisplayType display_type, double frame_time_ms) {
    std::lock_guard<std::mutex> lock(stats_mutex_);

    auto& stats = update_stats_[display_type];
    stats.total_frames_rendered++;

    // Exponential moving average for frame time
    double alpha = 0.1;
    stats.average_frame_time_ms = stats.average_frame_time_ms * (1.0 - alpha) +
                                  frame_time_ms * alpha;

    if (frame_time_ms > stats.max_frame_time_ms) {
        stats.max_frame_time_ms = frame_time_ms;
    }

    // Calculate frame rate
    if (frame_time_ms > 0) {
        double current_rate = 1000.0 / frame_time_ms;
        stats.current_frame_rate_hz = stats.current_frame_rate_hz * (1.0 - alpha) +
                                      current_rate * alpha;
    }

    // Check rate compliance
    double min_required = (display_type == DisplayType::PRIMARY_FLIGHT_DISPLAY) ?
                          MIN_PFD_FRAME_RATE_HZ : MIN_ND_FRAME_RATE_HZ;
    stats.rate_compliant = stats.current_frame_rate_hz >= min_required;
}

std::unique_ptr<CockpitDisplayRenderer> createCockpitDisplayRenderer() {
    return std::make_unique<CockpitDisplayRenderer>();
}

} // namespace ap
