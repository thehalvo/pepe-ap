#include "component_operational_hours_tracker.h"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>
#include <numeric>
#include <iomanip>

namespace ap {

// Constructor
ComponentOperationalHoursTracker::ComponentOperationalHoursTracker()
    : initialized_(false) {
    // Initialize tracking
    last_update_time_ = std::chrono::system_clock::now();
}

// Component registration and management
StatusCode ComponentOperationalHoursTracker::registerComponent(
    const std::string& component_id,
    const std::string& serial_number,
    ComponentCategory category,
    uint64_t regulatory_limit_hours_ms) {

    if (component_id.empty()) {
        return StatusCode::INVALID_PARAMETER;
    }

    // Check if component already exists
    if (component_records_.find(component_id) != component_records_.end()) {
        return StatusCode::COMPONENT_ALREADY_EXISTS;
    }

    ComponentHoursRecord record;
    record.component_id = component_id;
    record.serial_number = serial_number;
    record.category = category;
    record.installation_date = std::chrono::system_clock::now();
    record.last_maintenance_date = record.installation_date;
    record.regulatory_limit_hours_ms =
        regulatory_limit_hours_ms > 0
            ? std::optional<uint64_t>(regulatory_limit_hours_ms)
            : std::nullopt;

    component_records_[component_id] = record;

    return StatusCode::SUCCESS;
}

StatusCode ComponentOperationalHoursTracker::unregisterComponent(
    const std::string& component_id) {

    auto it = component_records_.find(component_id);
    if (it == component_records_.end()) {
        return StatusCode::COMPONENT_NOT_FOUND;
    }

    component_records_.erase(it);
    return StatusCode::SUCCESS;
}

StatusCode ComponentOperationalHoursTracker::updateComponentSerialNumber(
    const std::string& component_id,
    const std::string& new_serial_number) {

    auto it = component_records_.find(component_id);
    if (it == component_records_.end()) {
        return StatusCode::COMPONENT_NOT_FOUND;
    }

    it->second.serial_number = new_serial_number;
    return StatusCode::SUCCESS;
}

// Operational hours tracking
StatusCode ComponentOperationalHoursTracker::recordOperationalTime(
    const std::string& component_id,
    uint64_t elapsed_time_ms,
    bool is_flight_time) {

    auto it = component_records_.find(component_id);
    if (it == component_records_.end()) {
        return StatusCode::COMPONENT_NOT_FOUND;
    }

    ComponentHoursRecord& record = it->second;

    // Update total operational hours
    record.total_operational_hours_ms += elapsed_time_ms;

    // Update flight vs ground hours
    if (is_flight_time) {
        record.flight_hours_ms += elapsed_time_ms;
    } else {
        record.ground_hours_ms += elapsed_time_ms;
    }

    // Update hours since last maintenance
    record.hours_since_last_maintenance_ms += elapsed_time_ms;

    // Check if maintenance is required
    checkMaintenanceRequirements(component_id);

    // Check regulatory limits
    if (record.regulatory_limit_hours_ms.has_value()) {
        record.within_service_limits =
            record.total_operational_hours_ms < record.regulatory_limit_hours_ms.value();

        // Alert if approaching limit (90%)
        if (record.total_operational_hours_ms >=
            static_cast<uint64_t>(0.9 * record.regulatory_limit_hours_ms.value())) {

            if (maintenance_alert_callback_.has_value()) {
                maintenance_alert_callback_.value()(record);
            }
        }
    }

    return StatusCode::SUCCESS;
}

StatusCode ComponentOperationalHoursTracker::recordPowerCycle(
    const std::string& component_id) {

    auto it = component_records_.find(component_id);
    if (it == component_records_.end()) {
        return StatusCode::COMPONENT_NOT_FOUND;
    }

    it->second.power_cycles++;
    return StatusCode::SUCCESS;
}

StatusCode ComponentOperationalHoursTracker::setComponentStatus(
    const std::string& component_id,
    ComponentStatus status) {

    auto it = component_records_.find(component_id);
    if (it == component_records_.end()) {
        return StatusCode::COMPONENT_NOT_FOUND;
    }

    it->second.current_status = status;
    return StatusCode::SUCCESS;
}

// Maintenance tracking
StatusCode ComponentOperationalHoursTracker::recordMaintenancePerformed(
    const std::string& component_id,
    const std::vector<std::string>& actions_performed) {

    auto it = component_records_.find(component_id);
    if (it == component_records_.end()) {
        return StatusCode::COMPONENT_NOT_FOUND;
    }

    ComponentHoursRecord& record = it->second;

    // Update maintenance date
    record.last_maintenance_date = std::chrono::system_clock::now();

    // Reset hours since last maintenance
    record.hours_since_last_maintenance_ms = 0;

    // Clear maintenance actions required (they've been performed)
    record.maintenance_actions_required.clear();

    return StatusCode::SUCCESS;
}

StatusCode ComponentOperationalHoursTracker::scheduleNextMaintenance(
    const std::string& component_id,
    uint64_t hours_until_maintenance_ms) {

    auto it = component_records_.find(component_id);
    if (it == component_records_.end()) {
        return StatusCode::COMPONENT_NOT_FOUND;
    }

    it->second.next_maintenance_hours_ms = hours_until_maintenance_ms;
    return StatusCode::SUCCESS;
}

StatusCode ComponentOperationalHoursTracker::recordComponentReplacement(
    const std::string& component_id,
    const std::string& new_serial_number,
    const std::string& removal_reason) {

    auto it = component_records_.find(component_id);
    if (it == component_records_.end()) {
        return StatusCode::COMPONENT_NOT_FOUND;
    }

    ComponentHoursRecord& record = it->second;

    // Store old serial number and hours in failure history if this was a failure
    if (removal_reason.find("FAIL") != std::string::npos ||
        removal_reason.find("fail") != std::string::npos) {

        FailureEvent event;
        event.component_id = component_id;
        event.serial_number = record.serial_number;
        event.failure_time = std::chrono::system_clock::now();
        event.operational_hours_at_failure_ms = record.total_operational_hours_ms;
        event.severity = FailureSeverity::MAJOR;  // Default, should be updated
        event.failure_mode = removal_reason;
        event.design_related = false;
        event.corrective_action_implemented = false;

        recordFailureEvent(event);
    }

    // Reset component with new serial number
    record.serial_number = new_serial_number;
    record.installation_date = std::chrono::system_clock::now();
    record.last_maintenance_date = record.installation_date;
    record.total_operational_hours_ms = 0;
    record.flight_hours_ms = 0;
    record.ground_hours_ms = 0;
    record.power_cycles = 0;
    record.hours_since_last_maintenance_ms = 0;
    record.health_score = 1.0;
    record.current_status = ComponentStatus::OPERATIONAL;

    return StatusCode::SUCCESS;
}

// Failure tracking and validation
StatusCode ComponentOperationalHoursTracker::recordFailureEvent(
    const FailureEvent& failure) {

    if (failure.component_id.empty()) {
        return StatusCode::INVALID_PARAMETER;
    }

    std::string component_type = getComponentType(failure.component_id);
    failure_history_[component_type].push_back(failure);

    // Check failure rate trends
    checkFailureRateTrends(component_type);

    return StatusCode::SUCCESS;
}

StatusCode ComponentOperationalHoursTracker::updateFailureRootCause(
    const std::string& component_id,
    std::chrono::system_clock::time_point failure_time,
    const std::string& root_cause,
    const std::string& corrective_action) {

    std::string component_type = getComponentType(component_id);

    auto it = failure_history_.find(component_type);
    if (it == failure_history_.end()) {
        return StatusCode::FAILURE_EVENT_NOT_FOUND;
    }

    // Find the failure event matching the time
    for (auto& event : it->second) {
        if (event.component_id == component_id && event.failure_time == failure_time) {
            event.root_cause = root_cause;
            event.corrective_action_description = corrective_action;
            event.corrective_action_implemented = !corrective_action.empty();
            return StatusCode::SUCCESS;
        }
    }

    return StatusCode::FAILURE_EVENT_NOT_FOUND;
}

// Reliability calculations
ReliabilityStatistics ComponentOperationalHoursTracker::calculateReliabilityStatistics(
    const std::string& component_type) const {

    ReliabilityStatistics stats;
    stats.component_type = component_type;

    // Calculate total fleet hours for this component type
    uint64_t total_hours_ms = 0;
    uint32_t component_count = 0;

    for (const auto& [id, record] : component_records_) {
        if (getComponentType(id) == component_type) {
            total_hours_ms += record.total_operational_hours_ms;
            component_count++;
        }
    }

    stats.total_fleet_hours_ms = total_hours_ms;
    stats.total_components_tracked = component_count;

    // Get failure count
    auto it = failure_history_.find(component_type);
    if (it != failure_history_.end()) {
        stats.total_failures = static_cast<uint32_t>(it->second.size());
    }

    // Calculate observed failure rate (failures per million hours)
    if (total_hours_ms > 0) {
        double total_hours = millisecondsToHours(total_hours_ms);
        stats.observed_failure_rate =
            (static_cast<double>(stats.total_failures) / total_hours) * 1e6;
    }

    // Calculate MTBF
    if (stats.total_failures > 0 && total_hours_ms > 0) {
        double total_hours = millisecondsToHours(total_hours_ms);
        stats.mean_time_between_failures_hours = total_hours / stats.total_failures;
    }

    // Calculate confidence intervals (using chi-squared approximation)
    stats.failure_rate_confidence_interval =
        calculateConfidenceInterval(stats.total_failures, total_hours_ms, 0.95);

    // Lower and upper bounds for MTBF
    if (stats.mean_time_between_failures_hours > 0) {
        double ci_factor = stats.failure_rate_confidence_interval / stats.observed_failure_rate;
        stats.mtbf_lower_bound = stats.mean_time_between_failures_hours / ci_factor;
        stats.mtbf_upper_bound = stats.mean_time_between_failures_hours * ci_factor;
    }

    // Get predicted failure rate
    auto pred_it = predicted_failure_rates_.find(component_type);
    if (pred_it != predicted_failure_rates_.end()) {
        stats.predicted_failure_rate = pred_it->second;

        // Calculate reliability margin
        if (stats.observed_failure_rate > 0) {
            stats.reliability_margin =
                stats.predicted_failure_rate / stats.observed_failure_rate;
            stats.meets_certification_requirements =
                stats.observed_failure_rate <= stats.predicted_failure_rate;
        } else {
            stats.reliability_margin = 1000.0;  // Very high margin (no failures)
            stats.meets_certification_requirements = true;
        }
    }

    // Weibull model fitting
    auto weibull_params = fitWeibullModel(component_type);
    if (weibull_params.first > 0) {
        stats.weibull_shape = weibull_params.first;
        stats.weibull_scale = weibull_params.second;
    }

    return stats;
}

double ComponentOperationalHoursTracker::calculateObservedFailureRate(
    const std::string& component_type) const {

    ReliabilityStatistics stats = calculateReliabilityStatistics(component_type);
    return stats.observed_failure_rate;
}

double ComponentOperationalHoursTracker::calculateMTBF(
    const std::string& component_type) const {

    ReliabilityStatistics stats = calculateReliabilityStatistics(component_type);
    return stats.mean_time_between_failures_hours;
}

bool ComponentOperationalHoursTracker::validateFailureRateCompliance(
    const std::string& component_type,
    double predicted_failure_rate_per_million_hours) const {

    double observed_rate = calculateObservedFailureRate(component_type);

    // Observed rate must be less than or equal to predicted rate
    return observed_rate <= predicted_failure_rate_per_million_hours;
}

// Weibull analysis for reliability prediction
std::pair<double, double> ComponentOperationalHoursTracker::fitWeibullModel(
    const std::string& component_type) const {

    std::vector<double> failure_times = getFailureTimesForType(component_type);

    if (failure_times.size() < 3) {
        return {0.0, 0.0};  // Insufficient data
    }

    // Sort failure times
    std::sort(failure_times.begin(), failure_times.end());

    // Maximum likelihood estimation for Weibull parameters
    // This is a simplified approach; production code would use numerical optimization

    // Calculate mean and variance
    double mean = std::accumulate(failure_times.begin(), failure_times.end(), 0.0)
                  / failure_times.size();

    double variance = 0.0;
    for (double t : failure_times) {
        variance += (t - mean) * (t - mean);
    }
    variance /= failure_times.size();

    // Estimate shape parameter (beta)
    // Using method of moments approximation
    double cv = std::sqrt(variance) / mean;  // Coefficient of variation
    double beta = 1.0 / cv;  // Simplified estimation

    // Constrain beta to reasonable range
    beta = std::max(0.5, std::min(beta, 5.0));

    // Estimate scale parameter (eta)
    double eta = mean / std::tgamma(1.0 + 1.0/beta);

    return {beta, eta};
}

double ComponentOperationalHoursTracker::predictReliability(
    const std::string& component_type,
    uint64_t future_hours_ms) const {

    auto [beta, eta] = fitWeibullModel(component_type);

    if (beta <= 0 || eta <= 0) {
        return 1.0;  // Cannot predict, assume full reliability
    }

    double hours = millisecondsToHours(future_hours_ms);

    // Weibull reliability function: R(t) = exp(-(t/eta)^beta)
    double reliability = std::exp(-std::pow(hours / eta, beta));

    return reliability;
}

// Query and reporting
std::optional<ComponentHoursRecord> ComponentOperationalHoursTracker::getComponentRecord(
    const std::string& component_id) const {

    auto it = component_records_.find(component_id);
    if (it != component_records_.end()) {
        return it->second;
    }
    return std::nullopt;
}

std::vector<ComponentHoursRecord> ComponentOperationalHoursTracker::getAllComponentRecords() const {
    std::vector<ComponentHoursRecord> records;
    records.reserve(component_records_.size());

    for (const auto& [id, record] : component_records_) {
        records.push_back(record);
    }

    return records;
}

std::vector<ComponentHoursRecord> ComponentOperationalHoursTracker::getComponentsByCategory(
    ComponentCategory category) const {

    std::vector<ComponentHoursRecord> records;

    for (const auto& [id, record] : component_records_) {
        if (record.category == category) {
            records.push_back(record);
        }
    }

    return records;
}

std::vector<ComponentHoursRecord> ComponentOperationalHoursTracker::getComponentsRequiringMaintenance() const {
    std::vector<ComponentHoursRecord> records;

    for (const auto& [id, record] : component_records_) {
        if (!record.maintenance_actions_required.empty() ||
            (record.next_maintenance_hours_ms > 0 &&
             record.hours_since_last_maintenance_ms >= record.next_maintenance_hours_ms)) {
            records.push_back(record);
        }
    }

    return records;
}

std::vector<ComponentHoursRecord> ComponentOperationalHoursTracker::getComponentsApproachingLimits(
    double threshold_percentage) const {

    std::vector<ComponentHoursRecord> records;

    for (const auto& [id, record] : component_records_) {
        if (record.regulatory_limit_hours_ms.has_value()) {
            double threshold = threshold_percentage * record.regulatory_limit_hours_ms.value();
            if (record.total_operational_hours_ms >= static_cast<uint64_t>(threshold)) {
                records.push_back(record);
            }
        }
    }

    return records;
}

std::vector<FailureEvent> ComponentOperationalHoursTracker::getFailureHistory(
    const std::string& component_type) const {

    if (component_type.empty()) {
        // Return all failures
        std::vector<FailureEvent> all_failures;
        for (const auto& [type, events] : failure_history_) {
            all_failures.insert(all_failures.end(), events.begin(), events.end());
        }
        return all_failures;
    }

    auto it = failure_history_.find(component_type);
    if (it != failure_history_.end()) {
        return it->second;
    }

    return {};
}

std::vector<FailureEvent> ComponentOperationalHoursTracker::getFailuresByseverity(
    FailureSeverity severity) const {

    std::vector<FailureEvent> filtered_failures;

    for (const auto& [type, events] : failure_history_) {
        for (const auto& event : events) {
            if (event.severity == severity) {
                filtered_failures.push_back(event);
            }
        }
    }

    return filtered_failures;
}

// Certification and compliance
CertificationComplianceReport ComponentOperationalHoursTracker::generateComplianceReport() const {
    CertificationComplianceReport report;
    report.report_date = std::chrono::system_clock::now();

    // Calculate total hours
    report.total_autopilot_system_hours_ms = 0;
    report.total_flight_hours_ms = 0;

    for (const auto& [id, record] : component_records_) {
        report.total_autopilot_system_hours_ms += record.total_operational_hours_ms;
        report.total_flight_hours_ms += record.flight_hours_ms;

        // Accumulate hours by category
        report.hours_by_category_ms[record.category] += record.total_operational_hours_ms;
    }

    // Calculate reliability statistics for all component types
    std::set<std::string> component_types;
    for (const auto& [id, record] : component_records_) {
        component_types.insert(getComponentType(id));
    }

    for (const auto& type : component_types) {
        ReliabilityStatistics stats = calculateReliabilityStatistics(type);
        report.component_reliability_stats.push_back(stats);
    }

    // Check compliance status
    report.all_components_within_limits = true;
    for (const auto& [id, record] : component_records_) {
        if (!record.within_service_limits) {
            report.all_components_within_limits = false;
            report.components_requiring_action.push_back(id);
        }

        // Check if approaching limits (90%)
        if (record.regulatory_limit_hours_ms.has_value()) {
            uint64_t limit = record.regulatory_limit_hours_ms.value();
            if (record.total_operational_hours_ms >= static_cast<uint64_t>(0.9 * limit) &&
                record.total_operational_hours_ms < limit) {
                report.components_approaching_limits.push_back(id);
            }
        }
    }

    // Calculate system reliability and availability
    report.system_reliability = calculateSystemReliability();
    report.system_availability = calculateSystemAvailability();

    // Count failures by severity
    for (const auto& [type, events] : failure_history_) {
        for (const auto& event : events) {
            report.failures_by_severity[event.severity]++;
        }
    }

    // Check ARP4754A safety requirements
    // Catastrophic: <1e-9 per flight hour
    if (report.total_flight_hours_ms > 0) {
        double flight_hours = millisecondsToHours(report.total_flight_hours_ms);
        uint32_t catastrophic_count = report.failures_by_severity[FailureSeverity::CATASTROPHIC];
        double catastrophic_rate = static_cast<double>(catastrophic_count) / flight_hours;
        report.catastrophic_failure_rate_acceptable = (catastrophic_rate < 1e-9);

        uint32_t hazardous_count = report.failures_by_severity[FailureSeverity::HAZARDOUS];
        double hazardous_rate = static_cast<double>(hazardous_count) / flight_hours;
        report.hazardous_failure_rate_acceptable = (hazardous_rate < 1e-7);
    }

    // Set minimum required hours (example: 10,000 flight hours for certification)
    report.minimum_required_hours_ms = hoursToMilliseconds(10000);
    report.sufficient_operational_hours =
        report.total_flight_hours_ms >= report.minimum_required_hours_ms;

    return report;
}

bool ComponentOperationalHoursTracker::verifyMinimumOperationalHours(
    uint64_t minimum_required_hours_ms) const {

    uint64_t total_hours_ms = 0;
    for (const auto& [id, record] : component_records_) {
        total_hours_ms += record.total_operational_hours_ms;
    }

    return total_hours_ms >= minimum_required_hours_ms;
}

double ComponentOperationalHoursTracker::calculateSystemReliability() const {
    // System reliability is the product of all component reliabilities
    // Assuming series system configuration

    double system_reliability = 1.0;

    std::set<std::string> component_types;
    for (const auto& [id, record] : component_records_) {
        component_types.insert(getComponentType(id));
    }

    for (const auto& type : component_types) {
        // Use maximum operational hours as the time point
        uint64_t max_hours_ms = 0;
        for (const auto& [id, record] : component_records_) {
            if (getComponentType(id) == type) {
                max_hours_ms = std::max(max_hours_ms, record.total_operational_hours_ms);
            }
        }

        if (max_hours_ms > 0) {
            double component_reliability = predictReliability(type, max_hours_ms);
            system_reliability *= component_reliability;
        }
    }

    return system_reliability;
}

double ComponentOperationalHoursTracker::calculateSystemAvailability() const {
    // Availability = operational time / total time

    uint64_t total_operational_time_ms = 0;
    uint64_t total_possible_time_ms = 0;

    for (const auto& [id, record] : component_records_) {
        // Calculate time since installation
        auto now = std::chrono::system_clock::now();
        auto duration = now - record.installation_date;
        uint64_t time_since_install_ms =
            std::chrono::duration_cast<std::chrono::milliseconds>(duration).count();

        total_possible_time_ms += time_since_install_ms;

        // Only count time when component was operational
        if (record.current_status == ComponentStatus::OPERATIONAL ||
            record.current_status == ComponentStatus::STANDBY) {
            total_operational_time_ms += record.total_operational_hours_ms;
        }
    }

    if (total_possible_time_ms > 0) {
        return static_cast<double>(total_operational_time_ms) /
               static_cast<double>(total_possible_time_ms);
    }

    return 1.0;  // No data, assume perfect availability
}

StatusCode ComponentOperationalHoursTracker::exportReliabilityData(
    const std::string& output_file_path) const {

    std::ofstream file(output_file_path);
    if (!file.is_open()) {
        return StatusCode::FILE_WRITE_ERROR;
    }

    // Export as CSV format
    file << "Component ID,Serial Number,Category,Total Hours,Flight Hours,Power Cycles,Status,Health Score\n";

    for (const auto& [id, record] : component_records_) {
        file << id << ","
             << record.serial_number << ","
             << componentCategoryToString(record.category) << ","
             << millisecondsToHours(record.total_operational_hours_ms) << ","
             << millisecondsToHours(record.flight_hours_ms) << ","
             << record.power_cycles << ","
             << componentStatusToString(record.current_status) << ","
             << record.health_score << "\n";
    }

    file.close();
    return StatusCode::SUCCESS;
}

StatusCode ComponentOperationalHoursTracker::importReliabilityData(
    const std::string& input_file_path) {

    std::ifstream file(input_file_path);
    if (!file.is_open()) {
        return StatusCode::FILE_READ_ERROR;
    }

    // Skip header line
    std::string header;
    std::getline(file, header);

    // Read data lines
    std::string line;
    while (std::getline(file, line)) {
        std::istringstream ss(line);
        std::string id, serial, category_str, total_hrs_str, flight_hrs_str,
                    cycles_str, status_str, health_str;

        std::getline(ss, id, ',');
        std::getline(ss, serial, ',');
        std::getline(ss, category_str, ',');
        std::getline(ss, total_hrs_str, ',');
        std::getline(ss, flight_hrs_str, ',');
        std::getline(ss, cycles_str, ',');
        std::getline(ss, status_str, ',');
        std::getline(ss, health_str, ',');

        // Create record
        ComponentCategory category = stringToComponentCategory(category_str);
        registerComponent(id, serial, category);

        // Update hours
        auto it = component_records_.find(id);
        if (it != component_records_.end()) {
            it->second.total_operational_hours_ms = hoursToMilliseconds(std::stod(total_hrs_str));
            it->second.flight_hours_ms = hoursToMilliseconds(std::stod(flight_hrs_str));
            it->second.power_cycles = std::stoull(cycles_str);
            it->second.current_status = stringToComponentStatus(status_str);
            it->second.health_score = std::stod(health_str);
        }
    }

    file.close();
    return StatusCode::SUCCESS;
}

// Integration with existing maintenance systems
StatusCode ComponentOperationalHoursTracker::syncWithMaintenanceComputer() {
    // This would integrate with MaintenanceComputerInterface
    // For now, return success
    return StatusCode::SUCCESS;
}

StatusCode ComponentOperationalHoursTracker::exportToFlightDataRecorder() const {
    // This would integrate with FlightDataRecorderInterface
    // For now, return success
    return StatusCode::SUCCESS;
}

// Health score integration
StatusCode ComponentOperationalHoursTracker::updateComponentHealthScore(
    const std::string& component_id,
    double health_score) {

    auto it = component_records_.find(component_id);
    if (it == component_records_.end()) {
        return StatusCode::COMPONENT_NOT_FOUND;
    }

    // Validate health score range
    if (health_score < 0.0 || health_score > 1.0) {
        return StatusCode::INVALID_PARAMETER;
    }

    it->second.health_score = health_score;
    return StatusCode::SUCCESS;
}

// Callbacks for alerts
void ComponentOperationalHoursTracker::setMaintenanceAlertCallback(
    MaintenanceAlertCallback callback) {
    maintenance_alert_callback_ = callback;
}

void ComponentOperationalHoursTracker::setFailureRateAlertCallback(
    FailureRateAlertCallback callback) {
    failure_rate_alert_callback_ = callback;
}

// Periodic update
StatusCode ComponentOperationalHoursTracker::update() {
    auto now = std::chrono::system_clock::now();
    auto elapsed = now - last_update_time_;
    last_update_time_ = now;

    // Check all components for maintenance requirements
    for (const auto& [id, record] : component_records_) {
        checkMaintenanceRequirements(id);
    }

    return StatusCode::SUCCESS;
}

// Reset and initialization
StatusCode ComponentOperationalHoursTracker::reset() {
    component_records_.clear();
    failure_history_.clear();
    initialized_ = false;
    return StatusCode::SUCCESS;
}

StatusCode ComponentOperationalHoursTracker::initialize() {
    if (initialized_) {
        return StatusCode::ALREADY_INITIALIZED;
    }

    // Load any persisted data
    loadFromStorage();

    initialized_ = true;
    return StatusCode::SUCCESS;
}

// Private helper methods
std::string ComponentOperationalHoursTracker::getComponentType(
    const std::string& component_id) const {

    // Extract type from component ID (e.g., "FCC_PRIMARY" -> "FCC")
    size_t underscore = component_id.find('_');
    if (underscore != std::string::npos) {
        return component_id.substr(0, underscore);
    }
    return component_id;
}

double ComponentOperationalHoursTracker::calculateConfidenceInterval(
    uint32_t failures,
    uint64_t total_hours_ms,
    double confidence_level) const {

    if (total_hours_ms == 0 || failures == 0) {
        return 0.0;
    }

    // Using chi-squared approximation for Poisson confidence intervals
    // For 95% confidence, chi-squared critical value ≈ 1.96
    double z = 1.96;  // For 95% CI

    double total_hours = millisecondsToHours(total_hours_ms);
    double failure_rate = (static_cast<double>(failures) / total_hours) * 1e6;

    // Standard error
    double std_error = std::sqrt(failures) / total_hours * 1e6;

    // Confidence interval half-width
    double ci = z * std_error;

    return ci;
}

std::vector<double> ComponentOperationalHoursTracker::getFailureTimesForType(
    const std::string& component_type) const {

    std::vector<double> failure_times;

    auto it = failure_history_.find(component_type);
    if (it != failure_history_.end()) {
        for (const auto& event : it->second) {
            failure_times.push_back(
                millisecondsToHours(event.operational_hours_at_failure_ms)
            );
        }
    }

    return failure_times;
}

void ComponentOperationalHoursTracker::checkMaintenanceRequirements(
    const std::string& component_id) {

    auto it = component_records_.find(component_id);
    if (it == component_records_.end()) {
        return;
    }

    ComponentHoursRecord& record = it->second;

    // Check if scheduled maintenance is due
    if (record.next_maintenance_hours_ms > 0 &&
        record.hours_since_last_maintenance_ms >= record.next_maintenance_hours_ms) {

        // Add maintenance action if not already present
        std::string action = "Scheduled maintenance due";
        if (std::find(record.maintenance_actions_required.begin(),
                     record.maintenance_actions_required.end(),
                     action) == record.maintenance_actions_required.end()) {
            record.maintenance_actions_required.push_back(action);
        }

        // Trigger callback
        if (maintenance_alert_callback_.has_value()) {
            maintenance_alert_callback_.value()(record);
        }
    }

    // Check health score
    if (record.health_score < 0.7) {
        std::string action = "Low health score - inspection required";
        if (std::find(record.maintenance_actions_required.begin(),
                     record.maintenance_actions_required.end(),
                     action) == record.maintenance_actions_required.end()) {
            record.maintenance_actions_required.push_back(action);
        }
    }
}

void ComponentOperationalHoursTracker::checkFailureRateTrends(
    const std::string& component_type) {

    ReliabilityStatistics stats = calculateReliabilityStatistics(component_type);

    // Check if failure rate exceeds prediction
    if (!stats.meets_certification_requirements) {
        if (failure_rate_alert_callback_.has_value()) {
            failure_rate_alert_callback_.value()(component_type, stats);
        }
    }
}

StatusCode ComponentOperationalHoursTracker::persistToStorage() const {
    // Would implement persistence to disk/database
    return StatusCode::SUCCESS;
}

StatusCode ComponentOperationalHoursTracker::loadFromStorage() {
    // Would implement loading from disk/database
    return StatusCode::SUCCESS;
}

// Utility functions
std::string componentCategoryToString(ComponentCategory category) {
    switch (category) {
        case ComponentCategory::FLIGHT_CONTROL_COMPUTER: return "FCC";
        case ComponentCategory::SENSOR: return "SENSOR";
        case ComponentCategory::ACTUATOR: return "ACTUATOR";
        case ComponentCategory::POWER_SUPPLY: return "POWER";
        case ComponentCategory::DATA_BUS: return "DATA_BUS";
        case ComponentCategory::SERVO: return "SERVO";
        case ComponentCategory::INTERFACE_MODULE: return "INTERFACE";
        case ComponentCategory::PROCESSOR: return "PROCESSOR";
        case ComponentCategory::MEMORY: return "MEMORY";
        case ComponentCategory::THERMAL_MANAGEMENT: return "THERMAL";
        case ComponentCategory::ENVELOPE_PROTECTION: return "FEP";
        case ComponentCategory::MODE_MANAGER: return "MODE_MGR";
        default: return "UNKNOWN";
    }
}

ComponentCategory stringToComponentCategory(const std::string& category_str) {
    if (category_str == "FCC") return ComponentCategory::FLIGHT_CONTROL_COMPUTER;
    if (category_str == "SENSOR") return ComponentCategory::SENSOR;
    if (category_str == "ACTUATOR") return ComponentCategory::ACTUATOR;
    if (category_str == "POWER") return ComponentCategory::POWER_SUPPLY;
    if (category_str == "DATA_BUS") return ComponentCategory::DATA_BUS;
    if (category_str == "SERVO") return ComponentCategory::SERVO;
    if (category_str == "INTERFACE") return ComponentCategory::INTERFACE_MODULE;
    if (category_str == "PROCESSOR") return ComponentCategory::PROCESSOR;
    if (category_str == "MEMORY") return ComponentCategory::MEMORY;
    if (category_str == "THERMAL") return ComponentCategory::THERMAL_MANAGEMENT;
    if (category_str == "FEP") return ComponentCategory::ENVELOPE_PROTECTION;
    if (category_str == "MODE_MGR") return ComponentCategory::MODE_MANAGER;
    return ComponentCategory::UNKNOWN;
}

std::string componentStatusToString(ComponentStatus status) {
    switch (status) {
        case ComponentStatus::OPERATIONAL: return "OPERATIONAL";
        case ComponentStatus::DEGRADED: return "DEGRADED";
        case ComponentStatus::FAILED: return "FAILED";
        case ComponentStatus::MAINTENANCE: return "MAINTENANCE";
        case ComponentStatus::DEACTIVATED: return "DEACTIVATED";
        case ComponentStatus::STANDBY: return "STANDBY";
        default: return "UNKNOWN";
    }
}

ComponentStatus stringToComponentStatus(const std::string& status_str) {
    if (status_str == "OPERATIONAL") return ComponentStatus::OPERATIONAL;
    if (status_str == "DEGRADED") return ComponentStatus::DEGRADED;
    if (status_str == "FAILED") return ComponentStatus::FAILED;
    if (status_str == "MAINTENANCE") return ComponentStatus::MAINTENANCE;
    if (status_str == "DEACTIVATED") return ComponentStatus::DEACTIVATED;
    if (status_str == "STANDBY") return ComponentStatus::STANDBY;
    return ComponentStatus::OPERATIONAL;
}

std::string failureSeverityToString(FailureSeverity severity) {
    switch (severity) {
        case FailureSeverity::NO_SAFETY_EFFECT: return "NO_SAFETY_EFFECT";
        case FailureSeverity::MINOR: return "MINOR";
        case FailureSeverity::MAJOR: return "MAJOR";
        case FailureSeverity::HAZARDOUS: return "HAZARDOUS";
        case FailureSeverity::CATASTROPHIC: return "CATASTROPHIC";
        default: return "UNKNOWN";
    }
}

FailureSeverity stringToFailureSeverity(const std::string& severity_str) {
    if (severity_str == "NO_SAFETY_EFFECT") return FailureSeverity::NO_SAFETY_EFFECT;
    if (severity_str == "MINOR") return FailureSeverity::MINOR;
    if (severity_str == "MAJOR") return FailureSeverity::MAJOR;
    if (severity_str == "HAZARDOUS") return FailureSeverity::HAZARDOUS;
    if (severity_str == "CATASTROPHIC") return FailureSeverity::CATASTROPHIC;
    return FailureSeverity::MINOR;
}

double millisecondsToHours(uint64_t milliseconds) {
    return static_cast<double>(milliseconds) / (1000.0 * 60.0 * 60.0);
}

uint64_t hoursToMilliseconds(double hours) {
    return static_cast<uint64_t>(hours * 1000.0 * 60.0 * 60.0);
}

}  // namespace ap
