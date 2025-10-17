#include "transient_metrics_visualizer.h"
#include <sstream>
#include <iomanip>
#include <algorithm>
#include <cmath>

namespace ap {

TransientMetricsVisualizer::TransientMetricsVisualizer() {
    default_config_.title = "Transient Behavior Analysis";
    default_config_.x_label = "Time (ms)";
    default_config_.y_label = "Value";
    default_config_.chart_type = "line";
    default_config_.show_legend = true;
    default_config_.show_grid = true;
    default_config_.width = 800;
    default_config_.height = 400;
}

std::string TransientMetricsVisualizer::generateTimeSeriesPlot(const FailoverEventMetrics& metrics) {
    std::stringstream ss;

    // Convert samples to data series
    auto data_series = convertToDataSeries(metrics.samples);

    // Create configuration for time series
    ChartConfig config = default_config_;
    config.title = "Failover Transient Time Series - Channel " +
                  std::to_string(metrics.source_channel) + " to " +
                  std::to_string(metrics.target_channel);
    config.x_label = "Time (ms)";
    config.y_label = "Control Surface Deflection (deg/%)";

    // Generate the chart
    std::string chart_id = "timeseries_" + std::to_string(++chart_counter_);
    ss << createLineChart(chart_id, config, data_series);

    // Add annotations for key events
    ss << "<script>\n";
    ss << "// Add annotations for settling time and violations\n";
    ss << "const settling_time = " << metrics.statistics.settling_time_ms << ";\n";
    ss << "const peak_time = " << metrics.statistics.peak_time_ms << ";\n";
    ss << "</script>\n";

    return ss.str();
}

std::string TransientMetricsVisualizer::generateRateOfChangePlot(const FailoverEventMetrics& metrics) {
    std::stringstream ss;

    // Create data series for rates
    std::vector<DataSeries> rate_series;

    DataSeries elevator_rate;
    elevator_rate.name = "Elevator Rate";
    elevator_rate.color = color_palette_[0];

    DataSeries aileron_rate;
    aileron_rate.name = "Aileron Rate";
    aileron_rate.color = color_palette_[1];

    DataSeries rudder_rate;
    rudder_rate.name = "Rudder Rate";
    rudder_rate.color = color_palette_[2];

    DataSeries throttle_rate;
    throttle_rate.name = "Throttle Rate";
    throttle_rate.color = color_palette_[3];

    // Extract rate data from samples
    for (const auto& sample : metrics.samples) {
        double time_ms = sample.elapsed_ms;

        elevator_rate.x_values.push_back(time_ms);
        elevator_rate.y_values.push_back(sample.elevator_rate);

        aileron_rate.x_values.push_back(time_ms);
        aileron_rate.y_values.push_back(sample.aileron_rate);

        rudder_rate.x_values.push_back(time_ms);
        rudder_rate.y_values.push_back(sample.rudder_rate);

        throttle_rate.x_values.push_back(time_ms);
        throttle_rate.y_values.push_back(sample.throttle_rate);
    }

    rate_series.push_back(elevator_rate);
    rate_series.push_back(aileron_rate);
    rate_series.push_back(rudder_rate);
    rate_series.push_back(throttle_rate);

    // Configure chart
    ChartConfig config = default_config_;
    config.title = "Control Surface Rate of Change During Failover";
    config.x_label = "Time (ms)";
    config.y_label = "Rate (deg/s or %/s)";

    std::string chart_id = "rate_" + std::to_string(++chart_counter_);
    ss << createLineChart(chart_id, config, rate_series);

    // Add DO-178C limit lines
    ss << "<script>\n";
    ss << "// Add DO-178C rate limit annotations\n";
    ss << "const elevatorLimit = 10.0;\n";
    ss << "const aileronLimit = 15.0;\n";
    ss << "const rudderLimit = 8.0;\n";
    ss << "const throttleLimit = 20.0;\n";
    ss << "</script>\n";

    return ss.str();
}

std::string TransientMetricsVisualizer::generateComplianceDashboard(
    const std::vector<TransientValidationReport>& validation_reports) {

    std::stringstream ss;

    ss << "<div class='compliance-dashboard'>\n";
    ss << "<h2>DO-178C Transient Compliance Dashboard</h2>\n";

    // Calculate overall compliance
    int total_checks = 0;
    int passed_checks = 0;
    int critical_violations = 0;

    for (const auto& report : validation_reports) {
        total_checks += report.total_constraints_checked;
        passed_checks += report.constraints_passed;
        critical_violations += report.critical_violations;
    }

    double compliance_pct = total_checks > 0 ?
        (static_cast<double>(passed_checks) / total_checks * 100.0) : 100.0;

    // Create gauge charts
    ss << "<div class='gauge-container'>\n";

    // Overall compliance gauge
    std::string gauge_id = "compliance_gauge_" + std::to_string(++chart_counter_);
    ss << createGaugeChart(gauge_id, compliance_pct, "Overall Compliance");

    // Critical violations counter
    ss << "<div class='violation-counter'>\n";
    ss << "<h3>Critical Violations</h3>\n";
    ss << "<div class='violation-count "
       << (critical_violations > 0 ? "critical" : "ok") << "'>"
       << critical_violations << "</div>\n";
    ss << "</div>\n";

    ss << "</div>\n"; // gauge-container

    // Compliance trend chart
    if (validation_reports.size() > 1) {
        std::vector<std::string> labels;
        std::vector<double> compliance_values;

        for (size_t i = 0; i < validation_reports.size(); i++) {
            const auto& report = validation_reports[i];
            labels.push_back("Test " + std::to_string(i + 1));

            double report_compliance = report.total_constraints_checked > 0 ?
                (static_cast<double>(report.constraints_passed) /
                 report.total_constraints_checked * 100.0) : 100.0;
            compliance_values.push_back(report_compliance);
        }

        ChartConfig trend_config;
        trend_config.title = "Compliance Trend";
        trend_config.x_label = "Test Number";
        trend_config.y_label = "Compliance %";
        trend_config.width = 600;
        trend_config.height = 300;

        std::string trend_id = "compliance_trend_" + std::to_string(++chart_counter_);
        ss << createBarChart(trend_id, trend_config, labels, compliance_values);
    }

    // Constraint violation breakdown
    std::map<std::string, int> violation_counts;
    for (const auto& report : validation_reports) {
        for (const auto& violation : report.violations) {
            violation_counts[violation.parameter_name]++;
        }
    }

    if (!violation_counts.empty()) {
        ss << "<div class='violation-breakdown'>\n";
        ss << "<h3>Violation Breakdown by Constraint</h3>\n";
        ss << "<table class='violation-table'>\n";
        ss << "<tr><th>Constraint</th><th>Violations</th></tr>\n";

        for (const auto& [constraint, count] : violation_counts) {
            ss << "<tr><td>" << constraint << "</td><td>" << count << "</td></tr>\n";
        }

        ss << "</table>\n";
        ss << "</div>\n";
    }

    ss << "</div>\n"; // compliance-dashboard

    return ss.str();
}

std::string TransientMetricsVisualizer::generateCompleteVisualizationReport(
    const std::vector<FailoverEventMetrics>& metrics,
    const std::vector<TransientValidationReport>& reports,
    const std::vector<ConstraintViolation>& violations) {

    std::stringstream ss;

    // HTML document structure
    ss << "<!DOCTYPE html>\n";
    ss << "<html>\n";
    ss << "<head>\n";
    ss << "<title>FCC Transient Disruption Analysis Report</title>\n";
    ss << generateStyles();
    ss << generateChartJsSetup();
    ss << "</head>\n";
    ss << "<body>\n";

    ss << "<div class='container'>\n";
    ss << "<h1>Flight Control Computer - Channel Failover Transient Analysis</h1>\n";
    ss << "<p class='subtitle'>DO-178C Compliance Visualization Report</p>\n";

    // Executive summary
    ss << "<div class='executive-summary'>\n";
    ss << "<h2>Executive Summary</h2>\n";

    // Calculate key metrics
    double avg_settling_time = 0.0;
    double max_rate = 0.0;
    int samples_count = 0;

    for (const auto& metric : metrics) {
        avg_settling_time += metric.statistics.settling_time_ms;
        max_rate = std::max(max_rate, metric.statistics.max_elevator_rate);
        max_rate = std::max(max_rate, metric.statistics.max_aileron_rate);
        max_rate = std::max(max_rate, metric.statistics.max_rudder_rate);
        samples_count++;
    }

    if (samples_count > 0) {
        avg_settling_time /= samples_count;
    }

    ss << "<div class='metric-cards'>\n";
    ss << "<div class='metric-card'>\n";
    ss << "<div class='metric-value'>" << std::fixed << std::setprecision(1)
       << avg_settling_time << " ms</div>\n";
    ss << "<div class='metric-label'>Avg Settling Time</div>\n";
    ss << "</div>\n";

    ss << "<div class='metric-card'>\n";
    ss << "<div class='metric-value'>" << std::fixed << std::setprecision(1)
       << max_rate << " deg/s</div>\n";
    ss << "<div class='metric-label'>Max Rate of Change</div>\n";
    ss << "</div>\n";

    ss << "<div class='metric-card'>\n";
    ss << "<div class='metric-value'>" << violations.size() << "</div>\n";
    ss << "<div class='metric-label'>Total Violations</div>\n";
    ss << "</div>\n";
    ss << "</div>\n"; // metric-cards

    ss << "</div>\n"; // executive-summary

    // Compliance dashboard
    ss << generateComplianceDashboard(reports);

    // Individual failover analyses
    ss << "<div class='failover-analyses'>\n";
    ss << "<h2>Detailed Failover Analyses</h2>\n";

    int analysis_num = 1;
    for (const auto& metric : metrics) {
        ss << "<div class='failover-section'>\n";
        ss << "<h3>Failover " << analysis_num++ << " - Channel "
           << metric.source_channel << " to " << metric.target_channel << "</h3>\n";

        // Time series plot
        ss << generateTimeSeriesPlot(metric);

        // Rate of change plot
        ss << generateRateOfChangePlot(metric);

        // Frequency spectrum if available
        if (!metric.statistics.frequency_spectrum.empty()) {
            ss << generateFrequencySpectrumPlot(metric);
        }

        ss << "</div>\n"; // failover-section
    }
    ss << "</div>\n"; // failover-analyses

    // Violation heatmap
    if (!violations.empty()) {
        ss << "<div class='violation-analysis'>\n";
        ss << "<h2>Constraint Violation Analysis</h2>\n";
        ss << generateViolationHeatmap(violations);
        ss << "</div>\n";
    }

    // Interactive controls
    ss << generateInteractiveControls();

    ss << "</div>\n"; // container
    ss << "</body>\n";
    ss << "</html>\n";

    return ss.str();
}

std::string TransientMetricsVisualizer::generateChartJsSetup() {
    return R"(
<script src="https://cdn.jsdelivr.net/npm/chart.js@4.4.0/dist/chart.umd.min.js"></script>
<script src="https://cdn.jsdelivr.net/npm/chartjs-plugin-annotation@3.0.1/dist/chartjs-plugin-annotation.min.js"></script>
<script>
Chart.defaults.font.family = 'Arial, sans-serif';
Chart.defaults.font.size = 12;
Chart.defaults.color = '#333';
</script>
)";
}

std::string TransientMetricsVisualizer::generateStyles() {
    return R"(
<style>
body {
    font-family: Arial, sans-serif;
    line-height: 1.6;
    color: #333;
    margin: 0;
    padding: 0;
    background-color: #f4f4f4;
}

.container {
    max-width: 1200px;
    margin: 0 auto;
    padding: 20px;
    background-color: white;
    box-shadow: 0 0 10px rgba(0,0,0,0.1);
}

h1 {
    color: #2c3e50;
    border-bottom: 3px solid #3366cc;
    padding-bottom: 10px;
}

.subtitle {
    color: #666;
    font-style: italic;
    margin-top: -10px;
}

.executive-summary {
    background-color: #f8f9fa;
    padding: 20px;
    border-radius: 8px;
    margin-bottom: 30px;
}

.metric-cards {
    display: flex;
    justify-content: space-around;
    margin-top: 20px;
}

.metric-card {
    background-color: white;
    padding: 20px;
    border-radius: 8px;
    box-shadow: 0 2px 4px rgba(0,0,0,0.1);
    text-align: center;
    min-width: 150px;
}

.metric-value {
    font-size: 2em;
    font-weight: bold;
    color: #3366cc;
}

.metric-label {
    color: #666;
    margin-top: 5px;
}

.compliance-dashboard {
    background-color: #fff;
    padding: 20px;
    border-radius: 8px;
    margin-bottom: 30px;
    border: 1px solid #ddd;
}

.gauge-container {
    display: flex;
    justify-content: space-around;
    align-items: center;
    margin: 20px 0;
}

.violation-counter {
    text-align: center;
}

.violation-count {
    font-size: 3em;
    font-weight: bold;
    padding: 20px;
    border-radius: 50%;
    width: 100px;
    height: 100px;
    display: flex;
    align-items: center;
    justify-content: center;
}

.violation-count.ok {
    background-color: #28a745;
    color: white;
}

.violation-count.critical {
    background-color: #dc3545;
    color: white;
}

.failover-section {
    margin-bottom: 40px;
    padding: 20px;
    background-color: #f8f9fa;
    border-radius: 8px;
}

.chart-container {
    position: relative;
    height: 400px;
    margin: 20px 0;
}

.violation-table {
    width: 100%;
    border-collapse: collapse;
    margin-top: 20px;
}

.violation-table th, .violation-table td {
    padding: 10px;
    text-align: left;
    border-bottom: 1px solid #ddd;
}

.violation-table th {
    background-color: #3366cc;
    color: white;
}

.controls {
    background-color: #f8f9fa;
    padding: 15px;
    border-radius: 8px;
    margin-top: 30px;
}

button {
    background-color: #3366cc;
    color: white;
    border: none;
    padding: 10px 20px;
    border-radius: 4px;
    cursor: pointer;
    margin-right: 10px;
}

button:hover {
    background-color: #2851a3;
}
</style>
)";
}

std::string TransientMetricsVisualizer::createLineChart(
    const std::string& chart_id,
    const ChartConfig& config,
    const std::vector<DataSeries>& series) {

    std::stringstream ss;

    ss << "<div class='chart-container'>\n";
    ss << "<canvas id='" << chart_id << "'></canvas>\n";
    ss << "</div>\n";

    ss << "<script>\n";
    ss << "const ctx_" << chart_id << " = document.getElementById('" << chart_id << "').getContext('2d');\n";
    ss << "const chart_" << chart_id << " = new Chart(ctx_" << chart_id << ", {\n";
    ss << "  type: 'line',\n";
    ss << "  data: {\n";
    ss << "    datasets: [\n";

    for (size_t i = 0; i < series.size(); i++) {
        const auto& s = series[i];
        ss << "      {\n";
        ss << "        label: '" << s.name << "',\n";
        ss << "        data: [\n";

        for (size_t j = 0; j < s.x_values.size(); j++) {
            ss << "          {x: " << s.x_values[j] << ", y: " << s.y_values[j] << "}";
            if (j < s.x_values.size() - 1) ss << ",";
            ss << "\n";
        }

        ss << "        ],\n";
        ss << "        borderColor: '" << s.color << "',\n";
        ss << "        backgroundColor: '" << s.color << "20',\n";
        ss << "        fill: false,\n";
        ss << "        tension: 0.1\n";
        ss << "      }";
        if (i < series.size() - 1) ss << ",";
        ss << "\n";
    }

    ss << "    ]\n";
    ss << "  },\n";
    ss << "  options: {\n";
    ss << "    responsive: true,\n";
    ss << "    maintainAspectRatio: false,\n";
    ss << "    plugins: {\n";
    ss << "      title: {\n";
    ss << "        display: true,\n";
    ss << "        text: '" << config.title << "'\n";
    ss << "      },\n";
    ss << "      legend: {\n";
    ss << "        display: " << (config.show_legend ? "true" : "false") << "\n";
    ss << "      }\n";
    ss << "    },\n";
    ss << "    scales: {\n";
    ss << "      x: {\n";
    ss << "        type: 'linear',\n";
    ss << "        display: true,\n";
    ss << "        title: {\n";
    ss << "          display: true,\n";
    ss << "          text: '" << config.x_label << "'\n";
    ss << "        }\n";
    ss << "      },\n";
    ss << "      y: {\n";
    ss << "        display: true,\n";
    ss << "        title: {\n";
    ss << "          display: true,\n";
    ss << "          text: '" << config.y_label << "'\n";
    ss << "        }\n";
    ss << "      }\n";
    ss << "    }\n";
    ss << "  }\n";
    ss << "});\n";
    ss << "</script>\n";

    return ss.str();
}

std::string TransientMetricsVisualizer::createGaugeChart(
    const std::string& chart_id,
    double value,
    const std::string& title) {

    std::stringstream ss;

    // Simple gauge implementation using doughnut chart
    ss << "<div class='gauge-chart'>\n";
    ss << "<canvas id='" << chart_id << "' width='200' height='200'></canvas>\n";
    ss << "</div>\n";

    ss << "<script>\n";
    ss << "const gauge_" << chart_id << " = new Chart(document.getElementById('" << chart_id << "'), {\n";
    ss << "  type: 'doughnut',\n";
    ss << "  data: {\n";
    ss << "    datasets: [{\n";
    ss << "      data: [" << value << ", " << (100 - value) << "],\n";
    ss << "      backgroundColor: [\n";
    ss << "        " << (value >= 95 ? "'#28a745'" : value >= 80 ? "'#ffc107'" : "'#dc3545'") << ",\n";
    ss << "        '#e0e0e0'\n";
    ss << "      ],\n";
    ss << "      borderWidth: 0\n";
    ss << "    }]\n";
    ss << "  },\n";
    ss << "  options: {\n";
    ss << "    circumference: 180,\n";
    ss << "    rotation: 270,\n";
    ss << "    cutout: '75%',\n";
    ss << "    plugins: {\n";
    ss << "      legend: { display: false },\n";
    ss << "      tooltip: { enabled: false },\n";
    ss << "      title: {\n";
    ss << "        display: true,\n";
    ss << "        text: ['" << title << "', '" << std::fixed << std::setprecision(1)
       << value << "%'],\n";
    ss << "        position: 'bottom',\n";
    ss << "        font: { size: 16 }\n";
    ss << "      }\n";
    ss << "    }\n";
    ss << "  }\n";
    ss << "});\n";
    ss << "</script>\n";

    return ss.str();
}

std::vector<DataSeries> TransientMetricsVisualizer::convertToDataSeries(
    const std::vector<TransientSample>& samples) {

    std::vector<DataSeries> series;

    DataSeries elevator;
    elevator.name = "Elevator";
    elevator.color = color_palette_[0];

    DataSeries aileron;
    aileron.name = "Aileron";
    aileron.color = color_palette_[1];

    DataSeries rudder;
    rudder.name = "Rudder";
    rudder.color = color_palette_[2];

    DataSeries throttle;
    throttle.name = "Throttle";
    throttle.color = color_palette_[3];

    for (const auto& sample : samples) {
        elevator.x_values.push_back(sample.elapsed_ms);
        elevator.y_values.push_back(sample.commands.elevator_deflection);

        aileron.x_values.push_back(sample.elapsed_ms);
        aileron.y_values.push_back(sample.commands.aileron_deflection);

        rudder.x_values.push_back(sample.elapsed_ms);
        rudder.y_values.push_back(sample.commands.rudder_deflection);

        throttle.x_values.push_back(sample.elapsed_ms);
        throttle.y_values.push_back(sample.commands.throttle_percent);
    }

    series.push_back(elevator);
    series.push_back(aileron);
    series.push_back(rudder);
    series.push_back(throttle);

    return series;
}

std::string TransientMetricsVisualizer::generateInteractiveControls() {
    return R"(
<div class='controls'>
    <h3>Report Controls</h3>
    <button onclick='window.print()'>Print Report</button>
    <button onclick='exportData()'>Export Data</button>
    <button onclick='toggleCharts()'>Toggle All Charts</button>
</div>

<script>
function exportData() {
    // Implementation would export chart data to CSV
    alert('Export functionality would be implemented here');
}

function toggleCharts() {
    const charts = document.querySelectorAll('.chart-container');
    charts.forEach(chart => {
        chart.style.display = chart.style.display === 'none' ? 'block' : 'none';
    });
}
</script>
)";
}

// Stub implementations for remaining methods
std::string TransientMetricsVisualizer::generateFrequencySpectrumPlot(const FailoverEventMetrics& metrics) {
    // Implementation would create frequency spectrum visualization
    return "<div class='frequency-plot'>Frequency spectrum analysis visualization</div>";
}

std::string TransientMetricsVisualizer::generateViolationHeatmap(
    const std::vector<ConstraintViolation>& violations) {
    // Implementation would create violation heatmap
    return "<div class='violation-heatmap'>Constraint violation heatmap visualization</div>";
}

std::string TransientMetricsVisualizer::generateTrendCharts(const TransientTrendAnalysis& trend_data) {
    // Implementation would create trend analysis charts
    return "<div class='trend-charts'>Trend analysis visualization</div>";
}

std::string TransientMetricsVisualizer::generateComparativeAnalysis(
    const std::vector<FailoverEventMetrics>& metrics_list) {
    // Implementation would create comparative analysis
    return "<div class='comparative-analysis'>Comparative analysis visualization</div>";
}

std::string TransientMetricsVisualizer::createBarChart(
    const std::string& chart_id,
    const ChartConfig& config,
    const std::vector<std::string>& labels,
    const std::vector<double>& values) {
    // Basic bar chart implementation
    std::stringstream ss;
    ss << "<div class='chart-container'><canvas id='" << chart_id << "'></canvas></div>";
    // JavaScript would follow similar pattern to line chart
    return ss.str();
}

std::string TransientMetricsVisualizer::createScatterPlot(
    const std::string& chart_id,
    const ChartConfig& config,
    const std::vector<DataSeries>& series) {
    // Scatter plot implementation
    return createLineChart(chart_id, config, series); // Reuse line chart with type change
}

void TransientMetricsVisualizer::setChartConfig(const ChartConfig& config) {
    default_config_ = config;
}

} // namespace ap