#ifndef TRANSIENT_METRICS_VISUALIZER_H
#define TRANSIENT_METRICS_VISUALIZER_H

#include "failover_transient_metrics_collector.h"
#include "transient_disruption_validator.h"
#include <string>
#include <vector>
#include <map>

namespace ap {

/**
 * @brief Chart configuration for visualization
 */
struct ChartConfig {
    std::string title;
    std::string x_label;
    std::string y_label;
    std::string chart_type; // "line", "bar", "scatter", "heatmap"
    bool show_legend = true;
    bool show_grid = true;
    int width = 800;
    int height = 400;
};

/**
 * @brief Visualization data series
 */
struct DataSeries {
    std::string name;
    std::vector<double> x_values;
    std::vector<double> y_values;
    std::string color;
    std::string style; // "solid", "dashed", "dotted"
};

/**
 * @brief Transient metrics visualizer for DO-178C reporting
 *
 * Generates interactive visualizations of failover transient behavior
 * for certification evidence and analysis.
 *
 * DAL: A (critical for certification evidence)
 */
class TransientMetricsVisualizer {
public:
    TransientMetricsVisualizer();
    ~TransientMetricsVisualizer() = default;

    /**
     * @brief Generate time series plot of transient behavior
     * @param metrics Failover event metrics
     * @return HTML/JavaScript code for visualization
     */
    std::string generateTimeSeriesPlot(const FailoverEventMetrics& metrics);

    /**
     * @brief Generate rate-of-change plot
     * @param metrics Failover event metrics
     * @return HTML/JavaScript code for visualization
     */
    std::string generateRateOfChangePlot(const FailoverEventMetrics& metrics);

    /**
     * @brief Generate compliance dashboard
     * @param validation_reports Recent validation reports
     * @return HTML/JavaScript code for dashboard
     */
    std::string generateComplianceDashboard(
        const std::vector<TransientValidationReport>& validation_reports);

    /**
     * @brief Generate frequency spectrum plot
     * @param metrics Failover event metrics
     * @return HTML/JavaScript code for visualization
     */
    std::string generateFrequencySpectrumPlot(const FailoverEventMetrics& metrics);

    /**
     * @brief Generate constraint violation heatmap
     * @param violations Historical violations
     * @return HTML/JavaScript code for heatmap
     */
    std::string generateViolationHeatmap(
        const std::vector<ConstraintViolation>& violations);

    /**
     * @brief Generate trend analysis charts
     * @param trend_data Trend analysis results
     * @return HTML/JavaScript code for trend charts
     */
    std::string generateTrendCharts(const TransientTrendAnalysis& trend_data);

    /**
     * @brief Generate comparative analysis plot
     * @param metrics_list Multiple failover events
     * @return HTML/JavaScript code for comparison
     */
    std::string generateComparativeAnalysis(
        const std::vector<FailoverEventMetrics>& metrics_list);

    /**
     * @brief Generate complete visualization report
     * @param metrics Recent metrics data
     * @param reports Validation reports
     * @param violations Constraint violations
     * @return Complete HTML document with all visualizations
     */
    std::string generateCompleteVisualizationReport(
        const std::vector<FailoverEventMetrics>& metrics,
        const std::vector<TransientValidationReport>& reports,
        const std::vector<ConstraintViolation>& violations);

    /**
     * @brief Set custom chart configuration
     * @param config Chart configuration
     */
    void setChartConfig(const ChartConfig& config);

private:
    /**
     * @brief Generate Chart.js setup code
     * @return JavaScript library includes
     */
    std::string generateChartJsSetup();

    /**
     * @brief Create line chart
     * @param chart_id Unique chart identifier
     * @param config Chart configuration
     * @param series Data series to plot
     * @return HTML/JavaScript for chart
     */
    std::string createLineChart(const std::string& chart_id,
                               const ChartConfig& config,
                               const std::vector<DataSeries>& series);

    /**
     * @brief Create bar chart
     * @param chart_id Unique chart identifier
     * @param config Chart configuration
     * @param labels Category labels
     * @param values Data values
     * @return HTML/JavaScript for chart
     */
    std::string createBarChart(const std::string& chart_id,
                              const ChartConfig& config,
                              const std::vector<std::string>& labels,
                              const std::vector<double>& values);

    /**
     * @brief Create scatter plot
     * @param chart_id Unique chart identifier
     * @param config Chart configuration
     * @param series Data series to plot
     * @return HTML/JavaScript for chart
     */
    std::string createScatterPlot(const std::string& chart_id,
                                 const ChartConfig& config,
                                 const std::vector<DataSeries>& series);

    /**
     * @brief Create gauge chart for compliance
     * @param chart_id Unique chart identifier
     * @param value Compliance percentage
     * @param title Gauge title
     * @return HTML/JavaScript for gauge
     */
    std::string createGaugeChart(const std::string& chart_id,
                                double value,
                                const std::string& title);

    /**
     * @brief Convert time series data to Chart.js format
     * @param samples Transient samples
     * @return Formatted data series
     */
    std::vector<DataSeries> convertToDataSeries(
        const std::vector<TransientSample>& samples);

    /**
     * @brief Generate CSS styles
     * @return CSS style definitions
     */
    std::string generateStyles();

    /**
     * @brief Generate interactive controls
     * @return HTML/JavaScript for controls
     */
    std::string generateInteractiveControls();

    // Chart configuration
    ChartConfig default_config_;

    // Color palette for consistent visualization
    std::vector<std::string> color_palette_ = {
        "#3366cc", "#dc3912", "#ff9900", "#109618",
        "#990099", "#3b3eac", "#0099c6", "#dd4477"
    };

    // Chart ID counter for unique identifiers
    mutable int chart_counter_ = 0;
};

} // namespace ap

#endif // TRANSIENT_METRICS_VISUALIZER_H