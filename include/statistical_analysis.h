#ifndef STATISTICAL_ANALYSIS_H
#define STATISTICAL_ANALYSIS_H

#include <vector>
#include <cmath>
#include <algorithm>
#include <numeric>

namespace ap {
namespace analysis {

struct StatisticalSummary {
    double mean = 0.0;
    double median = 0.0;
    double std_dev = 0.0;
    double variance = 0.0;
    double min = 0.0;
    double max = 0.0;
    double percentile_95 = 0.0;
    double percentile_99 = 0.0;
    double percentile_999 = 0.0;
    double percentile_9999 = 0.0;
    size_t sample_count = 0;
};

struct ConfidenceInterval {
    double lower_bound = 0.0;
    double upper_bound = 0.0;
    double confidence_level = 0.95;
    double point_estimate = 0.0;
};

class StatisticalAnalyzer {
public:
    StatisticalAnalyzer() = default;

    StatisticalSummary computeSummary(const std::vector<double>& data) const {
        StatisticalSummary summary;
        if (data.empty()) return summary;

        summary.sample_count = data.size();

        double sum = std::accumulate(data.begin(), data.end(), 0.0);
        summary.mean = sum / static_cast<double>(data.size());

        std::vector<double> sorted_data = data;
        std::sort(sorted_data.begin(), sorted_data.end());

        summary.min = sorted_data.front();
        summary.max = sorted_data.back();

        size_t n = sorted_data.size();
        summary.median = (n % 2 == 0) ?
            (sorted_data[n/2 - 1] + sorted_data[n/2]) / 2.0 :
            sorted_data[n/2];

        double sq_sum = 0.0;
        for (double val : data) {
            sq_sum += (val - summary.mean) * (val - summary.mean);
        }
        summary.variance = sq_sum / static_cast<double>(data.size());
        summary.std_dev = std::sqrt(summary.variance);

        auto percentile = [&sorted_data](double p) -> double {
            if (sorted_data.empty()) return 0.0;
            double idx = p * static_cast<double>(sorted_data.size() - 1);
            size_t lower = static_cast<size_t>(idx);
            size_t upper = lower + 1;
            if (upper >= sorted_data.size()) return sorted_data.back();
            double frac = idx - static_cast<double>(lower);
            return sorted_data[lower] * (1.0 - frac) + sorted_data[upper] * frac;
        };

        summary.percentile_95 = percentile(0.95);
        summary.percentile_99 = percentile(0.99);
        summary.percentile_999 = percentile(0.999);
        summary.percentile_9999 = percentile(0.9999);

        return summary;
    }

    ConfidenceInterval computeConfidenceInterval(const std::vector<double>& data,
                                                  double confidence_level = 0.95) const {
        ConfidenceInterval ci;
        ci.confidence_level = confidence_level;

        if (data.empty()) return ci;

        double sum = std::accumulate(data.begin(), data.end(), 0.0);
        double mean = sum / static_cast<double>(data.size());
        ci.point_estimate = mean;

        double sq_sum = 0.0;
        for (double val : data) {
            sq_sum += (val - mean) * (val - mean);
        }
        double std_dev = std::sqrt(sq_sum / static_cast<double>(data.size()));

        double z_score = 1.96;
        if (confidence_level >= 0.99) z_score = 2.576;
        else if (confidence_level >= 0.95) z_score = 1.96;
        else if (confidence_level >= 0.90) z_score = 1.645;

        double margin = z_score * std_dev / std::sqrt(static_cast<double>(data.size()));
        ci.lower_bound = mean - margin;
        ci.upper_bound = mean + margin;

        return ci;
    }
};

}  // namespace analysis
}  // namespace ap

#endif  // STATISTICAL_ANALYSIS_H
