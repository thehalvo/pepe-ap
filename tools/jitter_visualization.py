#!/usr/bin/env python3
"""
Jitter Visualization Tool for Autopilot Control Loop Analysis

This tool parses jitter data exported from the jitter analysis framework and
creates visualizations to help understand jitter patterns, sources, and impacts.

Usage:
    python jitter_visualization.py <jitter_data_file.csv> [output_dir]
"""

import os
import sys
import csv
import argparse
import numpy as np
import matplotlib.pyplot as plt
from datetime import datetime
from scipy import signal
from scipy.fft import fft, fftfreq

def parse_args():
    """Parse command line arguments."""
    parser = argparse.ArgumentParser(description='Visualize control loop jitter data')
    parser.add_argument('jitter_file', help='CSV file containing jitter data')
    parser.add_argument('--output-dir', '-o', default='jitter_reports',
                        help='Directory to save visualizations')
    parser.add_argument('--title', '-t', default=None,
                        help='Title for the visualization')
    parser.add_argument('--format', '-f', default='png',
                        choices=['png', 'pdf', 'svg'],
                        help='Output file format')
    parser.add_argument('--show', '-s', action='store_true',
                        help='Show plots interactively')
    parser.add_argument('--all', '-a', action='store_true',
                        help='Generate all visualization types')
    parser.add_argument('--time-series', action='store_true',
                        help='Generate time series visualization')
    parser.add_argument('--histogram', action='store_true',
                        help='Generate histogram visualization')
    parser.add_argument('--heatmap', action='store_true',
                        help='Generate heatmap visualization')
    parser.add_argument('--fft', action='store_true',
                        help='Generate FFT visualization')
    parser.add_argument('--boxplot', action='store_true',
                        help='Generate boxplot visualization')
    parser.add_argument('--source-analysis', action='store_true',
                        help='Generate source analysis visualization')
    parser.add_argument('--summary', action='store_true',
                        help='Generate summary statistics report')
    return parser.parse_args()

def load_jitter_data(filename):
    """Load jitter data from CSV file."""
    data = {
        'timestamp': [],
        'absolute_jitter_ns': [],
        'relative_jitter_ns': [],
        'accumulated_jitter_ns': [],
        'likely_source': [],
        'exceeds_threshold': []
    }
    
    print(f"Loading jitter data from {filename}...")
    
    try:
        with open(filename, 'r') as csvfile:
            reader = csv.DictReader(csvfile)
            for row in reader:
                data['timestamp'].append(row['Timestamp'])
                data['absolute_jitter_ns'].append(float(row['AbsoluteJitter_ns']))
                data['relative_jitter_ns'].append(float(row['RelativeJitter_ns']))
                data['accumulated_jitter_ns'].append(float(row['AccumulatedJitter_ns']))
                data['likely_source'].append(row['LikelySource'])
                data['exceeds_threshold'].append(row['ExceedsThreshold'] == 'true')
        
        print(f"Loaded {len(data['timestamp'])} jitter data points")
        return data
    except Exception as e:
        print(f"Error loading jitter data: {e}")
        sys.exit(1)

def get_plot_filename(output_dir, base_name, format='png'):
    """Generate a filename for the plot."""
    if not os.path.exists(output_dir):
        os.makedirs(output_dir)
    return os.path.join(output_dir, f"{base_name}.{format}")

def time_series_visualization(data, output_dir, title=None, show=False, format='png'):
    """Create time series visualization of jitter data."""
    print("Generating time series visualization...")
    
    plt.figure(figsize=(12, 8))
    
    # Convert timestamps to sequential numbers for plotting
    x = np.arange(len(data['absolute_jitter_ns']))
    
    # Plot absolute jitter
    plt.subplot(3, 1, 1)
    plt.plot(x, data['absolute_jitter_ns'], 'b-', linewidth=1)
    plt.title('Absolute Jitter (deviation from ideal period)')
    plt.ylabel('Jitter (ns)')
    plt.grid(True, alpha=0.3)
    
    # Plot relative jitter
    plt.subplot(3, 1, 2)
    plt.plot(x, data['relative_jitter_ns'], 'g-', linewidth=1)
    plt.title('Relative Jitter (variation between consecutive cycles)')
    plt.ylabel('Jitter (ns)')
    plt.grid(True, alpha=0.3)
    
    # Plot accumulated jitter
    plt.subplot(3, 1, 3)
    plt.plot(x, data['accumulated_jitter_ns'], 'r-', linewidth=1)
    plt.title('Accumulated Jitter (drift over time)')
    plt.xlabel('Sample')
    plt.ylabel('Jitter (ns)')
    plt.grid(True, alpha=0.3)
    
    plt.tight_layout()
    
    # Add overall title if provided
    if title:
        plt.suptitle(title, fontsize=16, y=1.02)
    
    # Save the plot
    filename = get_plot_filename(output_dir, 'jitter_time_series', format)
    plt.savefig(filename, dpi=300, bbox_inches='tight')
    print(f"Saved time series visualization to {filename}")
    
    if show:
        plt.show()
    else:
        plt.close()

def histogram_visualization(data, output_dir, title=None, show=False, format='png'):
    """Create histogram visualization of jitter data."""
    print("Generating histogram visualization...")
    
    plt.figure(figsize=(12, 8))
    
    # Plot absolute jitter histogram
    plt.subplot(3, 1, 1)
    plt.hist(data['absolute_jitter_ns'], bins=50, alpha=0.7, color='b')
    plt.title('Absolute Jitter Distribution')
    plt.ylabel('Frequency')
    plt.grid(True, alpha=0.3)
    
    # Plot relative jitter histogram
    plt.subplot(3, 1, 2)
    plt.hist(data['relative_jitter_ns'], bins=50, alpha=0.7, color='g')
    plt.title('Relative Jitter Distribution')
    plt.ylabel('Frequency')
    plt.grid(True, alpha=0.3)
    
    # Plot accumulated jitter histogram
    plt.subplot(3, 1, 3)
    plt.hist(data['accumulated_jitter_ns'], bins=50, alpha=0.7, color='r')
    plt.title('Accumulated Jitter Distribution')
    plt.xlabel('Jitter (ns)')
    plt.ylabel('Frequency')
    plt.grid(True, alpha=0.3)
    
    plt.tight_layout()
    
    # Add overall title if provided
    if title:
        plt.suptitle(title, fontsize=16, y=1.02)
    
    # Save the plot
    filename = get_plot_filename(output_dir, 'jitter_histogram', format)
    plt.savefig(filename, dpi=300, bbox_inches='tight')
    print(f"Saved histogram visualization to {filename}")
    
    if show:
        plt.show()
    else:
        plt.close()

def fft_visualization(data, output_dir, title=None, show=False, format='png'):
    """Create FFT visualization of jitter data."""
    print("Generating FFT visualization...")
    
    plt.figure(figsize=(12, 8))
    
    # Apply Hanning window to reduce spectral leakage
    window = np.hanning(len(data['absolute_jitter_ns']))
    
    # Compute FFT of absolute jitter
    abs_jitter = np.array(data['absolute_jitter_ns'])
    abs_jitter_windowed = abs_jitter * window
    abs_fft = fft(abs_jitter_windowed)
    
    # Compute FFT of relative jitter
    rel_jitter = np.array(data['relative_jitter_ns'])
    rel_jitter_windowed = rel_jitter * window
    rel_fft = fft(rel_jitter_windowed)
    
    # Compute frequency bins
    n = len(abs_jitter)
    # Assume 50 Hz (20 ms) control loop, so sampling rate is 50 Hz
    sample_rate = 50.0
    freq = fftfreq(n, 1/sample_rate)[:n//2]
    
    # Plot absolute jitter FFT
    plt.subplot(2, 1, 1)
    plt.plot(freq, 2.0/n * np.abs(abs_fft[0:n//2]), 'b-')
    plt.title('Absolute Jitter Frequency Spectrum')
    plt.ylabel('Magnitude')
    plt.grid(True, alpha=0.3)
    
    # Plot relative jitter FFT
    plt.subplot(2, 1, 2)
    plt.plot(freq, 2.0/n * np.abs(rel_fft[0:n//2]), 'g-')
    plt.title('Relative Jitter Frequency Spectrum')
    plt.xlabel('Frequency (Hz)')
    plt.ylabel('Magnitude')
    plt.grid(True, alpha=0.3)
    
    plt.tight_layout()
    
    # Add overall title if provided
    if title:
        plt.suptitle(title, fontsize=16, y=1.02)
    
    # Save the plot
    filename = get_plot_filename(output_dir, 'jitter_fft', format)
    plt.savefig(filename, dpi=300, bbox_inches='tight')
    print(f"Saved FFT visualization to {filename}")
    
    if show:
        plt.show()
    else:
        plt.close()

def heatmap_visualization(data, output_dir, title=None, show=False, format='png'):
    """Create heatmap visualization of jitter distribution over time."""
    print("Generating heatmap visualization...")
    
    plt.figure(figsize=(12, 8))
    
    # Convert jitter data to sequential samples and bin them
    jitter_data = np.array(data['absolute_jitter_ns'])
    n_samples = len(jitter_data)
    
    # Create a 2D histogram (heatmap)
    sample_chunks = 100  # Divide samples into chunks
    jitter_bins = 50     # Number of jitter value bins
    
    chunk_size = n_samples // sample_chunks
    if chunk_size == 0:
        chunk_size = 1
    
    heatmap_data = np.zeros((jitter_bins, sample_chunks))
    
    for i in range(sample_chunks):
        start = i * chunk_size
        end = min((i + 1) * chunk_size, n_samples)
        if start >= n_samples:
            break
            
        chunk_data = jitter_data[start:end]
        if len(chunk_data) > 0:
            hist, _ = np.histogram(chunk_data, bins=jitter_bins, 
                                   range=(0, np.percentile(jitter_data, 99.5)))
            heatmap_data[:, i] = hist
    
    # Plot heatmap
    plt.imshow(heatmap_data, aspect='auto', cmap='viridis', 
               origin='lower', interpolation='bilinear')
    plt.colorbar(label='Frequency')
    plt.title('Jitter Distribution Heatmap Over Time')
    plt.xlabel('Time (sample chunks)')
    plt.ylabel('Jitter Value')
    plt.tight_layout()
    
    # Add overall title if provided
    if title:
        plt.suptitle(title, fontsize=16, y=1.02)
    
    # Save the plot
    filename = get_plot_filename(output_dir, 'jitter_heatmap', format)
    plt.savefig(filename, dpi=300, bbox_inches='tight')
    print(f"Saved heatmap visualization to {filename}")
    
    if show:
        plt.show()
    else:
        plt.close()

def boxplot_visualization(data, output_dir, title=None, show=False, format='png'):
    """Create boxplot visualization of jitter data."""
    print("Generating boxplot visualization...")
    
    plt.figure(figsize=(10, 6))
    
    # Prepare data for boxplot
    boxplot_data = [
        data['absolute_jitter_ns'],
        data['relative_jitter_ns']
    ]
    
    # Create boxplot
    bp = plt.boxplot(boxplot_data, labels=['Absolute Jitter', 'Relative Jitter'],
                    patch_artist=True)
    
    # Set colors
    colors = ['lightblue', 'lightgreen']
    for patch, color in zip(bp['boxes'], colors):
        patch.set_facecolor(color)
    
    plt.title('Jitter Distribution Boxplot')
    plt.ylabel('Jitter (ns)')
    plt.grid(True, alpha=0.3, axis='y')
    
    # Add overall title if provided
    if title:
        plt.suptitle(title, fontsize=16, y=1.02)
    
    # Save the plot
    filename = get_plot_filename(output_dir, 'jitter_boxplot', format)
    plt.savefig(filename, dpi=300, bbox_inches='tight')
    print(f"Saved boxplot visualization to {filename}")
    
    if show:
        plt.show()
    else:
        plt.close()

def source_analysis_visualization(data, output_dir, title=None, show=False, format='png'):
    """Create visualization of jitter sources."""
    print("Generating source analysis visualization...")
    
    plt.figure(figsize=(12, 8))
    
    # Count jitter sources
    sources = data['likely_source']
    source_counts = {}
    for source in sources:
        if source in source_counts:
            source_counts[source] += 1
        else:
            source_counts[source] = 1
    
    # Sort by count (descending)
    sorted_sources = sorted(source_counts.items(), key=lambda x: x[1], reverse=True)
    
    # Extract for plotting
    source_names = [s[0] for s in sorted_sources]
    source_values = [s[1] for s in sorted_sources]
    
    # Calculate percentages
    total = sum(source_values)
    percentages = [100 * v / total for v in source_values]
    
    # Plot source distribution
    plt.subplot(1, 2, 1)
    plt.bar(source_names, source_values, color='skyblue')
    plt.title('Jitter Source Distribution')
    plt.ylabel('Count')
    plt.xticks(rotation=45, ha='right')
    plt.grid(True, alpha=0.3, axis='y')
    
    # Plot pie chart
    plt.subplot(1, 2, 2)
    plt.pie(percentages, labels=source_names, autopct='%1.1f%%',
            startangle=90, colors=plt.cm.Paired(np.linspace(0, 1, len(source_names))))
    plt.axis('equal')
    plt.title('Jitter Source Percentage')
    
    plt.tight_layout()
    
    # Add overall title if provided
    if title:
        plt.suptitle(title, fontsize=16, y=1.02)
    
    # Save the plot
    filename = get_plot_filename(output_dir, 'jitter_source_analysis', format)
    plt.savefig(filename, dpi=300, bbox_inches='tight')
    print(f"Saved source analysis visualization to {filename}")
    
    if show:
        plt.show()
    else:
        plt.close()

def generate_summary_report(data, output_dir):
    """Generate a summary statistics report for jitter data."""
    print("Generating summary statistics report...")
    
    # Calculate statistics
    abs_jitter = np.array(data['absolute_jitter_ns'])
    rel_jitter = np.array(data['relative_jitter_ns'])
    acc_jitter = np.array(data['accumulated_jitter_ns'])
    
    # Count threshold violations
    threshold_violations = sum(data['exceeds_threshold'])
    
    # Summary statistics
    stats = {
        'Absolute Jitter (ns)': {
            'Min': np.min(abs_jitter),
            'Max': np.max(abs_jitter),
            'Mean': np.mean(abs_jitter),
            'Median': np.median(abs_jitter),
            'Std Dev': np.std(abs_jitter),
            '95th Percentile': np.percentile(abs_jitter, 95),
            '99th Percentile': np.percentile(abs_jitter, 99)
        },
        'Relative Jitter (ns)': {
            'Min': np.min(rel_jitter),
            'Max': np.max(rel_jitter),
            'Mean': np.mean(rel_jitter),
            'Median': np.median(rel_jitter),
            'Std Dev': np.std(rel_jitter),
            '95th Percentile': np.percentile(rel_jitter, 95),
            '99th Percentile': np.percentile(rel_jitter, 99)
        },
        'Accumulated Jitter (ns)': {
            'Min': np.min(acc_jitter),
            'Max': np.max(acc_jitter),
            'Final Value': acc_jitter[-1] if len(acc_jitter) > 0 else 0,
            'Mean Drift Rate': np.mean(acc_jitter) / len(acc_jitter) if len(acc_jitter) > 0 else 0
        },
        'Threshold Violations': {
            'Count': threshold_violations,
            'Percentage': 100 * threshold_violations / len(data['exceeds_threshold']) if len(data['exceeds_threshold']) > 0 else 0
        }
    }
    
    # Count jitter sources
    sources = data['likely_source']
    source_counts = {}
    for source in sources:
        if source in source_counts:
            source_counts[source] += 1
        else:
            source_counts[source] = 1
    
    # Calculate source percentages
    total = len(sources)
    source_percentages = {source: 100 * count / total for source, count in source_counts.items()}
    
    # Write report to file
    if not os.path.exists(output_dir):
        os.makedirs(output_dir)
    
    report_file = os.path.join(output_dir, 'jitter_summary_report.txt')
    
    with open(report_file, 'w') as f:
        f.write("===============================================\n")
        f.write("              JITTER ANALYSIS REPORT           \n")
        f.write("===============================================\n\n")
        
        f.write(f"Report generated: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}\n")
        f.write(f"Total samples analyzed: {len(data['absolute_jitter_ns'])}\n\n")
        
        f.write("STATISTICS SUMMARY\n")
        f.write("------------------\n\n")
        
        for category, category_stats in stats.items():
            f.write(f"{category}:\n")
            for stat_name, stat_value in category_stats.items():
                f.write(f"  {stat_name}: {stat_value:.2f}\n")
            f.write("\n")
        
        f.write("JITTER SOURCE ANALYSIS\n")
        f.write("----------------------\n\n")
        
        # Sort sources by percentage (descending)
        sorted_sources = sorted(source_percentages.items(), key=lambda x: x[1], reverse=True)
        
        for source, percentage in sorted_sources:
            f.write(f"{source}: {percentage:.2f}% ({source_counts[source]} occurrences)\n")
        
        f.write("\n")
        f.write("RECOMMENDATION\n")
        f.write("-------------\n\n")
        
        # Generate recommendation based on analysis
        if threshold_violations > 0:
            f.write("Jitter threshold violations detected.\n")
            
            # Find most common source for violations
            violation_sources = [data['likely_source'][i] for i, exceeds in enumerate(data['exceeds_threshold']) if exceeds]
            
            if violation_sources:
                violation_source_counts = {}
                for source in violation_sources:
                    if source in violation_source_counts:
                        violation_source_counts[source] += 1
                    else:
                        violation_source_counts[source] = 1
                
                most_common_source = max(violation_source_counts.items(), key=lambda x: x[1])[0]
                
                f.write(f"Most common source of violations: {most_common_source}\n\n")
                
                # Specific recommendations based on source
                if most_common_source == "Scheduler":
                    f.write("Recommendations:\n")
                    f.write("- Review scheduler priority assignments\n")
                    f.write("- Consider using a real-time scheduler\n")
                    f.write("- Verify that no lower-priority tasks are causing scheduler interference\n")
                elif most_common_source == "Interrupt":
                    f.write("Recommendations:\n")
                    f.write("- Review interrupt handling mechanisms\n")
                    f.write("- Consider deferring non-critical interrupts\n")
                    f.write("- Disable interrupts during critical timing sections\n")
                elif most_common_source == "Cache":
                    f.write("Recommendations:\n")
                    f.write("- Optimize memory access patterns\n")
                    f.write("- Consider cache locking for critical code\n")
                    f.write("- Implement cache warming before critical operations\n")
                elif most_common_source == "CPUContention":
                    f.write("Recommendations:\n")
                    f.write("- Reduce CPU load during control loop execution\n")
                    f.write("- Dedicate a CPU core to the control task\n")
                    f.write("- Optimize background tasks to reduce CPU contention\n")
                elif most_common_source == "IOWait":
                    f.write("Recommendations:\n")
                    f.write("- Eliminate blocking I/O operations from the control loop\n")
                    f.write("- Use asynchronous I/O or dedicated I/O threads\n")
                    f.write("- Buffer I/O operations outside of critical timing paths\n")
                elif most_common_source == "DMA":
                    f.write("Recommendations:\n")
                    f.write("- Optimize DMA transfers to avoid contention with control loop\n")
                    f.write("- Schedule DMA operations to occur during non-critical periods\n")
                else:
                    f.write("Recommendations:\n")
                    f.write("- Perform detailed analysis to identify specific jitter sources\n")
                    f.write("- Consider implementing jitter compensation mechanisms\n")
            else:
                f.write("Recommendations:\n")
                f.write("- Implement jitter compensation to stabilize control timing\n")
        else:
            f.write("No jitter threshold violations detected. The control loop is operating within\n")
            f.write("acceptable timing parameters.\n\n")
            f.write("For further optimization, consider:\n")
            f.write("- Periodic jitter analysis to detect timing degradation\n")
            f.write("- Implementing predictive jitter compensation if needed\n")
    
    print(f"Saved summary report to {report_file}")
    return report_file

def main():
    """Main function."""
    args = parse_args()
    
    # Load jitter data
    data = load_jitter_data(args.jitter_file)
    
    # Determine which visualizations to generate
    if args.all:
        args.time_series = args.histogram = args.heatmap = args.fft = args.boxplot = True
        args.source_analysis = args.summary = True
    
    # If no specific visualization is requested, generate time series and summary
    if not (args.time_series or args.histogram or args.heatmap or args.fft or 
            args.boxplot or args.source_analysis or args.summary):
        args.time_series = args.summary = True
    
    # Create output directory
    if not os.path.exists(args.output_dir):
        os.makedirs(args.output_dir)
    
    # Generate requested visualizations
    if args.time_series:
        time_series_visualization(data, args.output_dir, args.title, args.show, args.format)
    
    if args.histogram:
        histogram_visualization(data, args.output_dir, args.title, args.show, args.format)
    
    if args.heatmap:
        heatmap_visualization(data, args.output_dir, args.title, args.show, args.format)
    
    if args.fft:
        fft_visualization(data, args.output_dir, args.title, args.show, args.format)
    
    if args.boxplot:
        boxplot_visualization(data, args.output_dir, args.title, args.show, args.format)
    
    if args.source_analysis:
        source_analysis_visualization(data, args.output_dir, args.title, args.show, args.format)
    
    if args.summary:
        report_file = generate_summary_report(data, args.output_dir)
        print(f"Generated summary report: {report_file}")
    
    print("Visualization generation complete.")

if __name__ == '__main__':
    main()