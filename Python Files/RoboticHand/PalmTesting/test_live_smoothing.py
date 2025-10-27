"""
Test script for live smoothing functions in the Hand class.
Demonstrates real-time data smoothing with state preservation between calls.
"""

import numpy as np
import matplotlib.pyplot as plt
from handDebug import Hand
import time

def simulate_live_data_stream():
    """Simulate live incoming sensor data with noise"""
    
    # Create Hand instance
    hand = Hand(100)  # 100 Hz sample rate
    
    print("=== LIVE SMOOTHING FUNCTIONS TEST ===")
    print(f"Initial settings: Beta={hand.madgBeta:.3f}, Alpha={hand.smoothAlpha:.3f}, Method='{hand.smoothingFunction}'")
    
    # Simulate live data parameters
    t = 0
    dt = 0.01  # 100 Hz sampling
    total_time = 5.0
    num_samples = int(total_time / dt)
    
    # Storage for results
    times = []
    raw_data = []
    smoothed_ema = []
    smoothed_kalman = []
    smoothed_savgol = []
    smoothed_gaussian = []
    smoothed_median = []
    
    print(f"\nSimulating {num_samples} samples at {1/dt:.0f} Hz for {total_time} seconds...")
    
    # Test different alpha values for different methods
    alpha_test = 0.15
    
    # Reset smoothing state to start fresh
    hand.reset_live_smoothing()
    
    # Simulate live data stream
    for i in range(num_samples):
        # Generate noisy sine wave data (simulating Euler angles)
        clean_signal = np.array([
            0.5 * np.sin(2 * np.pi * t),           # Roll
            0.3 * np.cos(2 * np.pi * t * 1.5),     # Pitch
            0.2 * np.sin(2 * np.pi * t * 0.5)      # Yaw
        ])
        
        # Add noise and occasional spikes
        noise = np.random.normal(0, 0.1, 3)
        spike = np.zeros(3)
        if np.random.random() < 0.02:  # 2% chance of spike
            spike = np.random.choice([-1, 1], 3) * np.random.uniform(0.5, 1.5, 3)
        
        noisy_data = clean_signal + noise + spike
        
        # Apply all smoothing methods to the same live data
        smooth_ema = hand.smooth_live_ema(noisy_data, alpha_test)
        smooth_kalman = hand.smooth_live_kalman(noisy_data, alpha_test)
        smooth_savgol = hand.smooth_live_savgol(noisy_data, alpha_test)
        smooth_gaussian = hand.smooth_live_gaussian(noisy_data, alpha_test)
        smooth_median = hand.smooth_live_median(noisy_data, alpha_test)
        
        # Store results
        times.append(t)
        raw_data.append(noisy_data.copy())
        smoothed_ema.append(smooth_ema.copy())
        smoothed_kalman.append(smooth_kalman.copy())
        smoothed_savgol.append(smooth_savgol.copy())
        smoothed_gaussian.append(smooth_gaussian.copy())
        smoothed_median.append(smooth_median.copy())
        
        t += dt
    
    # Convert to numpy arrays
    times = np.array(times)
    raw_data = np.array(raw_data)
    smoothed_ema = np.array(smoothed_ema)
    smoothed_kalman = np.array(smoothed_kalman)
    smoothed_savgol = np.array(smoothed_savgol)
    smoothed_gaussian = np.array(smoothed_gaussian)
    smoothed_median = np.array(smoothed_median)
    
    print(f"Completed simulation: {len(times)} samples processed")
    
    # Plot results
    fig, axes = plt.subplots(3, 2, figsize=(15, 12))
    
    angle_names = ['Roll', 'Pitch', 'Yaw']
    method_data = [
        ('EMA', smoothed_ema),
        ('Kalman', smoothed_kalman),
        ('Savitzky-Golay', smoothed_savgol),
        ('Gaussian', smoothed_gaussian),
        ('Median', smoothed_median)
    ]
    
    colors = ['red', 'blue', 'green', 'orange', 'purple']
    
    # Plot each Euler angle
    for angle_idx in range(3):
        ax = axes[angle_idx, 0]
        
        # Plot raw data
        ax.plot(times, raw_data[:, angle_idx], 'gray', linewidth=0.5, alpha=0.6, label='Raw Data')
        
        # Plot each smoothing method
        for i, (method_name, method_data_array) in enumerate(method_data):
            ax.plot(times, method_data_array[:, angle_idx], colors[i], 
                   linewidth=1.5, alpha=0.8, label=method_name)
        
        ax.set_title(f'{angle_names[angle_idx]} Angle - Live Smoothing Comparison')
        ax.set_xlabel('Time (s)')
        ax.set_ylabel('Angle (rad)')
        ax.legend()
        ax.grid(True, alpha=0.3)
    
    # Performance comparison (standard deviation from trend)
    ax_perf = axes[0, 1]
    ax_stats = axes[1, 1] 
    ax_latency = axes[2, 1]
    
    # Calculate performance metrics
    method_names = [name for name, _ in method_data]
    std_devs = []
    mean_values = []
    
    for method_name, method_data_array in method_data:
        # Calculate std dev for each angle and take average
        angle_stds = [np.std(method_data_array[:, i]) for i in range(3)]
        avg_std = np.mean(angle_stds)
        std_devs.append(avg_std)
        
        # Calculate mean absolute values
        angle_means = [np.mean(np.abs(method_data_array[:, i])) for i in range(3)]
        avg_mean = np.mean(angle_means)
        mean_values.append(avg_mean)
    
    # Plot standard deviation comparison
    bars1 = ax_perf.bar(method_names, std_devs, color=colors, alpha=0.7)
    ax_perf.set_title('Smoothing Performance (Lower = Better)')
    ax_perf.set_ylabel('Average Standard Deviation')
    ax_perf.tick_params(axis='x', rotation=45)
    ax_perf.grid(True, alpha=0.3)
    
    # Add values on bars
    for bar, value in zip(bars1, std_devs):
        height = bar.get_height()
        ax_perf.text(bar.get_x() + bar.get_width()/2., height + 0.001,
                    f'{value:.3f}', ha='center', va='bottom', fontsize=9)
    
    # Plot mean values comparison  
    bars2 = ax_stats.bar(method_names, mean_values, color=colors, alpha=0.7)
    ax_stats.set_title('Average Signal Magnitude')
    ax_stats.set_ylabel('Mean Absolute Value')
    ax_stats.tick_params(axis='x', rotation=45)
    ax_stats.grid(True, alpha=0.3)
    
    for bar, value in zip(bars2, mean_values):
        height = bar.get_height()
        ax_stats.text(bar.get_x() + bar.get_width()/2., height + 0.005,
                     f'{value:.3f}', ha='center', va='bottom', fontsize=9)
    
    # Simulate latency test (time to process single data point)
    latencies = []
    test_data = np.random.randn(3)
    
    print("\nTesting processing latency...")
    for method_name, _ in method_data:
        if method_name == 'EMA':
            start_time = time.perf_counter()
            for _ in range(1000):
                hand.smooth_live_ema(test_data, alpha_test)
            end_time = time.perf_counter()
        elif method_name == 'Kalman':
            start_time = time.perf_counter()
            for _ in range(1000):
                hand.smooth_live_kalman(test_data, alpha_test)
            end_time = time.perf_counter()
        elif method_name == 'Savitzky-Golay':
            start_time = time.perf_counter()
            for _ in range(1000):
                hand.smooth_live_savgol(test_data, alpha_test)
            end_time = time.perf_counter()
        elif method_name == 'Gaussian':
            start_time = time.perf_counter()
            for _ in range(1000):
                hand.smooth_live_gaussian(test_data, alpha_test)
            end_time = time.perf_counter()
        elif method_name == 'Median':
            start_time = time.perf_counter()
            for _ in range(1000):
                hand.smooth_live_median(test_data, alpha_test)
            end_time = time.perf_counter()
        
        avg_latency = (end_time - start_time) / 1000 * 1e6  # microseconds
        latencies.append(avg_latency)
    
    bars3 = ax_latency.bar(method_names, latencies, color=colors, alpha=0.7)
    ax_latency.set_title('Processing Latency (Lower = Better)')
    ax_latency.set_ylabel('Time per Sample (μs)')
    ax_latency.tick_params(axis='x', rotation=45)
    ax_latency.grid(True, alpha=0.3)
    
    for bar, value in zip(bars3, latencies):
        height = bar.get_height()
        ax_latency.text(bar.get_x() + bar.get_width()/2., height + max(latencies)*0.01,
                       f'{value:.1f}μs', ha='center', va='bottom', fontsize=9)
    
    plt.tight_layout()
    plt.suptitle(f'Live Smoothing Functions Test (α={alpha_test})', 
                 fontsize=16, fontweight='bold', y=0.98)
    plt.subplots_adjust(top=0.93)
    
    # Save plot
    plt.savefig('live_smoothing_test.png', dpi=300, bbox_inches='tight')
    print(f"Results saved as 'live_smoothing_test.png'")
    
    plt.show()
    
    return times, raw_data, {name: data for name, data in method_data}

def test_apply_live_smoothing():
    """Test the apply_live_smoothing function with different settings"""
    
    print("\n=== TESTING apply_live_smoothing() FUNCTION ===")
    
    hand = Hand(100)
    
    # Test current settings functionality
    hand.smoothAlpha = 0.2
    hand.smoothingFunction = 'kalman'
    hand.reset_live_smoothing()
    
    print(f"Current settings: Alpha={hand.smoothAlpha}, Method='{hand.smoothingFunction}'")
    
    # Generate test data stream
    test_results = []
    
    for i in range(10):
        # Generate sample data point
        data_point = np.random.randn(3)
        
        # Apply smoothing using current class settings
        smoothed = hand.apply_live_smoothing(data_point)
        
        test_results.append({
            'raw': data_point,
            'smoothed': smoothed,
            'iteration': i
        })
        
        print(f"Sample {i+1}: Raw={data_point} -> Smoothed={smoothed}")
    
    print(f"\nSuccessfully processed {len(test_results)} samples using apply_live_smoothing()")
    
    # Test method switching
    print(f"\n=== TESTING METHOD SWITCHING ===")
    hand.reset_live_smoothing()
    
    methods_to_test = ['ema', 'kalman', 'gaussian', 'median']
    sample_data = np.array([1.0, 0.5, -0.3])
    
    for method in methods_to_test:
        hand.smoothingFunction = method
        result = hand.apply_live_smoothing(sample_data)
        print(f"Method '{method}': {sample_data} -> {result}")

def demonstrate_state_persistence():
    """Demonstrate that smoothing state persists between function calls"""
    
    print(f"\n=== DEMONSTRATING STATE PERSISTENCE ===")
    
    hand = Hand(100)
    hand.reset_live_smoothing()
    
    # Test EMA state persistence
    print("Testing EMA state persistence:")
    test_sequence = [1.0, 2.0, 3.0, 4.0, 5.0]
    alpha = 0.3
    
    for i, value in enumerate(test_sequence):
        data_point = np.array([value])
        smoothed = hand.smooth_live_ema(data_point, alpha)
        print(f"  Input: {value:.1f} -> Smoothed: {smoothed[0]:.3f}")
    
    # Reset and test that state is cleared
    print("\nAfter reset:")
    hand.reset_live_smoothing()
    
    for i, value in enumerate(test_sequence[:2]):  # Just first two values
        data_point = np.array([value])
        smoothed = hand.smooth_live_ema(data_point, alpha)
        print(f"  Input: {value:.1f} -> Smoothed: {smoothed[0]:.3f}")

if __name__ == "__main__":
    # Run all tests
    times, raw_data, smoothed_data = simulate_live_data_stream()
    test_apply_live_smoothing()
    demonstrate_state_persistence()
    
    print(f"\n=== USAGE SUMMARY ===")
    print("Live smoothing functions for real-time data:")
    print("• hand.smooth_live_ema(new_data, alpha)")
    print("• hand.smooth_live_kalman(new_data, alpha)")
    print("• hand.smooth_live_savgol(new_data, alpha)")
    print("• hand.smooth_live_gaussian(new_data, alpha)")
    print("• hand.smooth_live_median(new_data, alpha)")
    print("• hand.apply_live_smoothing(new_data)  # Uses current class settings")
    print("• hand.reset_live_smoothing()  # Clear all internal state")
    print("\nThese functions maintain internal state for streaming data processing!")