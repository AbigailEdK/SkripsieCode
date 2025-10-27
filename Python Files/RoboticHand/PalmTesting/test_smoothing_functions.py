"""
Test script to demonstrate the new smoothing functions in the Hand class.
Shows how to use each smoothing method and the apply_current_smoothing functionality.
"""

import numpy as np
import matplotlib.pyplot as plt
from handDebug import Hand

def generate_test_data():
    """Generate noisy test data for smoothing demonstration"""
    t = np.linspace(0, 4*np.pi, 200)
    
    # Create a signal with multiple frequency components and noise
    clean_signal = (np.sin(t) + 0.5*np.sin(3*t) + 0.3*np.sin(7*t))
    
    # Add noise and some spikes
    noise = np.random.normal(0, 0.2, len(t))
    spikes = np.zeros_like(t)
    spike_indices = np.random.choice(len(t), size=10, replace=False)
    spikes[spike_indices] = np.random.choice([-1, 1], size=10) * np.random.uniform(1, 3, 10)
    
    noisy_signal = clean_signal + noise + spikes
    
    return t, clean_signal, noisy_signal

def test_smoothing_functions():
    """Test all smoothing functions with sample data"""
    
    # Create Hand instance
    hand = Hand(100)  # 100 Hz sample rate
    
    print("=== TESTING SMOOTHING FUNCTIONS ===")
    print(f"Initial settings: Beta={hand.madgBeta:.3f}, Alpha={hand.smoothAlpha:.3f}, Method={hand.smoothingFunction}")
    
    # Generate test data
    t, clean_signal, noisy_signal = generate_test_data()
    
    # Test parameters
    alpha = 0.15
    
    print(f"\nTesting smoothing methods with alpha={alpha}")
    
    # Apply all smoothing methods
    smoothed_ema = hand.smooth_ema(noisy_signal, alpha)
    smoothed_kalman = hand.smooth_kalman(noisy_signal, alpha)
    smoothed_savgol = hand.smooth_savgol(noisy_signal, alpha)
    smoothed_gaussian = hand.smooth_gaussian(noisy_signal, alpha)
    smoothed_median = hand.smooth_median(noisy_signal, alpha)
    
    # Test the apply_smoothing function
    smoothed_via_apply = hand.apply_smoothing(noisy_signal, method='ema', alpha=alpha)
    
    # Verify that apply_smoothing works correctly
    ema_match = np.allclose(smoothed_ema, smoothed_via_apply)
    print(f"apply_smoothing EMA matches direct EMA: {ema_match}")
    
    # Test current smoothing settings
    hand.smoothAlpha = 0.2
    hand.smoothingFunction = 'kalman'
    smoothed_current = hand.apply_current_smoothing(noisy_signal)
    manual_kalman = hand.smooth_kalman(noisy_signal, 0.2)
    current_match = np.allclose(smoothed_current, manual_kalman)
    print(f"apply_current_smoothing matches manual kalman: {current_match}")
    
    # Create visualization
    fig, axes = plt.subplots(2, 3, figsize=(15, 10))
    axes = axes.flatten()
    
    methods = ['EMA', 'Kalman', 'Savitzky-Golay', 'Gaussian', 'Median']
    smoothed_signals = [smoothed_ema, smoothed_kalman, smoothed_savgol, 
                       smoothed_gaussian, smoothed_median]
    
    for i, (method, smoothed) in enumerate(zip(methods, smoothed_signals)):
        axes[i].plot(t, clean_signal, 'g-', linewidth=2, alpha=0.8, label='Original Clean')
        axes[i].plot(t, noisy_signal, 'r-', linewidth=1, alpha=0.5, label='Noisy')
        axes[i].plot(t, smoothed, 'b-', linewidth=2, label=f'{method} Smoothed')
        axes[i].set_title(f'{method} Smoothing (α={alpha})')
        axes[i].set_xlabel('Time')
        axes[i].set_ylabel('Amplitude')
        axes[i].legend()
        axes[i].grid(True, alpha=0.3)
        
        # Calculate and display RMSE
        rmse = np.sqrt(np.mean((clean_signal - smoothed)**2))
        axes[i].text(0.02, 0.98, f'RMSE: {rmse:.3f}', transform=axes[i].transAxes,
                    verticalalignment='top', bbox=dict(boxstyle='round', facecolor='white', alpha=0.8))
    
    # Last subplot shows all methods together
    axes[5].plot(t, clean_signal, 'g-', linewidth=3, alpha=0.8, label='Original Clean')
    axes[5].plot(t, noisy_signal, 'gray', linewidth=1, alpha=0.3, label='Noisy')
    
    colors = ['red', 'blue', 'orange', 'purple', 'brown']
    for method, smoothed, color in zip(methods, smoothed_signals, colors):
        axes[5].plot(t, smoothed, color=color, linewidth=1.5, alpha=0.8, label=method)
    
    axes[5].set_title('All Smoothing Methods Comparison')
    axes[5].set_xlabel('Time')
    axes[5].set_ylabel('Amplitude')
    axes[5].legend()
    axes[5].grid(True, alpha=0.3)
    
    plt.tight_layout()
    plt.suptitle('Hand Class Smoothing Functions Test', fontsize=16, fontweight='bold', y=0.98)
    plt.subplots_adjust(top=0.93)
    
    # Save the plot
    plt.savefig('smoothing_functions_test.png', dpi=300, bbox_inches='tight')
    print(f"\nVisualization saved as 'smoothing_functions_test.png'")
    
    plt.show()
    
    # Test 2D data (like Euler angles)
    print(f"\n=== TESTING 2D DATA (EULER ANGLES) ===")
    
    # Generate 3D Euler angle data (roll, pitch, yaw)
    euler_clean = np.column_stack([
        0.5 * np.sin(t),      # Roll
        0.3 * np.cos(2*t),    # Pitch  
        0.2 * np.sin(0.5*t)   # Yaw
    ])
    
    # Add noise to each angle
    euler_noise = np.random.normal(0, 0.1, euler_clean.shape)
    euler_noisy = euler_clean + euler_noise
    
    # Test smoothing on 2D data
    euler_smoothed_ema = hand.smooth_ema(euler_noisy, alpha=0.2)
    euler_smoothed_kalman = hand.smooth_kalman(euler_noisy, alpha=0.2)
    
    # Verify shapes
    print(f"Original Euler shape: {euler_noisy.shape}")
    print(f"EMA smoothed shape: {euler_smoothed_ema.shape}")
    print(f"Kalman smoothed shape: {euler_smoothed_kalman.shape}")
    
    # Test the _smooth_euler_angles function (in-place modification)
    euler_test = euler_noisy.copy()
    hand._smooth_euler_angles(euler_test, alpha=0.2)
    
    # Check if it matches the EMA method
    ema_matches_old = np.allclose(euler_test, euler_smoothed_ema)
    print(f"_smooth_euler_angles matches new EMA method: {ema_matches_old}")
    
    print(f"\n=== FUNCTION AVAILABILITY ===")
    smoothing_methods = ['ema', 'kalman', 'savgol', 'gaussian', 'median']
    for method in smoothing_methods:
        try:
            test_result = hand.apply_smoothing(noisy_signal[:10], method=method, alpha=0.1)
            print(f"✓ {method}: Available")
        except Exception as e:
            print(f"✗ {method}: Error - {e}")
    
    print(f"\n=== USAGE EXAMPLES ===")
    print("# Individual smoothing methods:")
    print("smoothed = hand.smooth_ema(data, alpha=0.1)")
    print("smoothed = hand.smooth_kalman(data, alpha=0.1)")
    print("smoothed = hand.smooth_savgol(data, alpha=0.1)")
    print("smoothed = hand.smooth_gaussian(data, alpha=0.1)")
    print("smoothed = hand.smooth_median(data, alpha=0.1)")
    print()
    print("# Using apply_smoothing:")
    print("smoothed = hand.apply_smoothing(data, method='kalman', alpha=0.1)")
    print()
    print("# Using current class settings (from Apply Settings button):")
    print("smoothed = hand.apply_current_smoothing(data)")
    print()
    print("# For Euler angles (in-place modification):")
    print("hand._smooth_euler_angles(euler_data, alpha=0.1)")

if __name__ == "__main__":
    test_smoothing_functions()