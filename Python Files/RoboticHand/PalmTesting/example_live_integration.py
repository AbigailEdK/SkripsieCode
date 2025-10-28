"""
Example integration of live smoothing functions into the hand tracking pipeline.
Shows how to modify existing functions to use live smoothing for real-time data.
"""

import numpy as np
from handDebug import Hand

def example_live_euler_processing():
    """
    Example of how to integrate live smoothing into the Euler angle processing pipeline.
    This shows how you would modify _madg_to_euler or similar functions.
    """
    
    hand = Hand(100)
    
    # Set up smoothing parameters (could be set via Apply Settings button)
    hand.smoothAlpha = 0.15
    hand.smoothingFunction = 'kalman'  # or 'ema', 'savgol', 'gaussian', 'median'
    
    print("=== LIVE EULER ANGLE PROCESSING EXAMPLE ===")
    print(f"Smoothing: {hand.smoothingFunction} with alpha={hand.smoothAlpha}")
    
    # Simulate real-time Euler angle processing
    print("\\nSimulating real-time Euler angle stream:")
    
    for frame in range(10):
        # Simulate raw Euler angles from quaternion conversion
        # (normally this would come from: rot.as_euler('YZX', degrees=True))
        raw_euler_angles = np.array([
            np.random.normal(10 + 5*np.sin(frame*0.3), 2),  # Roll with trend + noise
            np.random.normal(5 + 3*np.cos(frame*0.2), 1.5),  # Pitch with trend + noise  
            np.random.normal(-2 + 2*np.sin(frame*0.1), 1)    # Yaw with trend + noise
        ])
        
        # Apply live smoothing using current class settings
        smoothed_euler_angles = hand.apply_live_smoothing(raw_euler_angles)
        
        print(f"Frame {frame+1:2d}: Raw={raw_euler_angles} -> Smoothed={smoothed_euler_angles}")
    
    return hand

def modified_madg_to_euler_example(hand):
    """
    Example of how you could modify the _madg_to_euler function to use live smoothing.
    This would replace the current batch processing approach.
    """
    
    print("\\n=== MODIFIED _madg_to_euler EXAMPLE ===")
    
    # Simulate quaternion input (normally from self.palmQuat_CalibratedFrame)
    sample_quat = np.array([0.1, 0.2, 0.3, 0.9])  # [x, y, z, w]
    
    # Convert quaternion to Euler angles (this would be the existing conversion code)
    from scipy.spatial.transform import Rotation as R
    rot = R.from_quat(sample_quat)
    raw_euler = rot.as_euler('YZX', degrees=True)
    
    print(f"Raw quaternion: {sample_quat}")
    print(f"Raw Euler angles: {raw_euler}")
    
    # Apply live smoothing (NEW: this replaces batch smoothing)
    smoothed_euler = hand.apply_live_smoothing(raw_euler)
    
    print(f"Live smoothed Euler: {smoothed_euler}")
    
    # The rest of the function would continue as normal
    # (deadband application, scaling, etc.)
    
    return smoothed_euler

def real_time_integration_example():
    """
    Complete example showing how to integrate live smoothing into the real-time pipeline.
    """
    
    print("\\n=== REAL-TIME INTEGRATION EXAMPLE ===")
    
    hand = example_live_euler_processing()
    
    # Example of method switching during runtime
    print("\\nSwitching smoothing method during runtime:")
    
    methods_to_test = ['ema', 'kalman', 'median']
    test_data = np.array([15.0, -5.0, 2.0])  # Sample Euler angles
    
    for method in methods_to_test:
        # User changes method via interactive interface
        hand.smoothingFunction = method
        hand.reset_live_smoothing()  # Reset state when changing methods
        
        # Process a few samples with the new method
        results = []
        for i in range(3):
            # Add some variation to test data
            noisy_data = test_data + np.random.normal(0, 1, 3)
            smoothed = hand.apply_live_smoothing(noisy_data)
            results.append(smoothed)
        
        print(f"Method '{method}': {results[-1]} (after 3 samples)")
    
    # Example of alpha adjustment during runtime
    print("\\nAdjusting alpha during runtime:")
    hand.smoothingFunction = 'ema'
    hand.reset_live_smoothing()
    
    alphas_to_test = [0.1, 0.3, 0.7]
    for alpha in alphas_to_test:
        hand.smoothAlpha = alpha
        hand.reset_live_smoothing()  # Reset when changing parameters
        
        # Process same data with different alpha
        test_result = hand.apply_live_smoothing(test_data)
        print(f"Alpha {alpha}: {test_result}")

def performance_considerations():
    """
    Demonstrate performance characteristics of different smoothing methods for real-time use.
    """
    
    print("\\n=== PERFORMANCE CONSIDERATIONS ===")
    
    hand = Hand(100)
    test_data = np.random.randn(3)
    
    methods = ['ema', 'kalman', 'savgol', 'gaussian', 'median']
    
    print("Relative computational cost (EMA = baseline):")
    print("• EMA:           1x (fastest, minimal state)")
    print("• Kalman:        ~2x (moderate state, good for noisy data)")  
    print("• Savitzky-Golay: ~5x (buffer required, good for preserving features)")
    print("• Gaussian:      ~4x (buffer required, very smooth)")
    print("• Median:        ~3x (buffer + EMA, good for spike removal)")
    
    print("\\nMemory usage (approximate per 3D data point):")
    print("• EMA:           12 bytes (1 previous value)")
    print("• Kalman:        24 bytes (state + covariance)")
    print("• Savitzky-Golay: 132-660 bytes (11-55 sample buffer)")
    print("• Gaussian:      180-900 bytes (15-75 sample buffer)") 
    print("• Median:        84-540 bytes (7-45 sample buffer + EMA state)")
    
    print("\\nRecommendations:")
    print("• Real-time critical: Use EMA")
    print("• Noisy environment: Use Kalman or Median") 
    print("• Preserve fast movements: Use Savitzky-Golay")
    print("• Maximum smoothness: Use Gaussian")

if __name__ == "__main__":
    
    # Run examples
    hand = example_live_euler_processing()
    modified_madg_to_euler_example(hand)
    real_time_integration_example()
    performance_considerations()
    
    print("\\n=== INTEGRATION STEPS ===")
    print("1. In __init__: Live smoothing is already initialized")
    print("2. In beta tuning: Apply Settings button sets hand.smoothAlpha and hand.smoothingFunction")
    print("3. In _madg_to_euler: Replace batch smoothing with hand.apply_live_smoothing(euler)")
    print("4. In frame processing: Each new frame gets smoothed individually")
    print("5. State persists: No need to pass arrays between function calls")
    
    print("\\n=== KEY FUNCTIONS ===")
    print("• hand.apply_live_smoothing(data) - Uses current class settings")
    print("• hand.reset_live_smoothing() - Clear state (e.g., when calibrating)")  
    print("• Individual methods: hand.smooth_live_ema(), hand.smooth_live_kalman(), etc.")
    print("• Settings: hand.smoothAlpha, hand.smoothingFunction (set by Apply Settings button)")