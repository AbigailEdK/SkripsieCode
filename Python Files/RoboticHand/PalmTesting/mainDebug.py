"""
Live Simulation Debug Module
============================

This module provides live robotic hand simulation with optional data recording and analysis.

Key Features:
- Live PyBullet simulation with Bluetooth sensor data
- Optional recording of raw vs smoothed sensor data and Euler angles
- Comprehensive plotting and analysis of recorded data
- Multiple visualization modes (cube animation, sensor graphs, simulation)

Recording Capability (liveSimulation mode with recordLive=True):
- Raw sensor data (39 channels: palm + 5 finger IMUs)  
- Smoothed sensor data (after raw data smoothing)
- Raw Euler angles (from quaternion processing)
- Smoothed Euler angles (after quaternion smoothing)

Plotting Functions:
- plot_live_simulation_data(): Comprehensive analysis plots
- Raw vs smoothed comparisons for all sensor channels
- Accelerometer-derived vs quaternion-derived angle comparison
- Statistical analysis of smoothing effectiveness

Usage:
    Set mode = 'liveSimulation' for live simulation with recording
    Set mode = 'plotLiveData' to analyze previously recorded data
"""

from handPipelineDebug import run_calibration, load_calibration_from_csv
import asyncio
import time
import pybullet as p
import pybullet_data
import os
from bluetoothUtilsDebug import connect_ble, disconnect_ble, get_full_hand_frame_async, send_command
from handDebug import Hand
import numpy as np
import collections

# -------------------------
# PyBullet setup
# -------------------------

urdf_dir = r"H:\Y4 S2\Skripsie\SkripsieCode\TestRig\Python\GeorgeControl"
# urdf_dir = r"/Users/abigail/Desktop/Skripsie Code/TestRig/Python/GeorgeControl"
urdf_path = os.path.join(urdf_dir, "GeorgeHands.urdf")
debug = True
samplesToTake = 5

def set_hand_joint_angles(angles_dict, robot):
    if angles_dict is None or not p.isConnected():
        return
    
    for joint_index, angle in angles_dict.items():
        try:
            p.setJointMotorControl2( # sends a command to the PyBullet motor at each joint:
                bodyUniqueId=robot,
                jointIndex=joint_index, 
                controlMode=p.POSITION_CONTROL, # move the joint to a specific angle 
                targetPosition=angle, # the desired rotation
                force=5.0 # maximum torque the motor can apply to reach the target
            )
        except Exception as e:
            # If PyBullet connection is lost, skip joint control
            break

async def animate_quaternion_cube(hand, update_interval=0.001):
    """
    Create a real-time animated cube with quaternion and accelerometer data plots.
    
    Args:
        hand: Instance of Hand class with palmQuat_WorldFrame or palmQuat_CalibratedFrame
        update_interval: Time between animation updates in seconds
    """
    
    # Import matplotlib components within the function
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d import Axes3D
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    from scipy.spatial.transform import Rotation as R
    
    def plot_animated_cube(ax, rotation_matrix, origin=[0, 0, 0], scale=1.0):
        """Plot a single cube with red top face and blue bottom face"""
        ax.clear()  # Clear previous frame
        
        origin = np.array(origin)
        cube_size = scale * 0.5
        
        # Define cube vertices in local coordinate system
        local_vertices = np.array([
            [-cube_size, -cube_size, -cube_size],  # 0: bottom-left-back
            [cube_size, -cube_size, -cube_size],   # 1: bottom-right-back
            [cube_size, cube_size, -cube_size],    # 2: bottom-right-front
            [-cube_size, cube_size, -cube_size],   # 3: bottom-left-front
            [-cube_size, -cube_size, cube_size],   # 4: top-left-back
            [cube_size, -cube_size, cube_size],    # 5: top-right-back
            [cube_size, cube_size, cube_size],     # 6: top-right-front
            [-cube_size, cube_size, cube_size]     # 7: top-left-front
        ])
        
        # Transform vertices by rotation matrix and translate to origin
        world_vertices = np.array([origin + rotation_matrix @ vertex for vertex in local_vertices])
        
        # Define faces
        faces = [
            [world_vertices[4], world_vertices[5], world_vertices[6], world_vertices[7]],  # Top face (red)
            [world_vertices[0], world_vertices[3], world_vertices[2], world_vertices[1]],  # Bottom face (blue)
            [world_vertices[1], world_vertices[2], world_vertices[6], world_vertices[5]],  # Right face
            [world_vertices[0], world_vertices[4], world_vertices[7], world_vertices[3]],  # Left face
            [world_vertices[2], world_vertices[3], world_vertices[7], world_vertices[6]],  # Front face
            [world_vertices[0], world_vertices[1], world_vertices[5], world_vertices[4]]   # Back face
        ]
        
        # Define colors for each face
        face_colors = ['red', 'blue', 'lightgray', 'lightgray', 'lightgray', 'lightgray']
        
        # Create and add the solid faces
        for face, color in zip(faces, face_colors):
            poly3d = [[face[j] for j in range(len(face))]]
            alpha_val = 0.8 if color in ['red', 'blue'] else 0.3
            ax.add_collection3d(Poly3DCollection(poly3d, facecolors=color, alpha=alpha_val, edgecolors='black', linewidths=0.5))
        
        # Set axis properties
        ax.set_xlim([-1, 1])
        ax.set_ylim([-1, 1])
        ax.set_zlim([-1, 1])
        ax.set_xlabel('X')
        ax.set_ylabel('Y')
        ax.set_zlabel('Z')
        ax.set_title('Real-time Hand Orientation\n(Red=Top, Blue=Bottom)', fontweight='bold')

    # Set up the figure with subplots for cube and data plots
    fig = plt.figure(figsize=(18, 14))
    
    # Create subplot layout: 5x3 grid
    # Row 1: 3D cube (spans 2 columns), Accelerometer data
    # Row 2: Roll, Pitch, Yaw plots  
    # Row 3: Gyroscope X, Y, Z plots
    # Row 4: Magnetometer X, Y, Z plots
    ax_cube = fig.add_subplot(4, 3, (1, 2), projection='3d')
    ax_accel = fig.add_subplot(4, 3, 3)
    ax_roll = fig.add_subplot(4, 3, 4)
    ax_pitch = fig.add_subplot(4, 3, 5) 
    ax_yaw = fig.add_subplot(4, 3, 6)
    ax_gyro_x = fig.add_subplot(4, 3, 7)
    ax_gyro_y = fig.add_subplot(4, 3, 8)
    ax_gyro_z = fig.add_subplot(4, 3, 9)
    ax_mag_x = fig.add_subplot(4, 3, 10)
    ax_mag_y = fig.add_subplot(4, 3, 11)
    ax_mag_z = fig.add_subplot(4, 3, 12)
    
    plt.ion()  # Enable interactive mode
    plt.show(block=False)  # Show window but don't block
    
    # Data storage for plots (keep last N seconds of data)
    max_data_points = 500  # About 10 seconds at 50Hz
    time_data = collections.deque(maxlen=max_data_points)
    
    # Quaternion Euler angles
    roll_data = collections.deque(maxlen=max_data_points)
    pitch_data = collections.deque(maxlen=max_data_points)
    yaw_data = collections.deque(maxlen=max_data_points)
    
    # Accelerometer data
    accel_x_data = collections.deque(maxlen=max_data_points)
    accel_y_data = collections.deque(maxlen=max_data_points)
    accel_z_data = collections.deque(maxlen=max_data_points)
    
    # Accelerometer-derived angles
    accel_roll_data = collections.deque(maxlen=max_data_points)
    accel_pitch_data = collections.deque(maxlen=max_data_points)
    
    # Gyroscope data
    gyro_x_data = collections.deque(maxlen=max_data_points)
    gyro_y_data = collections.deque(maxlen=max_data_points)
    gyro_z_data = collections.deque(maxlen=max_data_points)
    
    # Magnetometer data
    mag_x_data = collections.deque(maxlen=max_data_points)
    mag_y_data = collections.deque(maxlen=max_data_points)
    mag_z_data = collections.deque(maxlen=max_data_points)
    
    # Initialize plot lines
    roll_line, = ax_roll.plot([], [], 'b-', linewidth=2, label='Quaternion Roll')
    accel_roll_line, = ax_roll.plot([], [], 'b--', linewidth=1, alpha=0.7, label='Accel Roll')
    
    pitch_line, = ax_pitch.plot([], [], 'g-', linewidth=2, label='Quaternion Pitch')
    accel_pitch_line, = ax_pitch.plot([], [], 'g--', linewidth=1, alpha=0.7, label='Accel Pitch')
    
    yaw_line, = ax_yaw.plot([], [], 'r-', linewidth=2, label='Quaternion Yaw')
    
    accel_x_line, = ax_accel.plot([], [], 'r-', linewidth=1, label='Accel X')
    accel_y_line, = ax_accel.plot([], [], 'g-', linewidth=1, label='Accel Y')
    accel_z_line, = ax_accel.plot([], [], 'b-', linewidth=1, label='Accel Z')
    
    # Gyroscope plot lines
    gyro_x_line, = ax_gyro_x.plot([], [], 'r-', linewidth=1, label='Gyro X')
    gyro_y_line, = ax_gyro_y.plot([], [], 'g-', linewidth=1, label='Gyro Y') 
    gyro_z_line, = ax_gyro_z.plot([], [], 'b-', linewidth=1, label='Gyro Z')
    
    # Magnetometer plot lines
    mag_x_line, = ax_mag_x.plot([], [], 'r-', linewidth=1, label='Mag X')
    mag_y_line, = ax_mag_y.plot([], [], 'g-', linewidth=1, label='Mag Y')
    mag_z_line, = ax_mag_z.plot([], [], 'b-', linewidth=1, label='Mag Z')
    
    # Configure axes
    for ax, title in [(ax_roll, 'Roll (X)'), (ax_pitch, 'Pitch (Y)'), (ax_yaw, 'Yaw (Z)')]:
        ax.set_title(title)
        ax.set_ylabel('Angle (degrees)')
        ax.set_xlabel('Time (s)')
        ax.grid(True, alpha=0.3)
        ax.legend()
        ax.set_ylim(-180, 180)
    
    ax_accel.set_title('Accelerometer Data')
    ax_accel.set_ylabel('Acceleration (g)')
    ax_accel.set_xlabel('Time (s)')
    ax_accel.grid(True, alpha=0.3)
    ax_accel.legend()
    ax_accel.set_ylim(-2, 2)
    
    # Configure gyroscope axes
    for ax, title in [(ax_gyro_x, 'Gyroscope X'), (ax_gyro_y, 'Gyroscope Y'), (ax_gyro_z, 'Gyroscope Z')]:
        ax.set_title(title)
        ax.set_ylabel('Angular Velocity (deg/s)')
        ax.set_xlabel('Time (s)')
        ax.grid(True, alpha=0.3)
        ax.legend()
        ax.set_ylim(-500, 500)  # Typical range for gyroscope data
    
    # Configure magnetometer axes
    for ax, title in [(ax_mag_x, 'Magnetometer X'), (ax_mag_y, 'Magnetometer Y'), (ax_mag_z, 'Magnetometer Z')]:
        ax.set_title(title)
        ax.set_ylabel('Magnetic Field (µT)')
        ax.set_xlabel('Time (s)')
        ax.grid(True, alpha=0.3)
        ax.legend()
        ax.set_ylim(-100, 100)  # Typical range for magnetometer data
    
    plt.tight_layout()
    
    print("Ready for live data capture.")
    await asyncio.to_thread(input, "Press Enter to start...")  # non-blocking input
    await send_command("POLL")

    frame_times = collections.deque(maxlen=100)
    last_frame_time = None
    last_update_time = 0
    counter = 0
    start_time = time.perf_counter()

    try:
        while plt.fignum_exists(fig.number):  # Continue while window is open
            frame = await get_full_hand_frame_async()

            if frame is not None:
                counter += 1

                # > Measure incoming sample rate
                now = time.perf_counter()
                relative_time = now - start_time

                if last_frame_time is not None:
                    dt = now - last_frame_time
                    frame_times.append(dt)

                    # > Update sample rate estimate every 5 frames
                    if len(frame_times) > 5:
                        avg_dt = sum(frame_times) / len(frame_times)
                        smoothed_freq = 1.0 / avg_dt
                        hand.update_sample_rate(smoothed_freq)
                
                last_frame_time = now

                # Process the frame through hand object to update quaternions
                hand._process_packet(frame)
                
                # Extract raw sensor data
                P, fingers = hand._unwrap_packet(frame)
                palm_acc = P[:3]  # ax, ay, az
                palm_gyro = P[3:6]  # gx, gy, gz (in degrees/second)
                palm_mag = P[6:9]  # mx, my, mz
                
                # Calculate accelerometer-based angles
                ax, ay, az = palm_acc
                gx, gy, gz = palm_gyro
                mx, my, mz = palm_mag
                accel_roll = np.arctan2(ay, az) * 180 / np.pi
                accel_pitch = np.arctan2(-ax, np.sqrt(ay**2 + az**2)) * 180 / np.pi

                # Store data for plotting
                time_data.append(relative_time)
                accel_x_data.append(ax)
                accel_y_data.append(ay)
                accel_z_data.append(az)
                accel_roll_data.append(accel_roll)
                accel_pitch_data.append(accel_pitch)
                gyro_x_data.append(gx)
                gyro_y_data.append(gy)
                gyro_z_data.append(gz)
                mag_x_data.append(mx)
                mag_y_data.append(my)
                mag_z_data.append(mz)

                # Only update display at specified intervals to avoid overwhelming the GUI
                if now - last_update_time >= update_interval:
                    # > Process frame and get quaternion
                    if hasattr(hand, 'palmQuat_CalibratedFrame') and hand.calibrated:
                        current_quat = hand.palmQuat_CalibratedFrame.copy()
                    elif hasattr(hand, 'palmQuat_WorldFrame'):
                        current_quat = hand.palmQuat_WorldFrame.copy()
                    else:
                        # Default identity quaternion if no data available
                        current_quat = np.array([0, 0, 0, 1])
                    
                    # Convert quaternion to rotation matrix and Euler angles
                    try:
                        rot_matrix = R.from_quat(current_quat).as_matrix()
                        
                        # Convert to Euler angles (YZX order like in live_beta_tuning_analysis)
                        rotation = R.from_quat(current_quat)
                        euler_angles = rotation.as_euler('YZX', degrees=True)
                        yaw, pitch, roll = euler_angles
                        
                        # Store Euler angle data
                        roll_data.append(roll)
                        pitch_data.append(pitch)
                        yaw_data.append(yaw)
                        
                        # Plot the animated cube
                        plot_animated_cube(ax_cube, rot_matrix, scale=1.5)
                        
                        # Update data plots if we have enough data
                        if len(time_data) > 1:
                            time_array = np.array(time_data)
                            
                            # Define rolling window parameters
                            window_duration = 10.0  # Show last 10 seconds of data
                            current_time = time_array[-1]
                            window_start = current_time - window_duration
                            
                            # Update roll plot
                            roll_line.set_data(time_array, np.array(roll_data))
                            accel_roll_line.set_data(time_array, np.array(accel_roll_data))
                            ax_roll.set_xlim(window_start, current_time)
                            
                            # Update pitch plot  
                            pitch_line.set_data(time_array, np.array(pitch_data))
                            accel_pitch_line.set_data(time_array, np.array(accel_pitch_data))
                            ax_pitch.set_xlim(window_start, current_time)
                            
                            # Update yaw plot
                            yaw_line.set_data(time_array, np.array(yaw_data))
                            ax_yaw.set_xlim(window_start, current_time)
                            
                            # Update accelerometer plot
                            accel_x_line.set_data(time_array, np.array(accel_x_data))
                            accel_y_line.set_data(time_array, np.array(accel_y_data))
                            accel_z_line.set_data(time_array, np.array(accel_z_data))
                            ax_accel.set_xlim(window_start, current_time)
                            
                            # Update gyroscope plots
                            gyro_x_line.set_data(time_array, np.array(gyro_x_data))
                            ax_gyro_x.set_xlim(window_start, current_time)
                            
                            gyro_y_line.set_data(time_array, np.array(gyro_y_data))
                            ax_gyro_y.set_xlim(window_start, current_time)
                            
                            gyro_z_line.set_data(time_array, np.array(gyro_z_data))
                            ax_gyro_z.set_xlim(window_start, current_time)
                            
                            # Update magnetometer plots
                            mag_x_line.set_data(time_array, np.array(mag_x_data))
                            ax_mag_x.set_xlim(window_start, current_time)
                            
                            mag_y_line.set_data(time_array, np.array(mag_y_data))
                            ax_mag_y.set_xlim(window_start, current_time)
                            
                            mag_z_line.set_data(time_array, np.array(mag_z_data))
                            ax_mag_z.set_xlim(window_start, current_time)
                        
                        # Update the display
                        fig.canvas.draw_idle()
                        fig.canvas.flush_events()
                        
                        last_update_time = now
                        
                        # Print debug info every 50 frames
                        if counter % 50 == 0:
                            print(f"Frame {counter}: Roll={roll:.1f}°, Pitch={pitch:.1f}°, Yaw={yaw:.1f}°")
                            print(f"  Accel: X={ax:.2f}, Y={ay:.2f}, Z={az:.2f}")
                            print(f"  Gyro:  X={gx:.1f}, Y={gy:.1f}, Z={gz:.1f}")
                            print(f"  Mag:   X={mx:.1f}, Y={my:.1f}, Z={mz:.1f}")
                            
                    except Exception as e:
                        print(f"Rotation conversion error: {e}")
                        # Fallback to identity if quaternion is invalid
                        rot_matrix = np.eye(3)
                        plot_animated_cube(ax_cube, rot_matrix, scale=1.5)
                        
                        # Store zero data
                        roll_data.append(0)
                        pitch_data.append(0) 
                        yaw_data.append(0)
                        
                        fig.canvas.draw_idle()
                        fig.canvas.flush_events()

            # > Small delay for event loop
            await asyncio.sleep(0.001)  # Non-blocking sleep for event loop
            
    except KeyboardInterrupt:
        print("Animation stopped by user")
        await send_command("POLL")
    except Exception as e:
        print(f"Animation error: {e}")
    finally:
        await disconnect_ble()
        plt.ioff()  # Disable interactive mode
        if plt.fignum_exists(fig.number):
            plt.close(fig)

async def live_graphs_only(hand, update_interval=0.0001):
    """
    Display only the 9 sensor graphs without the cube animation.
    Shows Roll/Pitch/Yaw, Gyroscope X/Y/Z, and Magnetometer X/Y/Z plots.
    """
    
    # Import matplotlib components within the function
    import matplotlib.pyplot as plt
    from scipy.spatial.transform import Rotation as R
    
    # Set up the figure with 3x3 grid for the 9 sensor plots
    fig = plt.figure(figsize=(15, 12))
    
    # Create subplot layout: 3x3 grid
    # Row 1: Roll, Pitch, Yaw plots  
    # Row 2: Gyroscope X, Y, Z plots
    # Row 3: Magnetometer X, Y, Z plots
    ax_roll = fig.add_subplot(3, 3, 1)
    ax_pitch = fig.add_subplot(3, 3, 2) 
    ax_yaw = fig.add_subplot(3, 3, 3)
    ax_gyro_x = fig.add_subplot(3, 3, 4)
    ax_gyro_y = fig.add_subplot(3, 3, 5)
    ax_gyro_z = fig.add_subplot(3, 3, 6)
    ax_mag_x = fig.add_subplot(3, 3, 7)
    ax_mag_y = fig.add_subplot(3, 3, 8)
    ax_mag_z = fig.add_subplot(3, 3, 9)
    
    plt.ion()  # Enable interactive mode
    plt.show(block=False)  # Show window but don't block
    
    # Data storage for plots (keep last N seconds of data)
    max_data_points = 500  # About 10 seconds at 50Hz
    time_data = collections.deque(maxlen=max_data_points)
    
    # Quaternion Euler angles
    roll_data = collections.deque(maxlen=max_data_points)
    pitch_data = collections.deque(maxlen=max_data_points)
    yaw_data = collections.deque(maxlen=max_data_points)
    
    # Accelerometer-derived angles
    accel_roll_data = collections.deque(maxlen=max_data_points)
    accel_pitch_data = collections.deque(maxlen=max_data_points)
    
    # Gyroscope data
    gyro_x_data = collections.deque(maxlen=max_data_points)
    gyro_y_data = collections.deque(maxlen=max_data_points)
    gyro_z_data = collections.deque(maxlen=max_data_points)
    
    # Magnetometer data
    mag_x_data = collections.deque(maxlen=max_data_points)
    mag_y_data = collections.deque(maxlen=max_data_points)
    mag_z_data = collections.deque(maxlen=max_data_points)
    
    # Initialize plot lines
    roll_line, = ax_roll.plot([], [], 'b-', linewidth=2, label='Quaternion Roll')
    accel_roll_line, = ax_roll.plot([], [], 'b--', linewidth=1, alpha=0.7, label='Accel Roll')
    
    pitch_line, = ax_pitch.plot([], [], 'g-', linewidth=2, label='Quaternion Pitch')
    accel_pitch_line, = ax_pitch.plot([], [], 'g--', linewidth=1, alpha=0.7, label='Accel Pitch')
    
    yaw_line, = ax_yaw.plot([], [], 'r-', linewidth=2, label='Quaternion Yaw')
    
    # Gyroscope plot lines
    gyro_x_line, = ax_gyro_x.plot([], [], 'r-', linewidth=2, label='Gyro X')
    gyro_y_line, = ax_gyro_y.plot([], [], 'g-', linewidth=2, label='Gyro Y') 
    gyro_z_line, = ax_gyro_z.plot([], [], 'b-', linewidth=2, label='Gyro Z')
    
    # Magnetometer plot lines
    mag_x_line, = ax_mag_x.plot([], [], 'r-', linewidth=2, label='Mag X')
    mag_y_line, = ax_mag_y.plot([], [], 'g-', linewidth=2, label='Mag Y')
    mag_z_line, = ax_mag_z.plot([], [], 'b-', linewidth=2, label='Mag Z')
    
    # Configure axes
    for ax, title in [(ax_roll, 'Roll (X)'), (ax_pitch, 'Pitch (Y)'), (ax_yaw, 'Yaw (Z)')]:
        ax.set_title(title)
        ax.set_ylabel('Angle (degrees)')
        ax.set_xlabel('Time (s)')
        ax.grid(True, alpha=0.3)
        ax.legend()
        ax.set_ylim(-180, 180)
    
    # Configure gyroscope axes
    for ax, title in [(ax_gyro_x, 'Gyroscope X'), (ax_gyro_y, 'Gyroscope Y'), (ax_gyro_z, 'Gyroscope Z')]:
        ax.set_title(title)
        ax.set_ylabel('Angular Velocity (deg/s)')
        ax.set_xlabel('Time (s)')
        ax.grid(True, alpha=0.3)
        ax.legend()
        ax.set_ylim(-500, 500)  # Typical range for gyroscope data
    
    # Configure magnetometer axes
    for ax, title in [(ax_mag_x, 'Magnetometer X'), (ax_mag_y, 'Magnetometer Y'), (ax_mag_z, 'Magnetometer Z')]:
        ax.set_title(title)
        ax.set_ylabel('Magnetic Field (µT)')
        ax.set_xlabel('Time (s)')
        ax.grid(True, alpha=0.3)
        ax.legend()
        ax.set_ylim(-100, 100)  # Typical range for magnetometer data
    
    plt.tight_layout()
    
    print("Ready for live data capture (graphs only).")
    await asyncio.to_thread(input, "Press Enter to start...")  # non-blocking input
    await send_command("POLL")

    frame_times = collections.deque(maxlen=100)
    last_frame_time = None
    last_update_time = 0
    counter = 0
    start_time = time.perf_counter()

    try:
        while plt.fignum_exists(fig.number):  # Continue while window is open
            frame = await get_full_hand_frame_async()

            if frame is not None:
                counter += 1

                # > Measure incoming sample rate
                now = time.perf_counter()
                relative_time = now - start_time

                if last_frame_time is not None:
                    dt = now - last_frame_time
                    frame_times.append(dt)

                    # > Update sample rate estimate every 5 frames
                    if len(frame_times) > 5:
                        avg_dt = sum(frame_times) / len(frame_times)
                        smoothed_freq = 1.0 / avg_dt
                        hand.update_sample_rate(smoothed_freq)
                
                last_frame_time = now

                # Process the frame through hand object to update quaternions
                hand._process_packet(frame)
                
                # Extract raw sensor data
                P, fingers = hand._unwrap_packet(frame)
                palm_acc = P[:3]  # ax, ay, az
                palm_gyro = P[3:6]  # gx, gy, gz (in degrees/second)
                palm_mag = P[6:9]  # mx, my, mz
                
                # Calculate accelerometer-based angles
                ax, ay, az = palm_acc
                gx, gy, gz = palm_gyro
                mx, my, mz = palm_mag
                accel_roll = np.arctan2(ay, az) * 180 / np.pi
                accel_pitch = np.arctan2(-ax, np.sqrt(ay**2 + az**2)) * 180 / np.pi

                # Store data for plotting
                time_data.append(relative_time)
                accel_roll_data.append(accel_roll)
                accel_pitch_data.append(accel_pitch)
                gyro_x_data.append(gx)
                gyro_y_data.append(gy)
                gyro_z_data.append(gz)
                mag_x_data.append(mx)
                mag_y_data.append(my)
                mag_z_data.append(mz)

                # Only update display at specified intervals to avoid overwhelming the GUI
                if now - last_update_time >= update_interval:
                    # > Process frame and get quaternion
                    if hasattr(hand, 'palmQuat_CalibratedFrame') and hand.calibrated:
                        current_quat = hand.palmQuat_CalibratedFrame.copy()
                    elif hasattr(hand, 'palmQuat_WorldFrame'):
                        current_quat = hand.palmQuat_WorldFrame.copy()
                    else:
                        # Default identity quaternion if no data available
                        current_quat = np.array([0, 0, 0, 1])
                    
                    # Convert quaternion to Euler angles
                    try:
                        # Convert to Euler angles (YZX order like in live_beta_tuning_analysis)
                        rotation = R.from_quat(current_quat)
                        euler_angles = rotation.as_euler('YZX', degrees=True)
                        yaw, pitch, roll = euler_angles
                        
                        # Store Euler angle data
                        roll_data.append(roll)
                        pitch_data.append(pitch)
                        yaw_data.append(yaw)
                        
                        # Update data plots if we have enough data
                        if len(time_data) > 1:
                            time_array = np.array(time_data)
                            
                            # Define rolling window parameters
                            window_duration = 10.0  # Show last 10 seconds of data
                            current_time = time_array[-1]
                            window_start = current_time - window_duration
                            
                            # Update roll plot
                            roll_line.set_data(time_array, np.array(roll_data))
                            accel_roll_line.set_data(time_array, np.array(accel_roll_data))
                            ax_roll.set_xlim(window_start, current_time)
                            
                            # Update pitch plot  
                            pitch_line.set_data(time_array, np.array(pitch_data))
                            accel_pitch_line.set_data(time_array, np.array(accel_pitch_data))
                            ax_pitch.set_xlim(window_start, current_time)
                            
                            # Update yaw plot
                            yaw_line.set_data(time_array, np.array(yaw_data))
                            ax_yaw.set_xlim(window_start, current_time)
                            
                            # Update gyroscope plots
                            gyro_x_line.set_data(time_array, np.array(gyro_x_data))
                            ax_gyro_x.set_xlim(window_start, current_time)
                            
                            gyro_y_line.set_data(time_array, np.array(gyro_y_data))
                            ax_gyro_y.set_xlim(window_start, current_time)
                            
                            gyro_z_line.set_data(time_array, np.array(gyro_z_data))
                            ax_gyro_z.set_xlim(window_start, current_time)
                            
                            # Update magnetometer plots
                            mag_x_line.set_data(time_array, np.array(mag_x_data))
                            ax_mag_x.set_xlim(window_start, current_time)
                            
                            mag_y_line.set_data(time_array, np.array(mag_y_data))
                            ax_mag_y.set_xlim(window_start, current_time)
                            
                            mag_z_line.set_data(time_array, np.array(mag_z_data))
                            ax_mag_z.set_xlim(window_start, current_time)
                        
                        # Update the display
                        fig.canvas.draw_idle()
                        fig.canvas.flush_events()
                        
                        last_update_time = now
                        
                        # Print debug info every 50 frames
                        if counter % 50 == 0:
                            print(f"Frame {counter}: Roll={roll:.1f}°, Pitch={pitch:.1f}°, Yaw={yaw:.1f}°")
                            print(f"  Gyro:  X={gx:.1f}, Y={gy:.1f}, Z={gz:.1f}")
                            print(f"  Mag:   X={mx:.1f}, Y={my:.1f}, Z={mz:.1f}")
                            
                    except Exception as e:
                        print(f"Rotation conversion error: {e}")
                        # Store zero data
                        roll_data.append(0)
                        pitch_data.append(0) 
                        yaw_data.append(0)
                        
                        fig.canvas.draw_idle()
                        fig.canvas.flush_events()

            # > Small delay for event loop
            await asyncio.sleep(0.001)  # Non-blocking sleep for event loop
            
    except KeyboardInterrupt:
        print("Graphs stopped by user")
        await send_command("POLL")
    except Exception as e:
        print(f"Graphs error: {e}")
    finally:
        await disconnect_ble()
        plt.ioff()  # Disable interactive mode
        if plt.fignum_exists(fig.number):
            plt.close(fig)

async def live_cube_only(hand, update_interval=0.001):
    """
    Display only the animated 3D cube without any data plots.
    """
    
    # Import matplotlib components within the function
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d import Axes3D
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    from scipy.spatial.transform import Rotation as R
    from scipy.signal import savgol_filter
    
    def plot_animated_cube(ax, rotation_matrix, origin=[0, 0, 0], scale=1.0):
        """Plot a single cube with red top face and blue bottom face"""
        ax.clear()  # Clear previous frame
        
        origin = np.array(origin)
        cube_size = scale * 0.5
        
        # Define cube vertices in local coordinate system
        local_vertices = np.array([
            [-cube_size, -cube_size, -cube_size],  # 0: bottom-left-back
            [cube_size, -cube_size, -cube_size],   # 1: bottom-right-back
            [cube_size, cube_size, -cube_size],    # 2: bottom-right-front
            [-cube_size, cube_size, -cube_size],   # 3: bottom-left-front
            [-cube_size, -cube_size, cube_size],   # 4: top-left-back
            [cube_size, -cube_size, cube_size],    # 5: top-right-back
            [cube_size, cube_size, cube_size],     # 6: top-right-front
            [-cube_size, cube_size, cube_size]     # 7: top-left-front
        ])
        
        # Transform vertices by rotation matrix and translate to origin
        world_vertices = np.array([origin + rotation_matrix @ vertex for vertex in local_vertices])
        
        # Define faces
        faces = [
            [world_vertices[4], world_vertices[5], world_vertices[6], world_vertices[7]],  # Top face (red)
            [world_vertices[0], world_vertices[3], world_vertices[2], world_vertices[1]],  # Bottom face (blue)
            [world_vertices[1], world_vertices[2], world_vertices[6], world_vertices[5]],  # Right face
            [world_vertices[0], world_vertices[4], world_vertices[7], world_vertices[3]],  # Left face
            [world_vertices[2], world_vertices[3], world_vertices[7], world_vertices[6]],  # Front face
            [world_vertices[0], world_vertices[1], world_vertices[5], world_vertices[4]]   # Back face
        ]
        
        # Define colors for each face
        face_colors = ['red', 'blue', 'lightgray', 'lightgray', 'lightgray', 'lightgray']
        
        # Create and add the solid faces
        for face, color in zip(faces, face_colors):
            poly3d = [[face[j] for j in range(len(face))]]
            alpha_val = 0.8 if color in ['red', 'blue'] else 0.3
            ax.add_collection3d(Poly3DCollection(poly3d, facecolors=color, alpha=alpha_val, edgecolors='black', linewidths=0.5))
        
        # Set axis properties
        ax.set_xlim([-1, 1])
        ax.set_ylim([-1, 1])
        ax.set_zlim([-1, 1])
        ax.set_xlabel('X')
        ax.set_ylabel('Y')
        ax.set_zlabel('Z')
        ax.set_title('Real-time Hand Orientation\n(Red=Top, Blue=Bottom)', fontweight='bold')

    # Set up the figure with only the 3D cube
    fig = plt.figure(figsize=(10, 8))
    ax = fig.add_subplot(111, projection='3d')
    plt.ion()  # Enable interactive mode
    plt.show(block=False)  # Show window but don't block
    
    # Smoothing parameters and data buffers
    alpha = 0.95  # Smoothing factor for Savitzky-Golay filter
    window_length = 15  # Window size for Savgol filter (must be odd)
    polyorder = 3  # Polynomial order for Savgol filter
    min_buffer_size = window_length  # Minimum buffer size before applying smoothing
    
    # Data storage for smoothing (keep rolling buffer)
    max_smooth_points = 50  # Keep buffer reasonably sized
    euler_buffer = collections.deque(maxlen=max_smooth_points)  # [roll, pitch, yaw] history
    
    print("Ready for live data capture (cube only).")
    await asyncio.to_thread(input, "Press Enter to start...")  # non-blocking input
    await send_command("POLL")

    frame_times = collections.deque(maxlen=100)
    last_frame_time = None
    last_update_time = 0
    counter = 0

    try:
        while plt.fignum_exists(fig.number):  # Continue while window is open
            frame = await get_full_hand_frame_async()

            if frame is not None:
                counter += 1

                # > Measure incoming sample rate
                now = time.perf_counter()

                if last_frame_time is not None:
                    dt = now - last_frame_time
                    frame_times.append(dt)

                    # > Update sample rate estimate every 5 frames
                    if len(frame_times) > 5:
                        avg_dt = sum(frame_times) / len(frame_times)
                        smoothed_freq = 1.0 / avg_dt
                        hand.update_sample_rate(smoothed_freq)
                
                last_frame_time = now

                # Process the frame through hand object to update quaternions
                hand._process_packet(frame)

                # Only update display at specified intervals to avoid overwhelming the GUI
                if now - last_update_time >= update_interval:
                    # > Process frame and get quaternion
                    if hasattr(hand, 'palmQuat_CalibratedFrame') and hand.calibrated:
                        current_quat = hand.palmQuat_CalibratedFrame.copy()
                    elif hasattr(hand, 'palmQuat_WorldFrame'):
                        current_quat = hand.palmQuat_WorldFrame.copy()
                    else:
                        # Default identity quaternion if no data available
                        current_quat = np.array([0, 0, 0, 1])
                    
                    # Convert quaternion to Euler angles first
                    try:
                        rotation = R.from_quat(current_quat)
                        euler_angles = rotation.as_euler('YZX', degrees=True)
                        yaw, pitch, roll = euler_angles
                        
                        # Store current Euler angles in buffer
                        euler_buffer.append([roll, pitch, yaw])
                        
                        # Apply Savitzky-Golay smoothing if we have enough data
                        if len(euler_buffer) >= min_buffer_size:
                            # Convert buffer to numpy array for processing
                            euler_array = np.array(euler_buffer)
                            
                            try:
                                # Apply Savgol filter to each axis independently
                                smoothed_roll = savgol_filter(euler_array[:, 0], window_length, polyorder, mode='interp')[-1]
                                smoothed_pitch = savgol_filter(euler_array[:, 1], window_length, polyorder, mode='interp')[-1]
                                smoothed_yaw = savgol_filter(euler_array[:, 2], window_length, polyorder, mode='interp')[-1]
                                
                                # Blend smoothed and raw using alpha parameter
                                final_roll = alpha * smoothed_roll + (1 - alpha) * roll
                                final_pitch = alpha * smoothed_pitch + (1 - alpha) * pitch
                                final_yaw = alpha * smoothed_yaw + (1 - alpha) * yaw
                                
                            except Exception as savgol_error:
                                # Fallback to raw angles if Savgol fails
                                print(f"Savgol filter failed: {savgol_error}, using raw angles")
                                final_roll, final_pitch, final_yaw = roll, pitch, yaw
                        else:
                            # Use raw angles until we have enough data for smoothing
                            final_roll, final_pitch, final_yaw = roll, pitch, yaw
                        
                        # Convert smoothed Euler angles back to rotation matrix for cube display
                        smoothed_rotation = R.from_euler('YZX', [final_yaw, final_pitch, final_roll], degrees=True)
                        rot_matrix = smoothed_rotation.as_matrix()
                        
                        # Plot the animated cube with smoothed rotation
                        plot_animated_cube(ax, rot_matrix, scale=1.5)
                        
                        # Update the display
                        fig.canvas.draw_idle()
                        fig.canvas.flush_events()
                        
                        last_update_time = now
                        
                        # Print debug info every 50 frames
                        if counter % 50 == 0:
                            print(f"Frame {counter}: Raw Roll={roll:.1f}°, Pitch={pitch:.1f}°, Yaw={yaw:.1f}°")
                            if len(euler_buffer) >= min_buffer_size:
                                print(f"             Smoothed Roll={final_roll:.1f}°, Pitch={final_pitch:.1f}°, Yaw={final_yaw:.1f}°")
                            
                    except Exception as e:
                        print(f"Rotation conversion error: {e}")
                        # Fallback to identity if quaternion is invalid
                        rot_matrix = np.eye(3)
                        plot_animated_cube(ax, rot_matrix, scale=1.5)
                        fig.canvas.draw_idle()
                        fig.canvas.flush_events()

            # > Small delay for event loop
            await asyncio.sleep(0.001)  # Non-blocking sleep for event loop
            
    except KeyboardInterrupt:
        print("Cube animation stopped by user")
        await send_command("POLL")
    except Exception as e:
        print(f"Cube animation error: {e}")
    finally:
        await disconnect_ble()
        plt.ioff()  # Disable interactive mode
        if plt.fignum_exists(fig.number):
            plt.close(fig)

async def _save_simulation_data(hand, currentSimFrames, currentSimTimes, recordLive, live_data_records):
    """Helper function to save simulation data and handle cleanup"""
    try:
        await send_command("POLL")  
        hand.append_arrays_to_csv("output.csv", np.array(currentSimFrames), np.array(currentSimTimes))
        hand.append_sim_data("output_quats.csv")
        
        # Save live recording data if enabled
        if recordLive and live_data_records:
            import csv
            filename = f"live_simulation_data_{int(time.time())}.csv"
            
            # Get full path to save location
            full_path = os.path.abspath(filename)
            
            # Create header
            header = ['Time'] + \
                    [f'Raw_Sensor_{i}' for i in range(39)] + \
                    [f'Smoothed_Sensor_{i}' for i in range(39)] + \
                    ['Raw_Euler_Roll', 'Raw_Euler_Pitch', 'Raw_Euler_Yaw'] + \
                    ['Smoothed_Euler_Roll', 'Smoothed_Euler_Pitch', 'Smoothed_Euler_Yaw']
            
            with open(filename, 'w', newline='') as csvfile:
                writer = csv.writer(csvfile)
                writer.writerow(header)
                writer.writerows(live_data_records)
            
            print(f"Live simulation data saved to: {full_path}")
            print(f"Recorded {len(live_data_records)} samples over {live_data_records[-1][0]:.2f} seconds")
            print(f"To plot this data, use mode='plotLiveData' and specify: {filename}")
        elif recordLive:
            print("Recording was enabled but no data was captured.")
    except Exception as e:
        print(f"Error saving simulation data: {e}")

async def main():
    hand = Hand(100)
    currentSimFrames = []
    currentSimTimes = []
    global samplesToTake
    rawCalibrationFile = r"H:\Y4 S2\Skripsie\SkripsieCode\Python Files\RoboticHand\palm_calibration.csv"
    rawMotionFile = r"H:\Y4 S2\Skripsie\SkripsieCode\Python Files\RoboticHand\rawCalibrationAndMotion_recording.csv"

    # Available modes: 'recordCalibAndMotion', 'recordAndPlotRaw', 'rawSensorAnalysis', 'liveGraphAndCube', 'liveGraphs', 'liveCube', 'calibBeta', 'sticky', 'liveSimulation', 'plotLiveData', 'createTestData'
    # 'recordCalibAndMotion' = record to CSV only, 'recordAndPlotRaw' = record + plot raw sensor data
    # 'rawSensorAnalysis' = interactive analysis of recorded raw sensor data with smoothing controls
    # 'liveGraphAndCube' = cube + all sensor graphs, 'liveGraphs' = 9 sensor graphs only, 'liveCube' = cube only
    # 'liveSimulation' = live robotic hand simulation with optional data recording
    # 'plotLiveData' = plot previously recorded live simulation data
    # 'createTestData' = create synthetic test data for plotting demo
    mode = 'liveSimulation'  # Change this to any of the available modes
    
    # Only ask for input in modes that need it
    if mode in ['recordCalibAndMotion', 'recordAndPlotRaw', 'liveGraphAndCube', 'liveGraphs', 'liveCube', 'calibBeta', 'sticky', 'liveSimulation']:
        user_input = await asyncio.to_thread(input, f"Enter number of samples to take for calibration (current: {samplesToTake}): ")
        try:
            samplesToTake = int(user_input.strip())
            print(f"Samples to take set to: {samplesToTake}")
        except ValueError:
            print(f"Invalid input. Using default: {samplesToTake}")
    else:
        print(f"Using default samples: {samplesToTake}")  # For modes that don't need input
    
    if mode == 'calibMotion': # Tune beta parameter with recorded motion data
        hand.live_beta_tuning_analysis(rawCalibrationFile)

    elif mode == 'recordCalibAndMotion': # Record calibration and motion data to CSV
        import csv
        
        # Connect to Bluetooth device
        print("Connecting to Bluetooth device...")
        if not await connect_ble():
            print("Failed to connect to BLE device. Exiting.")
            return
        
        # Run calibration routine
        print("Running calibration routine...")
        hand = await run_calibration(hand, samplesToTake, True)
        print("Calibration complete.")
        
        # Prepare for recording
        print("Ready to record raw motion data.")
        await asyncio.to_thread(input, "Press Enter to START recording...")
        
        # Start data collection
        await send_command("POLL")
        
        recorded_data = []
        frame_times = collections.deque(maxlen=100)
        last_frame_time = None
        start_time = time.perf_counter()
        
        print("Recording motion data... Press Enter to STOP recording.")
        
        # Create a task to monitor for Enter key press
        async def wait_for_enter():
            await asyncio.to_thread(input)
            return True
        
        enter_task = asyncio.create_task(wait_for_enter())
        
        try:
            while not enter_task.done():
                # Get live BLE data
                frame = await get_full_hand_frame_async()
                
                if frame is not None:
                    # Measure sample rate and timing
                    now = time.perf_counter()
                    relative_time = now - start_time
                    
                    if last_frame_time is not None:
                        dt = now - last_frame_time
                        frame_times.append(dt)
                        
                        # Update sample rate estimate
                        if len(frame_times) > 5:
                            avg_dt = sum(frame_times) / len(frame_times)
                            smoothed_freq = 1.0 / avg_dt
                            hand.update_sample_rate(smoothed_freq)
                    
                    last_frame_time = now
                    
                    # Extract palm accelerometer and gyroscope data (no quaternion processing)
                    P, fingers = hand._unwrapFrame(frame)
                    palm_acc = P[:3]  # ax, ay, az
                    palm_gyr = P[3:6]  # gx, gy, gz
                    palm_mag = P[6:9]  # mx, my, mz
                    
                    # Store record: [time, palm_acc(x,y,z), palm_gyr(x,y,z), palm_mag(x,y,z), raw_frame_data...]
                    record = [relative_time] + palm_acc.tolist() + palm_gyr.tolist() + palm_mag.tolist() + frame
                    recorded_data.append(record)
                
                await asyncio.sleep(0.001)  # Small delay for event loop
                
        except Exception as e:
            print(f"Recording error: {e}")
        finally:
            # Stop polling
            await send_command("POLL")
            enter_task.cancel()
            
            # Save recorded data to CSV
            if recorded_data:
                filename = f"rawCalibrationAndMotion_recording.csv"
                
                # Create header for sensor data only
                header = ['Time'] + \
                        ['Palm_Acc_X', 'Palm_Acc_Y', 'Palm_Acc_Z'] + \
                        ['Palm_Gyr_X', 'Palm_Gyr_Y', 'Palm_Gyr_Z'] + \
                        ['Palm_Mag_X', 'Palm_Mag_Y', 'Palm_Mag_Z'] + \
                        [f'Sensor_{i}' for i in range(len(frame))]
                
                with open(filename, 'w', newline='') as csvfile:
                    writer = csv.writer(csvfile)
                    writer.writerow(header)
                    writer.writerows(recorded_data)
                
                print(f"Recorded {len(recorded_data)} samples to {filename}")
                print(f"Recording duration: {recorded_data[-1][0]:.2f} seconds")
                
                # Calculate and display stats
                if len(frame_times) > 0:
                    avg_sample_rate = 1.0 / (sum(frame_times) / len(frame_times))
                    print(f"Average sample rate: {avg_sample_rate:.1f} Hz")
            else:
                print("No data recorded.")

            # Don't plot here - we'll use the beta tuning function instead
            print(f"Sensor data saved to {filename}.")
            await disconnect_ble()
    
    elif mode == 'recordAndPlotRaw': # Record sensor data and plot raw accel, gyro, mag data
        import csv
        import matplotlib.pyplot as plt
        
        # Connect to Bluetooth device
        print("Connecting to Bluetooth device...")
        if not await connect_ble():
            print("Failed to connect to BLE device. Exiting.")
            return
        
        # Run calibration routine
        print("Running calibration routine...")
        await send_command("CALIB1")
        await asyncio.sleep(10) 
        await send_command("CALIB1")
        print("Calibration complete.")
        
        # Prepare for recording
        print("Ready to record raw sensor data.")
        await asyncio.to_thread(input, "Press Enter to START recording...")
        
        # Start data collection
        await send_command("POLL")
        
        recorded_data = []
        frame_times = collections.deque(maxlen=100)
        last_frame_time = None
        start_time = time.perf_counter()
        
        print("Recording raw sensor data... Press Enter to STOP recording.")
        
        # Create a task to monitor for Enter key press
        async def wait_for_enter():
            await asyncio.to_thread(input)
            return True
        
        enter_task = asyncio.create_task(wait_for_enter())
        
        try:
            while not enter_task.done():
                # Get live BLE data
                frame = await get_full_hand_frame_async()
                
                if frame is not None:
                    # Measure sample rate and timing
                    now = time.perf_counter()
                    relative_time = now - start_time
                    
                    if last_frame_time is not None:
                        dt = now - last_frame_time
                        frame_times.append(dt)
                        
                        # Update sample rate estimate
                        if len(frame_times) > 5:
                            avg_dt = sum(frame_times) / len(frame_times)
                            smoothed_freq = 1.0 / avg_dt
                            hand.update_sample_rate(smoothed_freq)
                    
                    last_frame_time = now
                    
                    # Extract palm sensor data (no quaternion processing)
                    P, fingers = hand._unwrap_packet(frame)
                    palm_acc = P[:3]  # ax, ay, az
                    palm_gyr = P[3:6]  # gx, gy, gz
                    palm_mag = P[6:9]  # mx, my, mz
                    
                    # Store record: [time, palm_acc(x,y,z), palm_gyr(x,y,z), palm_mag(x,y,z)]
                    record = [relative_time] + palm_acc.tolist() + palm_gyr.tolist() + palm_mag.tolist()
                    recorded_data.append(record)
                
                await asyncio.sleep(0.001)  # Small delay for event loop
                
        except Exception as e:
            print(f"Recording error: {e}")
        finally:
            # Stop polling
            await send_command("POLL")
            enter_task.cancel()
            
            # Save recorded data to CSV
            if recorded_data:
                filename = f"raw_sensor_recording.csv"
                
                # Create header for sensor data only
                header = ['Time', 'Acc_X', 'Acc_Y', 'Acc_Z', 'Gyro_X', 'Gyro_Y', 'Gyro_Z', 'Mag_X', 'Mag_Y', 'Mag_Z']
                
                with open(filename, 'w', newline='') as csvfile:
                    writer = csv.writer(csvfile)
                    writer.writerow(header)
                    writer.writerows(recorded_data)
                
                print(f"Recorded {len(recorded_data)} samples to {filename}")
                print(f"Recording duration: {recorded_data[-1][0]:.2f} seconds")
                
                # Calculate and display stats
                if len(frame_times) > 0:
                    avg_sample_rate = 1.0 / (sum(frame_times) / len(frame_times))
                    print(f"Average sample rate: {avg_sample_rate:.1f} Hz")
                
                # Now plot the recorded data
                print("Plotting recorded sensor data...")
                
                # Convert to numpy arrays for easier plotting
                data_array = np.array(recorded_data)
                times = data_array[:, 0]
                acc_data = data_array[:, 1:4]   # Accelerometer X, Y, Z
                gyro_data = data_array[:, 4:7]  # Gyroscope X, Y, Z  
                mag_data = data_array[:, 7:10]  # Magnetometer X, Y, Z
                
                # Create the plot with 3x3 grid
                fig, axes = plt.subplots(3, 3, figsize=(15, 12))
                
                # Accelerometer plots
                ax_acc_x, ax_acc_y, ax_acc_z = axes[0, :]
                ax_acc_x.plot(times, acc_data[:, 0], 'r-', linewidth=1)
                ax_acc_x.set_title('Accelerometer X')
                ax_acc_x.set_ylabel('Acceleration (g)')
                ax_acc_x.grid(True, alpha=0.3)
                
                ax_acc_y.plot(times, acc_data[:, 1], 'g-', linewidth=1)
                ax_acc_y.set_title('Accelerometer Y')
                ax_acc_y.set_ylabel('Acceleration (g)')
                ax_acc_y.grid(True, alpha=0.3)
                
                ax_acc_z.plot(times, acc_data[:, 2], 'b-', linewidth=1)
                ax_acc_z.set_title('Accelerometer Z')
                ax_acc_z.set_ylabel('Acceleration (g)')
                ax_acc_z.grid(True, alpha=0.3)
                
                # Gyroscope plots
                ax_gyro_x, ax_gyro_y, ax_gyro_z = axes[1, :]
                ax_gyro_x.plot(times, gyro_data[:, 0], 'r-', linewidth=1)
                ax_gyro_x.set_title('Gyroscope X')
                ax_gyro_x.set_ylabel('Angular Velocity (deg/s)')
                ax_gyro_x.grid(True, alpha=0.3)
                
                ax_gyro_y.plot(times, gyro_data[:, 1], 'g-', linewidth=1)
                ax_gyro_y.set_title('Gyroscope Y')
                ax_gyro_y.set_ylabel('Angular Velocity (deg/s)')
                ax_gyro_y.grid(True, alpha=0.3)
                
                ax_gyro_z.plot(times, gyro_data[:, 2], 'b-', linewidth=1)
                ax_gyro_z.set_title('Gyroscope Z')
                ax_gyro_z.set_ylabel('Angular Velocity (deg/s)')
                ax_gyro_z.grid(True, alpha=0.3)
                
                # Magnetometer plots
                ax_mag_x, ax_mag_y, ax_mag_z = axes[2, :]
                ax_mag_x.plot(times, mag_data[:, 0], 'r-', linewidth=1)
                ax_mag_x.set_title('Magnetometer X')
                ax_mag_x.set_ylabel('Magnetic Field (µT)')
                ax_mag_x.set_xlabel('Time (s)')
                ax_mag_x.grid(True, alpha=0.3)
                
                ax_mag_y.plot(times, mag_data[:, 1], 'g-', linewidth=1)
                ax_mag_y.set_title('Magnetometer Y')
                ax_mag_y.set_ylabel('Magnetic Field (µT)')
                ax_mag_y.set_xlabel('Time (s)')
                ax_mag_y.grid(True, alpha=0.3)
                
                ax_mag_z.plot(times, mag_data[:, 2], 'b-', linewidth=1)
                ax_mag_z.set_title('Magnetometer Z')
                ax_mag_z.set_ylabel('Magnetic Field (µT)')
                ax_mag_z.set_xlabel('Time (s)')
                ax_mag_z.grid(True, alpha=0.3)
                
                plt.tight_layout()
                plt.suptitle(f'Raw Sensor Data Recording - Duration: {times[-1]:.2f}s', fontsize=16, y=0.98)
                plt.show()
                
                print("Plot displayed. Close the plot window to continue.")
            else:
                print("No data recorded.")

            await disconnect_ble()
    
    elif mode == 'liveGraphAndCube': # Animate a cube using live BLE data
        if not await connect_ble():
            return
        
        # 3. Run calibration
        hand = await run_calibration(hand, samplesToTake) # New data

        await animate_quaternion_cube(hand, 0.01)  # 100 fps update rate
    
    elif mode == 'liveGraphs': # Display only the 9 sensor graphs in real-time
        if not await connect_ble():
            return
        
        # Run calibration
        hand = await run_calibration(hand, samplesToTake)

        await live_graphs_only(hand, 0.01)  # 100 fps update rate
    
    elif mode == 'liveCube': # Display only the animated cube in real-time
        if not await connect_ble():
            return
        
        # Run calibration
        hand = await run_calibration(hand, samplesToTake)

        await live_cube_only(hand, 0.01)  # 100 fps update rate
            
    elif mode == 'calibBeta': # Tune beta parameter on recorded calibration data
        hand.calibrationBetaTuningCSV(rawCalibrationFile, snip=samplesToTake) # Existing data
        return
    
    elif mode == 'sticky': # Tune beta on calibrated data, then run something live
        hand = load_calibration_from_csv(hand, snip=samplesToTake)
        hand.plotCalibrationData()
        # hand.set_beta_data_analysis('quaternion_recording.csv')
        hand.live_beta_tuning_analysis(rawMotionFile)

    elif mode == 'rawSensorAnalysis': # Interactive analysis of recorded raw sensor data
        print(f"Loading raw sensor data from {rawCalibrationFile}...")
        
        # * Calibrate raw motion data with interactive smoothing parameter tuning
        hand.calibrateRawMotionData(rawCalibrationFile)
        
    elif mode == 'tuneRawAndCalib':
        # > Read in raw motion data and tune smoothing parameters
        print(f"Loading raw sensor data from {rawMotionFile}...")
        hand.calibrateRawMotionData(rawMotionFile)

        # > Tune smoothing parameters on calibration data quaternions
        print(f"Applying palm calibration from {rawCalibrationFile}...")
        hand.calibrationBetaTuningCSV(rawCalibrationFile)

        # > Plot motion data with calibrated parameters
        # hand.set_beta_data_analysis(rawMotionFile)
        hand.live_beta_tuning_analysis(rawMotionFile)

    elif mode == 'liveSimulation': # Live control of robotic hand simulation
        p.connect(p.GUI) # Open simulation with GUI
        p.setAdditionalSearchPath(pybullet_data.getDataPath()) # To load other files from pybullet_data
        robot = p.loadURDF(urdf_path, useFixedBase=True)

        # Ask user if they want to record live data
        try:
            record_response = await asyncio.to_thread(input, "Record live data to CSV? (y/n): ")
            recordLive = record_response.strip().lower().startswith('y')
        except (EOFError, KeyboardInterrupt):
            print("No input provided, defaulting to record live data: Yes")
            recordLive = True  # Default to recording if no input
        
        # Initialize recording data structures if needed
        live_data_records = [] if recordLive else None
        
        # 1. Connect BLE
        if not await connect_ble():
            return
        
        # 3. Run calibration
        try:
            hand = await run_calibration(hand, samplesToTake) # New data
        except (EOFError, KeyboardInterrupt) as e:
            print(f"Calibration interrupted ({type(e).__name__}), using default calibration")
            # Continue with default calibration or load from file
            from handPipelineDebug import load_calibration_from_csv
            try:
                hand = load_calibration_from_csv(hand, snip=samplesToTake)
                print("Loaded existing calibration from CSV")
            except Exception as calib_e:
                print(f"Could not load existing calibration: {calib_e}")
                print("Continuing without calibration")
                hand.calibrated = False

        print("Ready for live data capture.")
        if recordLive:
            print("Live data recording is ENABLED - all sensor data will be saved.")
        try:
            await asyncio.to_thread(input, "Press Enter to start...")  # non-blocking input
        except (EOFError, KeyboardInterrupt):
            print("Auto-starting simulation...")  # Continue without waiting for input

        await send_command("POLL")

        frame_times = collections.deque(maxlen=100)
        last_frame_time = None
        smoothed_freq = None
        counter = 0
        start_time = time.perf_counter()

        try:
            while True:
                frame = await get_full_hand_frame_async()

                if frame is not None:
                    
                    counter += 1

                    # > Measure incoming sample rate
                    now = time.perf_counter()
                    relative_time = now - start_time
                    currentSimFrames.append(frame[:9]) # Store only palm data for analysis later
                    currentSimTimes.append(now)

                    if last_frame_time is not None:
                        dt = now - last_frame_time
                        frame_times.append(dt)

                        # > Update sample rate estimate every 5 frames
                        if len(frame_times) > 5:
                            avg_dt = sum(frame_times) / len(frame_times)
                            smoothed_freq = 1.0 / avg_dt
                            hand.update_sample_rate(smoothed_freq)
                    
                    last_frame_time = now
                    
                    # > Record live data if enabled
                    if recordLive:
                        # Get raw sensor data (incoming)
                        raw_sensor_data = np.array(frame)
                        
                        # Process frame to get smoothed sensor data and update quaternions
                        # We need to manually do what _processFrame does to capture intermediate data
                        try:
                            # Get smoothed sensor data using the hand's smoothing
                            smoothed_sensor_data = hand.smoothRawSensorData(raw_sensor_data)
                            
                            # Manually process the smoothed frame to get quaternions
                            P, fingers = hand._unwrapFrame(smoothed_sensor_data)
                            
                            # Store old quaternion to compare
                            old_palm_quat = hand.palmQuat_WorldFrame.copy() if hasattr(hand, 'palmQuat_WorldFrame') else np.array([0, 0, 0, 1])
                            
                            # Update Madgwick with smoothed data
                            if not (np.any(np.isnan(P)) or np.all(P == 0)):
                                hand._updateMadgwick(P, fingers)
                            
                            # Get euler angles - only if calibrated
                            if hand.calibrated:
                                # _quatsToEulers() doesn't return anything, it sets CurrentEulerAngles
                                hand._quatsToEulers()  # This updates hand.CurrentEulerAngles
                                
                                # Check if CurrentEulerAngles exists and has valid data
                                if (hasattr(hand, 'CurrentEulerAngles') and hand.CurrentEulerAngles is not None and 
                                    len(hand.CurrentEulerAngles) > 0 and hand.CurrentEulerAngles[0] is not None):
                                    raw_euler_angles = np.array(hand.CurrentEulerAngles[0])  # Get palm euler angles
                                else:
                                    # Fallback to zero angles if not available
                                    raw_euler_angles = np.zeros(3)
                            else:
                                # Not calibrated yet, use zero angles
                                raw_euler_angles = np.zeros(3)
                            
                            # Get smoothed euler angles
                            smoothed_euler_angles = hand.smoothEulerAngles(np.array(raw_euler_angles))
                            
                            # Create record: [time, raw_sensors(39), smoothed_sensors(39), raw_euler(3), smoothed_euler(3)]
                            record = [relative_time] + raw_sensor_data.tolist() + smoothed_sensor_data.tolist() + raw_euler_angles.tolist() + smoothed_euler_angles.tolist()
                            live_data_records.append(record)
                            
                        except Exception as e:
                            if counter <= 10:  # Only print first few errors to avoid spam
                                print(f"Recording error at frame {counter}: {e}")
                                print(f"  - Calibrated: {hand.calibrated}")
                                print(f"  - Has CurrentEulerAngles: {hasattr(hand, 'CurrentEulerAngles')}")
                            elif counter == 11:
                                print("Suppressing further recording error messages...")
                            # Fallback processing
                            hand._processFrame(frame)
                        
                        # Get joint angles for simulation
                        joint_angles = hand._computePalmJointAngles(alpha=0.3) if hand.calibrated else hand._fallbackJointMapping()
                    else:
                        # > Process frame and set joint angles in simulation (normal path)
                        joint_angles = hand.frame_to_joint_angles(frame)
                    
                    set_hand_joint_angles(joint_angles, robot)

                # > Step the simulation
                p.stepSimulation()
                await asyncio.sleep(0.001)  # Non-blocking sleep for event loop

        except Exception as e:
            print(f"Stopping simulation ({type(e).__name__}: {e}).")
        
        finally:
            await _save_simulation_data(hand, currentSimFrames, currentSimTimes, recordLive, live_data_records)
            await disconnect_ble()
            p.disconnect()
                


    elif mode == 'plotLiveData': # Plot previously recorded live simulation data
        # Prioritize actual live simulation data files over test files
        import glob
        
        # First search for actual live simulation data files (with timestamps)
        search_patterns = [
            "live_simulation_data_*.csv",  # Current directory
            "PalmTesting/live_simulation_data_*.csv",  # PalmTesting subdirectory
            "../live_simulation_data_*.csv",  # Parent directory
            "h:/Y4 S2/Skripsie/SkripsieCode/Python Files/RoboticHand/live_simulation_data_*.csv",  # Full path
            "h:/Y4 S2/Skripsie/SkripsieCode/Python Files/RoboticHand/PalmTesting/live_simulation_data_*.csv"  # Full path to PalmTesting
        ]
        
        all_files = []
        print("Searching for live simulation data files...")
        print(f"Current working directory: {os.getcwd()}")
        
        for pattern in search_patterns:
            files = glob.glob(pattern)
            if files:
                print(f"Found {len(files)} live data files with pattern: {pattern}")
                all_files.extend(files)
        
        if all_files:
            # Remove duplicates and get most recent live data file
            unique_files = list(set(all_files))
            csv_file = max(unique_files, key=lambda x: os.path.getctime(x))
            print(f"Using most recent live data file: {csv_file}")
        else:
            # If no live data files found, fall back to test file
            print("No live simulation data files found.")
            test_file = "test_live_simulation_data.csv"
            if os.path.exists(test_file):
                csv_file = test_file
                print(f"Falling back to test file: {csv_file}")
            else:
                print("No test file found either.")
                print("Available CSV files in current directory:")
                all_csv = glob.glob("*.csv")
                if all_csv:
                    for f in all_csv[:10]:  # Show first 10 CSV files
                        print(f"  - {f}")
                    if len(all_csv) > 10:
                        print(f"  ... and {len(all_csv) - 10} more")
                else:
                    print("  No CSV files found")
                
                # Ask user to specify a file
                csv_file = await asyncio.to_thread(input, "Enter full path to CSV file (or 'cancel' to exit): ")
                if csv_file.strip().lower() == 'cancel':
                    return
                csv_file = csv_file.strip()
        
        if csv_file and os.path.exists(csv_file):
            plot_live_simulation_data(csv_file)
        else:
            print(f"File not found: {csv_file}")
            return

    elif mode == 'createTestData': # Create test data for plotting
        print("Creating test live simulation data file...")
        import csv
        import math
        
        filename = "test_live_simulation_data.csv"
        
        # Create header
        header = ['Time'] + \
                [f'Raw_Sensor_{i}' for i in range(39)] + \
                [f'Smoothed_Sensor_{i}' for i in range(39)] + \
                ['Raw_Euler_Roll', 'Raw_Euler_Pitch', 'Raw_Euler_Yaw'] + \
                ['Smoothed_Euler_Roll', 'Smoothed_Euler_Pitch', 'Smoothed_Euler_Yaw']
        
        # Generate test data (500 samples over 10 seconds)
        test_data = []
        for i in range(500):
            t = i * 0.02  # 50 Hz sample rate
            
            # Generate synthetic sensor data with some noise and trends
            raw_sensors = []
            smoothed_sensors = []
            
            for j in range(39):
                # Different patterns for different sensors
                if j < 3:  # Accelerometer
                    base_val = math.sin(t * 0.5 + j) * 0.5
                    noise = (np.random.random() - 0.5) * 0.2
                    raw = base_val + noise
                    smoothed = base_val + noise * 0.3  # Less noise
                elif j < 6:  # Gyroscope  
                    base_val = math.cos(t * 0.3 + j) * 50
                    noise = (np.random.random() - 0.5) * 20
                    raw = base_val + noise
                    smoothed = base_val + noise * 0.4
                elif j < 9:  # Magnetometer
                    base_val = math.sin(t * 0.1 + j) * 30
                    noise = (np.random.random() - 0.5) * 10
                    raw = base_val + noise
                    smoothed = base_val + noise * 0.5
                else:  # Finger sensors
                    base_val = math.sin(t * 0.2 + j * 0.1) * 2
                    noise = (np.random.random() - 0.5) * 0.5
                    raw = base_val + noise
                    smoothed = base_val + noise * 0.6
                
                raw_sensors.append(raw)
                smoothed_sensors.append(smoothed)
            
            # Generate Euler angles
            raw_roll = math.sin(t * 0.4) * 30 + (np.random.random() - 0.5) * 10
            raw_pitch = math.cos(t * 0.3) * 20 + (np.random.random() - 0.5) * 8
            raw_yaw = math.sin(t * 0.2) * 45 + (np.random.random() - 0.5) * 15
            
            # Smoothed versions with less noise
            smooth_roll = raw_roll * 0.8 + (np.random.random() - 0.5) * 2
            smooth_pitch = raw_pitch * 0.8 + (np.random.random() - 0.5) * 2  
            smooth_yaw = raw_yaw * 0.8 + (np.random.random() - 0.5) * 3
            
            # Create record
            record = [t] + raw_sensors + smoothed_sensors + [raw_roll, raw_pitch, raw_yaw] + [smooth_roll, smooth_pitch, smooth_yaw]
            test_data.append(record)
        
        # Save test data
        with open(filename, 'w', newline='') as csvfile:
            writer = csv.writer(csvfile)
            writer.writerow(header)
            writer.writerows(test_data)
        
        full_path = os.path.abspath(filename)
        print(f"Test data created: {full_path}")
        print(f"Generated {len(test_data)} samples over {test_data[-1][0]:.2f} seconds")
        print(f"To plot this data, set mode='plotLiveData' and specify: {filename}")

    else:
        print(f"Unknown mode: {mode}. Exiting.")
        return   

def plot_live_simulation_data(csv_filename):
    """
    Plot the recorded live simulation data showing raw vs smoothed sensor data,
    raw vs smoothed quaternions/euler angles, and comparison plots.
    
    This function creates comprehensive plots showing:
    1. Raw vs Smoothed sensor data (accelerometer, gyroscope, magnetometer)
    2. Raw vs Smoothed Euler angles (roll, pitch, yaw)  
    3. Accelerometer-derived angles vs Quaternion-derived angles
    4. Sensor magnitude analysis
    
    Usage Examples:
        # To plot a specific file:
        plot_live_simulation_data("live_simulation_data_1234567890.csv")
        
        # To run in 'plotLiveData' mode (finds most recent file automatically):
        # Set mode = 'plotLiveData' in main() function
    
    Parameters:
        csv_filename: str, path to the CSV file containing recorded live simulation data
                     File should contain columns for Time, Raw_Sensor_0-38, Smoothed_Sensor_0-38,
                     Raw_Euler_Roll/Pitch/Yaw, Smoothed_Euler_Roll/Pitch/Yaw
    """
    import pandas as pd
    import matplotlib.pyplot as plt
    import numpy as np
    
    # Load the data
    try:
        data = pd.read_csv(csv_filename)
        print(f"Loaded {len(data)} samples from {csv_filename}")
    except FileNotFoundError:
        print(f"File {csv_filename} not found!")
        return
    except Exception as e:
        print(f"Error loading file: {e}")
        return
    
    # Extract time column
    times = data['Time'].values
    
    # Extract raw sensor data (39 values)
    raw_sensor_cols = [f'Raw_Sensor_{i}' for i in range(39)]
    raw_sensors = data[raw_sensor_cols].values
    
    # Extract smoothed sensor data (39 values) 
    smoothed_sensor_cols = [f'Smoothed_Sensor_{i}' for i in range(39)]
    smoothed_sensors = data[smoothed_sensor_cols].values
    
    # Extract palm sensor data (first 9 values: ax, ay, az, gx, gy, gz, mx, my, mz)
    raw_palm_acc = raw_sensors[:, :3]  # Accelerometer
    raw_palm_gyro = raw_sensors[:, 3:6]  # Gyroscope
    raw_palm_mag = raw_sensors[:, 6:9]  # Magnetometer
    
    smoothed_palm_acc = smoothed_sensors[:, :3]  # Smoothed Accelerometer
    smoothed_palm_gyro = smoothed_sensors[:, 3:6]  # Smoothed Gyroscope
    smoothed_palm_mag = smoothed_sensors[:, 6:9]  # Smoothed Magnetometer
    
    # Extract euler angle data
    raw_euler = data[['Raw_Euler_Roll', 'Raw_Euler_Pitch', 'Raw_Euler_Yaw']].values
    smoothed_euler = data[['Smoothed_Euler_Roll', 'Smoothed_Euler_Pitch', 'Smoothed_Euler_Yaw']].values
    
    # Create comprehensive plots
    fig = plt.figure(figsize=(20, 16))
    
    # ========================
    # 1. Raw vs Smoothed Palm Sensor Data (3x3 grid)
    # ========================
    
    # Accelerometer plots
    ax1 = plt.subplot(4, 3, 1)
    plt.plot(times, raw_palm_acc[:, 0], 'r-', alpha=0.7, linewidth=1, label='Raw Acc X')
    plt.plot(times, smoothed_palm_acc[:, 0], 'r-', linewidth=2, label='Smoothed Acc X')
    plt.title('Palm Accelerometer X')
    plt.ylabel('Acceleration (g)')
    plt.grid(True, alpha=0.3)
    plt.legend()
    
    ax2 = plt.subplot(4, 3, 2)
    plt.plot(times, raw_palm_acc[:, 1], 'g-', alpha=0.7, linewidth=1, label='Raw Acc Y')
    plt.plot(times, smoothed_palm_acc[:, 1], 'g-', linewidth=2, label='Smoothed Acc Y')
    plt.title('Palm Accelerometer Y')
    plt.ylabel('Acceleration (g)')
    plt.grid(True, alpha=0.3)
    plt.legend()
    
    ax3 = plt.subplot(4, 3, 3)
    plt.plot(times, raw_palm_acc[:, 2], 'b-', alpha=0.7, linewidth=1, label='Raw Acc Z')
    plt.plot(times, smoothed_palm_acc[:, 2], 'b-', linewidth=2, label='Smoothed Acc Z')
    plt.title('Palm Accelerometer Z')
    plt.ylabel('Acceleration (g)')
    plt.grid(True, alpha=0.3)
    plt.legend()
    
    # Gyroscope plots
    ax4 = plt.subplot(4, 3, 4)
    plt.plot(times, raw_palm_gyro[:, 0], 'r-', alpha=0.7, linewidth=1, label='Raw Gyro X')
    plt.plot(times, smoothed_palm_gyro[:, 0], 'r-', linewidth=2, label='Smoothed Gyro X')
    plt.title('Palm Gyroscope X')
    plt.ylabel('Angular Velocity (deg/s)')
    plt.grid(True, alpha=0.3)
    plt.legend()
    
    ax5 = plt.subplot(4, 3, 5)
    plt.plot(times, raw_palm_gyro[:, 1], 'g-', alpha=0.7, linewidth=1, label='Raw Gyro Y')
    plt.plot(times, smoothed_palm_gyro[:, 1], 'g-', linewidth=2, label='Smoothed Gyro Y')
    plt.title('Palm Gyroscope Y')
    plt.ylabel('Angular Velocity (deg/s)')
    plt.grid(True, alpha=0.3)
    plt.legend()
    
    ax6 = plt.subplot(4, 3, 6)
    plt.plot(times, raw_palm_gyro[:, 2], 'b-', alpha=0.7, linewidth=1, label='Raw Gyro Z')
    plt.plot(times, smoothed_palm_gyro[:, 2], 'b-', linewidth=2, label='Smoothed Gyro Z')
    plt.title('Palm Gyroscope Z')
    plt.ylabel('Angular Velocity (deg/s)')
    plt.grid(True, alpha=0.3)
    plt.legend()
    
    # Magnetometer plots
    ax7 = plt.subplot(4, 3, 7)
    plt.plot(times, raw_palm_mag[:, 0], 'r-', alpha=0.7, linewidth=1, label='Raw Mag X')
    plt.plot(times, smoothed_palm_mag[:, 0], 'r-', linewidth=2, label='Smoothed Mag X')
    plt.title('Palm Magnetometer X')
    plt.ylabel('Magnetic Field (µT)')
    plt.xlabel('Time (s)')
    plt.grid(True, alpha=0.3)
    plt.legend()
    
    ax8 = plt.subplot(4, 3, 8)
    plt.plot(times, raw_palm_mag[:, 1], 'g-', alpha=0.7, linewidth=1, label='Raw Mag Y')
    plt.plot(times, smoothed_palm_mag[:, 1], 'g-', linewidth=2, label='Smoothed Mag Y')
    plt.title('Palm Magnetometer Y')
    plt.ylabel('Magnetic Field (µT)')
    plt.xlabel('Time (s)')
    plt.grid(True, alpha=0.3)
    plt.legend()
    
    ax9 = plt.subplot(4, 3, 9)
    plt.plot(times, raw_palm_mag[:, 2], 'b-', alpha=0.7, linewidth=1, label='Raw Mag Z')
    plt.plot(times, smoothed_palm_mag[:, 2], 'b-', linewidth=2, label='Smoothed Mag Z')
    plt.title('Palm Magnetometer Z')
    plt.ylabel('Magnetic Field (µT)')
    plt.xlabel('Time (s)')
    plt.grid(True, alpha=0.3)
    plt.legend()
    
    # ========================
    # 2. Raw vs Smoothed Euler Angles (bottom row)
    # ========================
    
    ax10 = plt.subplot(4, 3, 10)
    plt.plot(times, raw_euler[:, 0], 'r-', alpha=0.7, linewidth=1, label='Raw Roll')
    plt.plot(times, smoothed_euler[:, 0], 'r-', linewidth=2, label='Smoothed Roll')
    plt.title('Euler Roll Angle')
    plt.ylabel('Angle (degrees)')
    plt.xlabel('Time (s)')
    plt.grid(True, alpha=0.3)
    plt.legend()
    
    ax11 = plt.subplot(4, 3, 11)
    plt.plot(times, raw_euler[:, 1], 'g-', alpha=0.7, linewidth=1, label='Raw Pitch')
    plt.plot(times, smoothed_euler[:, 1], 'g-', linewidth=2, label='Smoothed Pitch')
    plt.title('Euler Pitch Angle')
    plt.ylabel('Angle (degrees)')
    plt.xlabel('Time (s)')
    plt.grid(True, alpha=0.3)
    plt.legend()
    
    ax12 = plt.subplot(4, 3, 12)
    plt.plot(times, raw_euler[:, 2], 'b-', alpha=0.7, linewidth=1, label='Raw Yaw')
    plt.plot(times, smoothed_euler[:, 2], 'b-', linewidth=2, label='Smoothed Yaw')
    plt.title('Euler Yaw Angle')
    plt.ylabel('Angle (degrees)')
    plt.xlabel('Time (s)')
    plt.grid(True, alpha=0.3)
    plt.legend()
    
    plt.tight_layout()
    plt.suptitle(f'Live Simulation Data Analysis - {len(data)} samples over {times[-1]:.2f}s', 
                 fontsize=16, y=0.98)
    plt.show()
    
    # ========================
    # Create second figure: Comparison between Smoothed Accelerometer and Smoothed Euler Angles
    # ========================
    
    fig2 = plt.figure(figsize=(15, 10))
    
    # Convert accelerometer data to angles for comparison
    acc_roll = np.arctan2(smoothed_palm_acc[:, 1], smoothed_palm_acc[:, 2]) * 180 / np.pi
    acc_pitch = np.arctan2(-smoothed_palm_acc[:, 0], 
                          np.sqrt(smoothed_palm_acc[:, 1]**2 + smoothed_palm_acc[:, 2]**2)) * 180 / np.pi
    
    # Roll comparison
    ax1 = plt.subplot(2, 2, 1)
    plt.plot(times, acc_roll, 'b-', linewidth=2, alpha=0.7, label='Accel-derived Roll')
    plt.plot(times, smoothed_euler[:, 0], 'r-', linewidth=2, label='Quaternion-derived Roll')
    plt.title('Roll Angle Comparison')
    plt.ylabel('Angle (degrees)')
    plt.xlabel('Time (s)')
    plt.grid(True, alpha=0.3)
    plt.legend()
    
    # Pitch comparison
    ax2 = plt.subplot(2, 2, 2)
    plt.plot(times, acc_pitch, 'b-', linewidth=2, alpha=0.7, label='Accel-derived Pitch')
    plt.plot(times, smoothed_euler[:, 1], 'r-', linewidth=2, label='Quaternion-derived Pitch')
    plt.title('Pitch Angle Comparison')
    plt.ylabel('Angle (degrees)')
    plt.xlabel('Time (s)')
    plt.grid(True, alpha=0.3)
    plt.legend()
    
    # Combined accelerometer magnitude
    ax3 = plt.subplot(2, 2, 3)
    acc_magnitude = np.sqrt(np.sum(smoothed_palm_acc**2, axis=1))
    plt.plot(times, acc_magnitude, 'g-', linewidth=2, label='Acceleration Magnitude')
    plt.axhline(y=1.0, color='k', linestyle='--', alpha=0.5, label='1g Reference')
    plt.title('Accelerometer Magnitude')
    plt.ylabel('Acceleration (g)')
    plt.xlabel('Time (s)')
    plt.grid(True, alpha=0.3)
    plt.legend()
    
    # Angular velocity magnitude
    ax4 = plt.subplot(2, 2, 4)
    gyro_magnitude = np.sqrt(np.sum(smoothed_palm_gyro**2, axis=1))
    plt.plot(times, gyro_magnitude, 'm-', linewidth=2, label='Angular Velocity Magnitude')
    plt.title('Gyroscope Magnitude')
    plt.ylabel('Angular Velocity (deg/s)')
    plt.xlabel('Time (s)')
    plt.grid(True, alpha=0.3)
    plt.legend()
    
    plt.tight_layout()
    plt.suptitle('Sensor Data Analysis and Comparisons', fontsize=16, y=0.98)
    plt.show()
    
    # Print summary statistics
    print(f"\n=== Data Summary ===")
    print(f"Recording duration: {times[-1]:.2f} seconds")
    print(f"Sample rate: {len(times) / times[-1]:.1f} Hz")
    print(f"Total samples: {len(times)}")
    
    print(f"\n=== Smoothing Effectiveness ===")
    for axis, name in enumerate(['Roll', 'Pitch', 'Yaw']):
        raw_std = np.std(raw_euler[:, axis])
        smooth_std = np.std(smoothed_euler[:, axis])
        improvement = ((raw_std - smooth_std) / raw_std) * 100
        print(f"{name}: Raw std = {raw_std:.2f}°, Smoothed std = {smooth_std:.2f}° ({improvement:.1f}% improvement)")

# -------------------------
# Entry point
# -------------------------
if __name__ == "__main__":
    try:
        result = asyncio.run(main())  # Single event loop for everything
    except KeyboardInterrupt:
        print(f"\n=== PROGRAM INTERRUPTED BY USER (Ctrl+C) ===")
        print("Attempting to save any available data...")
        # Try to save data if possible
        try:
            # Import necessary modules
            import numpy as np
            import csv
            import time
            import os
            
            # Check for existing data files that might have been partially written
            import glob
            recent_files = glob.glob("live_simulation_data_*.csv") + glob.glob("output*.csv")
            if recent_files:
                print(f"Found existing data files: {', '.join(recent_files[-3:])}")  # Show last 3 files
            else:
                print("No existing data files found to recover.")
        except Exception as save_error:
            print(f"Could not save emergency data: {save_error}")
        
        # Give time for bluetooth background threads to clean up
        try:
            import asyncio
            import time
            print("Cleaning up Bluetooth connections...")
            time.sleep(0.5)  # Give background threads time to finish
        except:
            pass
            
        print("Program terminated by user.")
    except Exception as e:
        print(f"\n=== PROGRAM TERMINATION ({type(e).__name__}: {e}) ===")
        print("Attempting to save any available data...")
        # Try to save data if possible
        try:
            # Import necessary modules
            import numpy as np
            import csv
            import time
            import os
            
            # Check for existing data files that might have been partially written
            import glob
            recent_files = glob.glob("live_simulation_data_*.csv") + glob.glob("output*.csv")
            if recent_files:
                print(f"Found existing data files: {', '.join(recent_files[-3:])}")  # Show last 3 files
            else:
                print("No existing data files found to recover.")
        except Exception as save_error:
            print(f"Could not save emergency data: {save_error}")
        
        print("Program terminated.")
    

