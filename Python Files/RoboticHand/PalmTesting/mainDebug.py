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

def set_hand_joint_angles(angles_dict):
    for joint_index, angle in angles_dict.items():
        p.setJointMotorControl2( # sends a command to the PyBullet motor at each joint:
            bodyUniqueId=robot,
            jointIndex=joint_index, 
            controlMode=p.POSITION_CONTROL, # move the joint to a specific angle 
            targetPosition=angle, # the desired rotation
            force=5.0 # maximum torque the motor can apply to reach the target
        )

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

async def main():
    hand = Hand(100)
    currentSimFrames = []
    currentSimTimes = []
    global samplesToTake
    rawCalibrationFile = r"H:\Y4 S2\Skripsie\SkripsieCode\Python Files\RoboticHand\palm_calibration.csv"
    rawMotionFile = r"H:\Y4 S2\Skripsie\SkripsieCode\Python Files\RoboticHand\rawCalibrationAndMotion_recording.csv"

    user_input = await asyncio.to_thread(input, f"Enter number of samples to take for calibration (current: {samplesToTake}): ")
    try:
        samplesToTake = int(user_input.strip())
        print(f"Samples to take set to: {samplesToTake}")
    except ValueError:
        print(f"Invalid input. Using default: {samplesToTake}")
 
    # Available modes: 'recordCalibAndMotion', 'recordAndPlotRaw', 'rawSensorAnalysis', 'liveGraphAndCube', 'liveGraphs', 'liveCube', 'calibBeta', 'sticky'
    # 'recordCalibAndMotion' = record to CSV only, 'recordAndPlotRaw' = record + plot raw sensor data
    # 'rawSensorAnalysis' = interactive analysis of recorded raw sensor data with smoothing controls
    # 'liveGraphAndCube' = cube + all sensor graphs, 'liveGraphs' = 9 sensor graphs only, 'liveCube' = cube only
    mode = 'liveSimulation'  # Change this to any of the available modes
    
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
        hand = await run_calibration(hand, True, samplesToTake)
        print("Calibration complete.")
        
        # Prepare for recording
        print("Ready to record raw data.")
        await asyncio.to_thread(input, "Press Enter to START recording...")
        
        # Start data collection
        await send_command("POLL")
        
        recorded_data = []
        frame_times = collections.deque(maxlen=100)
        last_frame_time = None
        start_time = time.perf_counter()
        
        print("Recording quaternions... Press Enter to STOP recording.")
        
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
                    P, fingers = hand._unwrap_packet(frame)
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

        # 1. Connect BLE
        if not await connect_ble():
            return
        
        # 3. Run calibration
        hand = await run_calibration(hand, samplesToTake) # New data

        print("Ready for live data capture.")
        await asyncio.to_thread(input, "Press Enter to start...")  # non-blocking input

        await send_command("POLL")

        frame_times = collections.deque(maxlen=100)
        last_frame_time = None
        smoothed_freq = None
        counter = 0

        try:
            while True:
                frame = await get_full_hand_frame_async()

                if frame is not None:
                    
                    counter += 1

                    # > Measure incoming sample rate
                    now = time.perf_counter()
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
                    
                    # > Process frame and set joint angles in simulation
                    joint_angles = hand.frame_to_joint_angles(frame)
                    set_hand_joint_angles(joint_angles)

                # > Step the simulation
                p.stepSimulation()
                await asyncio.sleep(0.001)  # Non-blocking sleep for event loop

        except KeyboardInterrupt:
            print("Stopping simulation.")
            await send_command("POLL")  
            hand.append_arrays_to_csv("output.csv", np.array(currentSimFrames), np.array(currentSimTimes))
            hand.append_sim_data("output_quats.csv")
        finally:
            await disconnect_ble()
            p.disconnect()

    else:
        print(f"Unknown mode: {mode}. Exiting.")
        return   
# -------------------------
# Entry point
# -------------------------
if __name__ == "__main__":
    result = asyncio.run(main())  # Single event loop for everything
    

