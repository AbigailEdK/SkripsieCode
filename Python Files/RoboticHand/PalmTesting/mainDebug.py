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
# debug = False

def set_hand_joint_angles(angles_dict):
    for joint_index, angle in angles_dict.items():
        p.setJointMotorControl2( # sends a command to the PyBullet motor at each joint:
            bodyUniqueId=robot,
            jointIndex=joint_index, 
            controlMode=p.POSITION_CONTROL, # move the joint to a specific angle 
            targetPosition=angle, # the desired rotation
            force=5.0 # maximum torque the motor can apply to reach the target
        )

def animate_quaternion_cube(hand_instance, update_interval=0.05):
    """
    Create a real-time animated cube that rotates based on quaternions from the hand class.
    
    Args:
        hand_instance: Instance of Hand class with palmQuat_WorldFrame or palmQuat_CalibratedFrame
        update_interval: Time between animation updates in seconds
    """
    
    # Import matplotlib components within the function
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d import Axes3D
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    from scipy.spatial.transform import Rotation as R
    
    def quaternion_to_rotation_matrix(q):
        """Convert quaternion [x,y,z,w] to rotation matrix"""
        return R.from_quat(q).as_matrix()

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

    # Set up the figure and 3D axis
    fig = plt.figure(figsize=(8, 8))
    ax = fig.add_subplot(111, projection='3d')
    plt.ion()  # Enable interactive mode
    
    try:
        while True:
            # Get current quaternion from hand instance
            if hasattr(hand_instance, 'palmQuat_CalibratedFrame') and hand_instance.calibrated:
                current_quat = hand_instance.palmQuat_CalibratedFrame.copy()
            elif hasattr(hand_instance, 'palmQuat_WorldFrame'):
                current_quat = hand_instance.palmQuat_WorldFrame.copy()
            else:
                # Default identity quaternion if no data available
                current_quat = np.array([0, 0, 0, 1])
            
            # Convert quaternion to rotation matrix
            try:
                rot_matrix = quaternion_to_rotation_matrix(current_quat)
            except:
                # Fallback to identity if quaternion is invalid
                rot_matrix = np.eye(3)
            
            # Plot the animated cube
            plot_animated_cube(ax, rot_matrix, scale=1.5)
            
            # Update the display
            plt.draw()
            plt.pause(update_interval)
            
    except KeyboardInterrupt:
        print("Animation stopped by user")
    except Exception as e:
        print(f"Animation error: {e}")
    finally:
        plt.ioff()  # Disable interactive mode
        plt.close()

async def setup_animate_mode():
    """Setup function for animate mode - handles BLE connection and calibration"""
    hand = Hand(100)
    
    print("Connecting to device...")
    
    # Connect to Bluetooth device
    if not await connect_ble():
        print("Failed to connect to BLE device. Exiting.")
        return None
    
    hand = await run_calibration(hand, 500) # New data
    
    print("Ready for live data capture.")
    await asyncio.to_thread(input, "Press Enter to start...")  # non-blocking input
    
    return hand

def main_animate_mode():
    """Main function for animate mode - runs matplotlib in main thread"""
    # Setup async components first
    hand = asyncio.run(setup_animate_mode())
    if hand is None:
        return
    
    # Import matplotlib components
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d import Axes3D
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    from scipy.spatial.transform import Rotation as R
    import threading
    import queue
    
    # Shared data structures
    data_queue = queue.Queue()
    stop_event = threading.Event()
    currentSimFrames = []
    currentSimTimes = []
    
    async def ble_data_collector():
        """Background thread function to collect BLE data"""
        await send_command("POLL")
        
        frame_times = collections.deque(maxlen=100)
        last_frame_time = None
        
        try:
            print("Receiving live sensor data... Close matplotlib window to stop")
            while not stop_event.is_set():
                # Get live BLE data
                frame = await get_full_hand_frame_async()
                
                if frame is not None:
                    # Measure sample rate
                    now = time.perf_counter()
                    currentSimFrames.append(frame[:9])  # Store palm data
                    currentSimTimes.append(now)
                    
                    if last_frame_time is not None:
                        dt = now - last_frame_time
                        frame_times.append(dt)
                        
                        # Update sample rate estimate
                        if len(frame_times) > 5:
                            avg_dt = sum(frame_times) / len(frame_times)
                            smoothed_freq = 1.0 / avg_dt
                            hand.update_sample_rate(smoothed_freq)
                    
                    last_frame_time = now
                    
                    # Process frame to update hand quaternions
                    hand._process_packet(frame)
                    
                    # Put latest quaternion in queue for main thread
                    try:
                        # Non-blocking put, discard if queue is full
                        data_queue.put_nowait(hand.palmQuat_CalibratedFrame if hand.calibrated else hand.palmQuat_WorldFrame)
                    except queue.Full:
                        pass  # Skip if queue is full
                
                await asyncio.sleep(0.001)  # Small delay for event loop
                
        except Exception as e:
            print(f"BLE data collection error: {e}")
        finally:
            await send_command("POLL")  # Stop polling
            await disconnect_ble()
    
    def run_ble_collector():
        """Wrapper to run async BLE collector in thread"""
        loop = asyncio.new_event_loop()
        asyncio.set_event_loop(loop)
        try:
            loop.run_until_complete(ble_data_collector())
        finally:
            loop.close()
    
    # Start BLE data collection in background thread
    ble_thread = threading.Thread(target=run_ble_collector)
    ble_thread.daemon = True
    ble_thread.start()
    
    def quaternion_to_rotation_matrix(q):
        """Convert quaternion [x,y,z,w] to rotation matrix"""
        return R.from_quat(q).as_matrix()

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

    # Set up the figure and 3D axis (matplotlib in main thread)
    fig = plt.figure(figsize=(8, 8))
    ax = fig.add_subplot(111, projection='3d')
    plt.ion()  # Enable interactive mode
    
    current_quat = np.array([0, 0, 0, 1])  # Default identity quaternion
    update_interval = 0.05
    
    try:
        while plt.fignum_exists(fig.number):  # Continue while window is open
            # Get latest quaternion from queue (non-blocking)
            try:
                while True:  # Get most recent quaternion
                    current_quat = data_queue.get_nowait()
            except queue.Empty:
                pass  # Use last quaternion if no new data
            
            # Convert quaternion to rotation matrix
            try:
                rot_matrix = quaternion_to_rotation_matrix(current_quat)
            except:
                # Fallback to identity if quaternion is invalid
                rot_matrix = np.eye(3)
            
            # Plot the animated cube
            plot_animated_cube(ax, rot_matrix, scale=1.5)
            
            # Update the display
            plt.draw()
            plt.pause(update_interval)
            
    except KeyboardInterrupt:
        print("Animation stopped by user")
    except Exception as e:
        print(f"Animation error: {e}")
    finally:
        stop_event.set()  # Signal BLE thread to stop
        plt.ioff()  # Disable interactive mode
        plt.close()
        print("Animation complete")

async def main():
    hand = Hand(100)
    currentSimFrames = []
    currentSimTimes = []

    # Choose mode: 'record' for quaternion recording, 'animation' for cube visualization, 'debug' for CSV calibration, 'live' for BLE
    mode = 'animate'  # Change this to 'animation', 'debug' or 'live' as needed
    
    if mode == 'live': # Tune beta parameter with recorded motion data
        hand.live_beta_tuning_analysis('quaternion_recording.csv')

    elif mode == 'record': # Record calibration and motion data to CSV
        import csv
        
        # Connect to Bluetooth device
        print("Connecting to Bluetooth device...")
        if not await connect_ble():
            print("Failed to connect to BLE device. Exiting.")
            return
        
        # Run calibration routine
        print("Running calibration routine...")
        hand = await run_calibration(hand)
        print("Calibration complete.")
        
        # Prepare for recording
        print("Ready to record quaternion data.")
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
                filename = f"quaternion_recording.csv"
                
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
    
    elif mode == 'animate': # Animate a cube using live BLE data
        # Exit async context and run animation in main thread
        return "animate"
            
    elif mode == 'beta': # Tune beta parameter on recorded calibration data
        hand = load_calibration_from_csv(hand, snip=300) # Existing data
        return
    
    elif mode == 'sticky': # Tune beta on calibrated data, then run something live
        hand = load_calibration_from_csv(hand, snip=300)
        hand.plotCalibrationData()
        # hand.set_beta_data_analysis('quaternion_recording.csv')
        hand.live_beta_tuning_analysis('quaternion_recording.csv')

    else:
        p.connect(p.GUI) # Open simulation with GUI
        p.setAdditionalSearchPath(pybullet_data.getDataPath()) # To load other files from pybullet_data

        # 1. Connect BLE
        if not await connect_ble():
            return
        
        # 3. Run calibration
        hand = await run_calibration(hand) # New data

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
            

# -------------------------
# Entry point
# -------------------------
if __name__ == "__main__":
    result = asyncio.run(main())  # Single event loop for everything
    
    # Handle animate mode specifically (matplotlib needs main thread)
    if result == "animate":
        main_animate_mode()