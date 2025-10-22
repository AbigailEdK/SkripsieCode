# PSEUDO CODE:
# -----------------------------------------------------------------------------------------------------------------------------------------
# -- START UP --
# * Initialize serial/bluetooth communication with robotic hand
# * Send command to calibrate sensors according to closed fist:
# * Receive sensor data from robotic hand : 39 total values
#    ax,ay,az,gx,gy,gz,mx,my,mz,ax,ay,az,gx,gy,gz,ax,ay,az,gx,gy,gz,ax,ay,az,gx,gy,gz,ax,ay,az,gx,gy,gz,ax,ay,az,gx,gy,gz*
#   |--------------------------|-----------------|-----------------|-----------------|-----------------|-----------------|
#   |          PALM            |       F1        |       F2        |        F3       |       F4        |       F5        |    
# * Take many samples and average to get calibration positions, store closed fist values as minimum position values
# * Send command to calibrate sensors according to closed fist:
# * Receive sensor data from robotic hand : 39 total values
#    ax,ay,az,gx,gy,gz,mx,my,mz,ax,ay,az,gx,gy,gz,ax,ay,az,gx,gy,gz,ax,ay,az,gx,gy,gz,ax,ay,az,gx,gy,gz,ax,ay,az,gx,gy,gz*
#   |--------------------------|-----------------|-----------------|-----------------|-----------------|-----------------|
#   |          PALM            |       F1        |       F2        |        F3       |       F4        |       F5        |    
# * Take many samples and average to get calibration positions, store closed fist values as minimum position values
# * Send command to start streaming sensor data
# * Initialize Madgwick filter for sensor fusion
# * Set up data structures to hold incoming sensor data and computed orientations
# 
# -- RUN CONTINUOUSLY --
# * Receive sensor data from robotic hand : 39 total values
#    ax,ay,az,gx,gy,gz,mx,my,mz,ax,ay,az,gx,gy,gz,ax,ay,az,gx,gy,gz,ax,ay,az,gx,gy,gz,ax,ay,az,gx,gy,gz,ax,ay,az,gx,gy,gz*
#   |--------------------------|-----------------|-----------------|-----------------|-----------------|-----------------|
#   |          PALM            |       F1        |       F2        |        F3       |       F4        |       F5        |           
# * Separate sensor data into individual finger data
# * Apply Madgwick filter to each finger's data to get orientation (quaternion)
# * Use palm as reference frame to calculate relative orientation of each finger
# * Convert quaternion to Euler angles (roll, pitch, yaw) for each finger
# -----------------------------------------------------------------------------------------------------------------------------------------

# ------ Import libraries ------ 

from handPipeline import run_calibration, load_calibration_from_csv
import asyncio
import time
import pybullet as p
import pybullet_data
import os
from bluetoothUtils import connect_ble, disconnect_ble, get_full_hand_frame_async, send_command
from hand import Hand
import numpy as np
import collections

# -------------------------
# PyBullet setup
# -------------------------
p.connect(p.GUI) # Open simulation with GUI
p.setAdditionalSearchPath(pybullet_data.getDataPath()) # To load other files from pybullet_data

urdf_dir = r"H:\Y4 S2\Skripsie\SkripsieCode\TestRig\Python\GeorgeControl"
# urdf_dir = r"/Users/abigail/Desktop/Skripsie Code/TestRig/Python/GeorgeControl"
urdf_path = os.path.join(urdf_dir, "GeorgeHands.urdf")
robot = p.loadURDF(urdf_path, useFixedBase=True)
debug = True
# debug = False

# for i in range(p.getNumJoints(robot)):
#     info = p.getJointInfo(robot, i)
#     print(i, info[1].decode())  # prints index and joint name

# for i in range(p.getNumJoints(robot)):
#     info = p.getJointInfo(robot, i)
#     joint_name = info[1].decode()
#     parent_frame_pos = info[14]  # parent frame position
#     parent_frame_orn = info[15]  # parent frame orientation (quaternion)
#     print(f"Joint {i}: {joint_name}, parent_frame_pos={parent_frame_pos}, parent_frame_orn={parent_frame_orn}")

# for i in range(p.getNumJoints(robot)):
#     pos, orn = p.getLinkState(robot, i)[4:6]
#     p.addUserDebugLine(pos, pos + np.array([0.05,0,0]), [1,0,0], 2)
#     p.addUserDebugLine(pos, pos + np.array([0,0.05,0]), [0,1,0], 2)
#     p.addUserDebugLine(pos, pos + np.array([0,0,0.05]), [0,0,1], 2)

# -------------------------
# Helper to send angles
# -------------------------
def set_hand_joint_angles(angles_dict):
    for joint_index, angle in angles_dict.items():
        p.setJointMotorControl2( # sends a command to the PyBullet motor at each joint:
            bodyUniqueId=robot,
            jointIndex=joint_index, 
            controlMode=p.POSITION_CONTROL, # move the joint to a specific angle 
            targetPosition=angle, # the desired rotation
            force=5.0 # maximum torque the motor can apply to reach the target
        )

# -------------------------
# Main async loop
# -------------------------
async def main():
    hand = Hand(100)
    currentSimFrames = []
    currentSimTimes = []

    if debug == True:
        hand = load_calibration_from_csv(hand) # Existing data
        return
    else:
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
    asyncio.run(main())  # Single event loop for everything