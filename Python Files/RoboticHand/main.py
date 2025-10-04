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

from handPipeline import run_calibration
import asyncio
import time
import pybullet as p
import pybullet_data
import os
from bluetoothUtils import connect_ble, disconnect_ble, get_full_hand_frame_async, send_command
import hand  # your hand module

# -------------------------
# PyBullet setup
# -------------------------
p.connect(p.GUI)
p.setAdditionalSearchPath(pybullet_data.getDataPath())

urdf_dir = r"H:\Y4 S2\Skripsie\SkripsieCode\TestRig\Python\GeorgeControl"
urdf_path = os.path.join(urdf_dir, "GeorgeHands.urdf")
robot = p.loadURDF(urdf_path, useFixedBase=True)

# -------------------------
# Helper to send angles
# -------------------------
def set_hand_joint_angles(angles_dict):
    for joint_index, angle in angles_dict.items():
        p.setJointMotorControl2(
            bodyUniqueId=robot,
            jointIndex=joint_index,
            controlMode=p.POSITION_CONTROL,
            targetPosition=angle,
            force=5.0
        )

# -------------------------
# Async calibration
# -------------------------
# async def run_calibration(hand_obj):
#     print("Calibrating splay position. Place palm flat and hold still.")
#     await asyncio.to_thread(input, "Press Enter to start...")
#     await send_command("CALIBRATE")

#     splay_samples = []
#     for _ in range(100):
#         frame = await get_full_hand_frame_async()
#         splay_samples.append(frame)

#     print("Calibrating fist position. Make a fist and hold still.")
#     await asyncio.to_thread(input, "Press Enter to start...")
#     await send_command("CALIBRATE")

#     fist_samples = []
#     for _ in range(100):
#         frame = await get_full_hand_frame_async()
#         fist_samples.append(frame)

#     # You can store or process these samples in hand_obj as needed
#     return hand_obj

# -------------------------
# Main async loop
# -------------------------
async def main():
    # 1. Connect BLE
    if not await connect_ble():
        return

    # 2. Create hand object
    hand = hand.Hand(200)

    # 3. Run calibration
    hand = await run_calibration(hand)

    print("Starting live hand simulation. Press Ctrl+C to stop.")

    try:
        while True:
            frame = await get_full_hand_frame_async()
            if frame is not None:
                joint_angles = hand_obj.frame_to_joint_angles(frame)
                set_hand_joint_angles(joint_angles)

            p.stepSimulation()
            await asyncio.sleep(1/240)  # Non-blocking sleep for event loop

    except KeyboardInterrupt:
        print("Stopping simulation.")
    finally:
        await disconnect_ble()
        p.disconnect()

# -------------------------
# Entry point
# -------------------------
if __name__ == "__main__":
    asyncio.run(main())  # Single event loop for everything