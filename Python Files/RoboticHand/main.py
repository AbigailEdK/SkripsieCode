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
from bluetoothUtils import connect_ble, disconnect_ble, send_command, get_full_hand_frame_async 
from hand import Hand 

# -------------------------
# PyBullet setup
# -------------------------
p.connect(p.GUI)
p.setAdditionalSearchPath(pybullet_data.getDataPath())

# urdf_dir = r"H:\Y4 S2\Skripsie\SkripsieCode\TestRig\Python\GeorgeControl"
urdf_dir = r"/Users/abigail/Desktop/Skripsie Code/TestRig/Python/GeorgeControl"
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
# Main async loop (fixed)
# -------------------------

async def process_frames(hand):
    """Continuously process incoming hand frames in a separate async task."""
    while True:
        frame = await get_full_hand_frame_async()
        if frame:
            # Offload heavy calculations to a thread
            joint_angles = await asyncio.to_thread(hand.frame_to_joint_angles, frame)
            set_hand_joint_angles(joint_angles)
        await asyncio.sleep(0.0005)  # small sleep to yield to event loop


async def main():
    # 1. Connect BLE
    if not await connect_ble():
        return

    # 2. Create hand object
    hand = Hand(200)

    # 3. Run calibration
    hand = await run_calibration(hand)

    print("Ready for live data capture.")
    input("Press Enter to start streaming...")  # blocking input before streaming

    # 4. Start BLE streaming
    await send_command("POLL")

    # 5. Start frame processing as a background task
    asyncio.create_task(process_frames(hand))

    try:
        # 6. Run PyBullet simulation loop
        while True:
            p.stepSimulation()
            await asyncio.sleep(0.005)  # yield to BLE event loop
    except KeyboardInterrupt:
        print("Stopping simulation.")
    finally:
        # 7. Stop BLE streaming and disconnect
        await send_command("STOP")  # optional: stop streaming if supported
        await disconnect_ble()
        p.disconnect()


# -------------------------
# Entry point
# -------------------------
if __name__ == "__main__":
    asyncio.run(main())
