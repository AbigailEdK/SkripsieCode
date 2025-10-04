import pybullet as p
import pybullet_data
import time
import os
import math

# --- Setup ---
p.connect(p.GUI)
p.setAdditionalSearchPath(pybullet_data.getDataPath())

# Change this to your robot's URDF path
urdf_dir = r"H:\Y4 S2\Skripsie\SkripsieCode\TestRig\Python\GeorgeControl"
urdf_path = os.path.join(urdf_dir, "GeorgeHands.urdf")

robot = p.loadURDF(urdf_path, useFixedBase=True)

# --- Define the hand joints we want to control ---
right_hand_joints = {
    39: "right_wrist_rotation",
    40: "right_wrist_flexion",
    41: "right_index_proximal",
    42: "right_index_inter",
    43: "right_index_distal",
    44: "right_middle_proximal",
    45: "right_middle_inter",
    46: "right_middle_distal",
    47: "right_ring_proximal",
    48: "right_ring_inter",
    49: "right_ring_distal",
    50: "right_pinky_proximal",
    51: "right_pinky_inter",
    52: "right_pinky_distal",
    53: "right_thumb_rotation",
    54: "right_thumb_proximal",
    55: "right_thumb_distal",
}

# --- Helper function to set angles ---
def set_hand_joint_angles(angles_dict):
    """
    angles_dict = {joint_index: target_angle_in_radians, ...}
    """
    for joint_index, angle in angles_dict.items():
        p.setJointMotorControl2(
            bodyUniqueId=robot,
            jointIndex=joint_index,
            controlMode=p.POSITION_CONTROL,
            targetPosition=angle,
            force=5.0
        )

# --- Example usage ---
# Define some test angles (all fingers slightly bent)
test_angles = {
    39: 0.0,   # wrist rotation
    40: 0.2,   # wrist flexion
    41: 0.5, 42: 0.4, 43: 0.3,  # index finger
    44: 0.5, 45: 0.4, 46: 0.3,  # middle finger
    47: 0.5, 48: 0.4, 49: 0.3,  # ring finger
    50: 0.5, 51: 0.4, 52: 0.3,  # pinky
    53: 0.3, 54: 0.4, 55: 0.2,  # thumb
}

# Apply angles
set_hand_joint_angles(test_angles)

# Run simulation
# Replace your simulation loop with this:
while True:
    # 1. Get new angles each iteration
    # (replace this with your actual data source)
    updated_angles = {
        39: 0.0,
        40: 0.2,
        41: 0.5, 42: 0.4, 43: 0.3,
        44: 0.5, 45: 0.4, 46: 0.3,
        47: 0.5, 48: 0.4, 49: 0.3,
        50: 0.5, 51: 0.4, 52: 0.3,
        53: 0.3, 54: 0.4, 55: 0.2,
    }

    # Example: animate the wrist flexion over time
    t = time.time()
    updated_angles[40] = 0.5 * math.sin(t)  # oscillate between -0.5 and +0.5

    # 2. Apply them
    set_hand_joint_angles(updated_angles)

    # 3. Step physics
    p.stepSimulation()
    time.sleep(1/240)

p.disconnect()
