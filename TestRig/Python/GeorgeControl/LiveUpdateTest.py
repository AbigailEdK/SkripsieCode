import pybullet as p
import pybullet_data
import time
import os
import threading

# -------------------------
# PyBullet setup
# -------------------------
p.connect(p.GUI)
p.setAdditionalSearchPath(pybullet_data.getDataPath())

urdf_dir = r"H:\Y4 S2\Skripsie\SkripsieCode\TestRig\Python\GeorgeControl"
urdf_path = os.path.join(urdf_dir, "GeorgeHands.urdf")

robot = p.loadURDF(urdf_path, useFixedBase=True)

# Joint mapping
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

# Shared live-updating dictionary
live_joint_angles = {j: 0.0 for j in right_hand_joints.keys()}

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
# Example updater thread
# (simulate external updates)
# -------------------------
def fake_data_updater():
    """Updates the live dictionary with some oscillating motion"""
    import math
    while True:
        t = time.time()
        live_joint_angles[40] = 0.5 * math.sin(t)   # wrist flexion oscillates
        live_joint_angles[41] = 0.3 * math.sin(2*t) # index finger moves
        time.sleep(0.000000000001)  # 100 Hz update rate

threading.Thread(target=fake_data_updater, daemon=True).start()

# -------------------------
# Main simulation loop
# -------------------------
while True:
    # read latest dictionary values and apply them
    set_hand_joint_angles(live_joint_angles)

    p.stepSimulation()
    time.sleep(1/240)  # physics step
