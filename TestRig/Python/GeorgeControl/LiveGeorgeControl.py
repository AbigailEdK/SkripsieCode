# =======================================================
# ------- Functions to control George's hand live ------- 
# =======================================================

import pybullet as p
import pybullet_data
import time
import os

# right_hand_joints = {
#     39: "right_wrist_rotation",
#     40: "right_wrist_flexion",
#     41: "right_index_proximal",
#     42: "right_index_inter",
#     43: "right_index_distal",
#     44: "right_middle_proximal",
#     45: "right_middle_inter",
#     46: "right_middle_distal",
#     47: "right_ring_proximal",
#     48: "right_ring_inter",
#     49: "right_ring_distal",
#     50: "right_pinky_proximal",
#     51: "right_pinky_inter",
#     52: "right_pinky_distal",
#     53: "right_thumb_rotation",
#     54: "right_thumb_proximal",
#     55: "right_thumb_distal",
# }

# --- Helper function to set angles ---
def set_hand_joint_angles(angles_dict, robot):
    """
    angles_dict = {joint_index: target_angle_in_radians, ...}

    Example:
    ----------------------------
    test_angles = {
    39: 0.0,   # wrist rotation
    40: 0.2,   # wrist flexion
    41: 0.5, 42: 0.4, 43: 0.3,  # index finger
    44: 0.5, 45: 0.4, 46: 0.3,  # middle finger
    47: 0.5, 48: 0.4, 49: 0.3,  # ring finger
    50: 0.5, 51: 0.4, 52: 0.3,  # pinky
    53: 0.3, 54: 0.4, 55: 0.2,  # thumb
    }
    """
    for joint_index, angle in angles_dict.items():
        p.setJointMotorControl2(
            bodyUniqueId=robot,
            jointIndex=joint_index,
            controlMode=p.POSITION_CONTROL,
            targetPosition=angle,
            force=5.0
        )
