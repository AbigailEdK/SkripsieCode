import xml.etree.ElementTree as ET
import argparse

def index_joints(urdf_file):
    """
    Parses a URDF file and returns a dictionary of joint names and their indices.
    """
    tree = ET.parse(urdf_file)
    root = tree.getroot()

    joints = {}
    for idx, joint in enumerate(root.findall('joint')):
        name = joint.get('name')
        joints[name] = idx

    return joints

def main():
    parser = argparse.ArgumentParser(description="Index joints from a URDF file")
    parser.add_argument("urdf_file", 
    nargs='?',  # Makes it optional
    default=r"H:\Y4 S2\Skripsie\SkripsieCode\TestRig\Python\george_v0_new_hands\george_v0_new_hands.urdf",
    help="Path to the URDF file")
    args = parser.parse_args()

    joints = index_joints(args.urdf_file)
    print("Indexed Joints:")
    for name, idx in joints.items():
        print(f"{idx}: {name}")

if __name__ == "__main__":
    main()
