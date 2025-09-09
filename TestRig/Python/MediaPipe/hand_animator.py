'''
Hand animation from recorded CSV using Matplotlib.
'''

import pandas as pd
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from mpl_toolkits.mplot3d import Axes3D
import os

script_dir = os.path.dirname(os.path.abspath(__file__))
csv_file = os.path.join(script_dir, "hand_recording.csv")

# Load CSV
df = pd.read_csv(csv_file)

# ----------------------------
# Extract landmarks
# ----------------------------
# Automatically detect all LM points in the CSV
points = sorted(set(col.split("_")[0] for col in df.columns if "_" in col))

# ----------------------------
# Set up figure and 3D axes
# ----------------------------
fig = plt.figure()
ax = fig.add_subplot(111, projection='3d')
ax.set_xlim([df.filter(like="_x").min().min() - 0.1, df.filter(like="_x").max().max() + 0.1])
ax.set_ylim([df.filter(like="_y").min().min() - 0.1, df.filter(like="_y").max().max() + 0.1])
ax.set_zlim([df.filter(like="_z").min().min() - 0.1, df.filter(like="_z").max().max() + 0.1])
ax.set_xlabel("X")
ax.set_ylabel("Y")
ax.set_zlabel("Z")
ax.set_title("Hand Animation")

# Plot elements: lines between landmarks
lines = []
# Wrist (LM0) to each fingertip
connections = [
    (0, 1),  # Wrist -> Thumb tip
    (0, 2),  # Wrist -> Index tip
    (0, 3),  # Wrist -> Middle tip
    (0, 4),  # Wrist -> Ring tip
    (0, 5),  # Wrist -> Pinky tip
]


for _ in connections:
    line, = ax.plot([], [], [], 'o-', lw=2, color='blue')
    lines.append(line)

# ----------------------------
# Update function
# ----------------------------
def update(frame):
    # Extract XYZ for all points at this frame
    x = [df[f"{p}_x"].iloc[frame] for p in points]
    y = [df[f"{p}_y"].iloc[frame] for p in points]
    z = [df[f"{p}_z"].iloc[frame] for p in points]

    for i, (start, end) in enumerate(connections):
        lines[i].set_data([x[start], x[end]], [y[start], y[end]])
        lines[i].set_3d_properties([z[start], z[end]])
    
    return lines

# ----------------------------
# Run animation
# ----------------------------
# Keep reference so it's not garbage collected
global ani
ani = FuncAnimation(fig, update, frames=len(df), interval=50, blit=False)

plt.show()
