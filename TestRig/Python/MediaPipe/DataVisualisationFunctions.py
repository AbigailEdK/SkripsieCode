import os
import pandas as pd
import numpy as np
from scipy.spatial.transform import Rotation as R
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
# from mpl_toolkits.mplot3d import Axes3D


def animate_hand(hand_data, interval=1):
    palm_quats = hand_data["Palm"]
    fingers = hand_data["Fingers"]

    fig = plt.figure()
    ax = fig.add_subplot(111, projection='3d')
    ax.set_xlim([-0.2,0.2]); ax.set_ylim([-0.2,0.2]); ax.set_zlim([0,0.2])
    ax.set_xlabel('X'); ax.set_ylabel('Y'); ax.set_zlabel('Z')

    # Simple palm square
    palm_size = 0.05
    palm_points = np.array([[-palm_size,-palm_size,0],[palm_size,-palm_size,0],
                            [palm_size,palm_size,0],[-palm_size,palm_size,0]])
    palm_line, = ax.plot([], [], [], 'o-', color='blue', lw=2)
    finger_lines = [ax.plot([],[],[], 'o-', color='red', lw=2)[0] for _ in range(5)]

    def update(frame):
        q = palm_quats[frame]
        r = R.from_quat([q[0],q[1],q[2],q[3]])
        rotated_palm = r.apply(palm_points)
        x = np.append(rotated_palm[:,0], rotated_palm[0,0])
        y = np.append(rotated_palm[:,1], rotated_palm[0,1])
        z = np.append(rotated_palm[:,2], rotated_palm[0,2])
        palm_line.set_data(x,y)
        palm_line.set_3d_properties(z)

        palm_center = rotated_palm.mean(axis=0)
        for i in range(5):
            finger_pos = palm_center + r.apply(fingers[i][frame])
            finger_lines[i].set_data([palm_center[0], finger_pos[0]],
                                     [palm_center[1], finger_pos[1]])
            finger_lines[i].set_3d_properties([palm_center[2], finger_pos[2]])
        return [palm_line] + finger_lines

    ani = FuncAnimation(fig, update, frames=len(palm_quats), interval=interval, blit=False)
    plt.show()