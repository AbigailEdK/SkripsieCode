import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D

# Vectors to plot
# world_x = np.array([1, 0, 0])
# world_y = np.array([0, 1, 0])
# world_z = np.array([0, 0, 1])

axes1 = np.array([1, 0, 0])
axes2 = np.array([-0.908, -0.252, -0.335]) # Roll axis: pos z
axes3 = np.array([ 0.693, -0.535, -0.483]) # Flex axis: pos y

fig = plt.figure()
ax = fig.add_subplot(111, projection='3d')

origin = np.zeros(3)

# Plot world axes in light grey
# ax.quiver(*origin, *world_x, color='lightgrey', linewidth=1, arrow_length_ratio=0.1, label='World X')
# ax.quiver(*origin, *world_y, color='lightgrey', linewidth=1, arrow_length_ratio=0.1, label='World Y')
# ax.quiver(*origin, *world_z, color='lightgrey', linewidth=1, arrow_length_ratio=0.1, label='World Z')

# Plot your three vectors
ax.quiver(*origin, *axes1, color='r', linewidth=2, arrow_length_ratio=0.1, label='Splay Axis')
ax.quiver(*origin, *axes2, color='g', linewidth=2, arrow_length_ratio=0.1, label='Roll Axis')
ax.quiver(*origin, *axes3, color='b', linewidth=2, arrow_length_ratio=0.1, label='Flex Axis')

# Set axes limits and labels
ax.set_xlim([-1, 1])
ax.set_ylim([-1, 1])
ax.set_zlim([-1, 1])
ax.set_xlabel('X')
ax.set_ylabel('Y')
ax.set_zlabel('Z')
ax.set_box_aspect([1,1,1])

ax.legend()
plt.show()
