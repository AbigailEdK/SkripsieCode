'''
Live hand animation using MediaPipe and Matplotlib.
'''

import cv2
import mediapipe as mp
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

# ----------------------------
# Mediapipe setup
# ----------------------------
mp_hands = mp.solutions.hands
hands = mp_hands.Hands(
    static_image_mode=False,
    max_num_hands=1,
    min_detection_confidence=0.5,
    min_tracking_confidence=0.5
)

# Anchors: wrist (0) and fingertips
anchors = [0, 4, 8, 12, 16, 20]

# Webcam
cap = cv2.VideoCapture(0, cv2.CAP_DSHOW)

# ----------------------------
# Matplotlib 3D figure
# ----------------------------
fig = plt.figure()
ax = fig.add_subplot(111, projection="3d")
ax.set_xlim([0, 1])
ax.set_ylim([0, 1])
ax.set_zlim([0, 1])
ax.set_xlabel("X")
ax.set_ylabel("Y")
ax.set_zlabel("Z")
ax.set_title("Live Hand Animation")

# One line per fingertip connection
lines = []
for _ in anchors[1:]:  # wrist -> each fingertip
    line, = ax.plot([], [], [], "o-", lw=2, color="blue")
    lines.append(line)

# ----------------------------
# Update function
# ----------------------------
def update(frame):
    ret, img = cap.read()
    if not ret:
        return lines

    img_rgb = cv2.cvtColor(cv2.flip(img, 1), cv2.COLOR_BGR2RGB)
    results = hands.process(img_rgb)

    if results.multi_hand_landmarks:
        hand_landmarks = results.multi_hand_landmarks[0]

        # Extract xyz of anchors
        xyz = [(hand_landmarks.landmark[i].x,
                hand_landmarks.landmark[i].y,
                hand_landmarks.landmark[i].z) for i in anchors]

        wrist = xyz[0]
        for i, fingertip in enumerate(xyz[1:]):
            lines[i].set_data([wrist[0], fingertip[0]], [wrist[1], fingertip[1]])
            lines[i].set_3d_properties([wrist[2], fingertip[2]])

    return lines

# ----------------------------
# Run animation
# ----------------------------
ani = FuncAnimation(fig, update, interval=50, blit=False)
plt.show()

cap.release()
