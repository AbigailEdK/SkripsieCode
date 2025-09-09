'''
Hand tracking and recording using MediaPipe.
'''

import cv2
import mediapipe as mp
import csv
import os

# Initialize MediaPipe Hands
mp_hands = mp.solutions.hands
mp_drawing = mp.solutions.drawing_utils

hands = mp_hands.Hands(
    static_image_mode=False,
    max_num_hands=2,
    min_detection_confidence=0.5,
    min_tracking_confidence=0.5
)

cap = cv2.VideoCapture(0, cv2.CAP_DSHOW)


# Landmarks to record (example: WRIST=0, INDEX_FINGER_TIP=8, MIDDLE_FINGER_TIP=12)
anchors = [0, 4, 8, 12, 16, 20] # record all finger tips and wrist

recorded_data = []
recording = False
print("Press 'r' to start recording, 's' to stop, ESC to quit.")

while cap.isOpened():
    ret, frame = cap.read()
    if not ret:
        break

    image = cv2.cvtColor(cv2.flip(frame, 1), cv2.COLOR_BGR2RGB)
    image.flags.writeable = False
    results = hands.process(image)

    image.flags.writeable = True
    image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)

    if results.multi_hand_landmarks:
        for hand_landmarks in results.multi_hand_landmarks:
            mp_drawing.draw_landmarks(
                image, hand_landmarks, mp_hands.HAND_CONNECTIONS
            )
            if recording:
                frame_data = []
                for idx in anchors:
                    lm = hand_landmarks.landmark[idx]
                    frame_data.append((lm.x, lm.y, lm.z))
                recorded_data.append(frame_data)

    cv2.imshow('MediaPipe Hands', image)
    key = cv2.waitKey(1) & 0xFF

    if key == 27:  # ESC to quit
        break
    elif key == ord('r'):
        recording = True
        recorded_data = []  # reset previous data
        print("Recording started...")
    elif key == ord('s'):
        recording = False
        print("Recording stopped!")

cap.release()
cv2.destroyAllWindows()

script_dir = os.path.dirname(os.path.abspath(__file__))
csv_path = os.path.join(script_dir, "hand_recording.csv")

# Save data if any
if recorded_data:
    with open(csv_path, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow([f"LM{idx}_{axis}" for idx in anchors for axis in ["x", "y", "z"]])
        for frame in recorded_data:
            row = [coord for lm in frame for coord in lm]  # flatten
            writer.writerow(row)
    print(f"Recording saved to {csv_path}")
else:
    print("No data recorded.")
