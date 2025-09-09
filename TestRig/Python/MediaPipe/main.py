import SerialFunctions as SF
import DataVisualisationFunctions as DVF
import DataProcessing as DP 

# for ax, ay, az, gx, gy, gz in SF.stream_serial():
#     print(f"Accel[g]: {ax:.3f}, {ay:.3f}, {az:.3f} | Gyro[dps]: {gx:.3f}, {gy:.3f}, {gz:.3f}")

# for frame in SF.stream_frames('COM10'):
#     print("Palm:", frame["Palm"])
#     print("F1:", frame["F1"])
#     print("F2:", frame["F2"])
#     print("F3:", frame["F3"])
#     print("F4:", frame["F4"])
#     print("F5:", frame["F5"])

# for frame in SF.stream_csv("fake_hand_wave.csv"):
#     print(frame)   # dict with Palm + F1..F5

DP.compute_hand_quaternions("hand_recording.csv", "hand_quaternions.csv")
hand_data = DP.load_hand_quaternions("hand_quaternions.csv")
hand_data_smooth = DP.smooth_hand_data(hand_data, window_length=7, polyorder=2)
hand_data_fine = DP.interpolate_hand_data(hand_data_smooth, factor=5)
DVF.animate_hand(hand_data_fine)