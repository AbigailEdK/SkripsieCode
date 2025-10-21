# hand_pipeline.py
import numpy as np
import time
import csv
from hand import Hand
from bluetoothUtils import get_full_hand_frame, get_full_hand_frame_async, send_command
import asyncio

# Calibration storage
splaySamples = []
splayTimes = []
fistSamples = []
fistTimes = []
rollSamples = []
rollTimes = []
flexSamples = []
flexTimes = []

CSV_FILENAME = "hand_calibration.csv"

async def calibrate_position(prompt, command, num_samples=200):
    print(prompt)
    await asyncio.to_thread(input, "Press Enter to start...")

    await send_command(command)

    samples = []
    timestamps = []
    for _ in range(num_samples):
        frame = await get_full_hand_frame_async()
        samples.append(frame)
        timestamps.append(time.perf_counter())

    await send_command(command)
    return np.array(samples), np.array(timestamps)

async def run_calibration(hand):
    """Run full splay, roll, flex, and fist calibration, and save to CSV."""
    global splaySamples, fistSamples, rollSamples, flexSamples
    global splayTimes, fistTimes, rollTimes, flexTimes

    splaySamples, splayTimes = await calibrate_position(
        "Calibrating splay position. Place palm flat and hold still.", command="CALIB1"
    )
    print("Splay position recorded.")

    # rollSamples, rollTimes = await calibrate_position(
    #     "Calibrating roll position. Hand-shake position, hold still.", command="CALIB2"
    # )
    # print("Roll position recorded.")

    # flexSamples, flexTimes = await calibrate_position(
    #     "Calibrating flex position. High-five position, hold still.", command="CALIB2"
    # )
    # print("Flex position recorded.")

    # fistSamples, fistTimes = await calibrate_position(
    #     "Calibrating fist position. Make a fist and hold still.", command="CALIB2"
    # )
    # print("Fist position recorded.")

    moveSamples, moveTimes = await calibrate_position(
        "Calibrating movement data. Move hand slowly through full range of motion.", command="CALIB2"
    )
    print("Movement data recorded.")

    # Save all samples to CSV
    save_calibration_to_csv(
        CSV_FILENAME,
        splaySamples, splayTimes,
        # fistSamples, fistTimes,
        # rollSamples, rollTimes,
        # flexSamples, flexTimes,
        moveSamples, moveTimes
    )

    hand.calibrate(splaySamples, splayTimes, moveSamples, moveTimes)
    
    print("Calibration complete.")
    return hand


# def save_calibration_to_csv(filename, splay, splay_t, fist, fist_t, roll, roll_t, flex, flex_t, move, move_t):
def save_calibration_to_csv(filename, splay, splay_t, move, move_t):
    """Save all calibration samples to a CSV file."""
    with open(filename, mode='w', newline='') as f:
        writer = csv.writer(f)
        # Header
        writer.writerow(["Type", "Timestamp", *[f"Val{i}" for i in range(len(splay[0]))]])
        # Helper to write
        def write_samples(name, samples, times):
            for sample, t in zip(samples, times):
                writer.writerow([name, t, *sample])
        write_samples("splay", splay, splay_t)
        # write_samples("roll", roll, roll_t)
        # write_samples("flex", flex, flex_t)
        # write_samples("fist", fist, fist_t)
        write_samples("move", move, move_t)
    print(f"Calibration data saved to {filename}. Completing calibration.")


def load_calibration_from_csv(hand, filename = "hand_calibration.csv"):
    """Load calibration samples directly from a CSV and update global variables."""
    print(f"Loading calibration data from {filename}...")
    
    global splaySamples, fistSamples, rollSamples, flexSamples, moveSamples
    global splayTimes, fistTimes, rollTimes, flexTimes, moveTimes

    splaySamples, splayTimes = [], []
    # fistSamples, fistTimes = [], []
    # rollSamples, rollTimes = [], []
    # flexSamples, flexTimes = [], []
    moveSamples, moveTimes = [], []

    with open(filename, mode='r') as f:
        reader = csv.DictReader(f)
        for row in reader:
            name = row["Type"]
            t = float(row["Timestamp"])
            sample = np.array([float(row[f"Val{i}"]) for i in range(len(row) - 2)])
            if name == "splay":
                splaySamples.append(sample)
                splayTimes.append(t)
            # elif name == "roll":
            #     rollSamples.append(sample)
            #     rollTimes.append(t)
            # elif name == "flex":
            #     flexSamples.append(sample)
            #     flexTimes.append(t)
            # elif name == "fist":
            #     fistSamples.append(sample)
            #     fistTimes.append(t)
            elif name == "move":
                moveSamples.append(sample)
                moveTimes.append(t)

    # Convert to numpy arrays
    splaySamples, splayTimes = np.array(splaySamples), np.array(splayTimes)
    # rollSamples, rollTimes = np.array(rollSamples), np.array(rollTimes)
    # flexSamples, flexTimes = np.array(flexSamples), np.array(flexTimes)
    # fistSamples, fistTimes = np.array(fistSamples), np.array(fistTimes)
    moveSamples, moveTimes = np.array(moveSamples), np.array(moveTimes)

    # hand.calibrate(splaySamples, splayTimes, fistSamples, fistTimes, rollSamples, rollTimes, flexSamples, flexTimes, moveSamples, moveTimes)
    hand.calibrate(splaySamples, splayTimes, moveSamples, moveTimes)

    return hand
