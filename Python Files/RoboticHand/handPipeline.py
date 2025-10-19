# hand_pipeline.py
import numpy as np
import time
from hand import Hand
from bluetoothUtils import get_full_hand_frame, get_full_hand_frame_async, send_command
import asyncio
import time
import numpy as np

# Calibration storage
splaySamples = []
splayTimes = []
fistSamples = []
fistTimes = []
rollSamples = []
rollTimes = []
flexSamples = []
flexTimes = []

async def calibrate_position(prompt, command, num_samples=200):
    print(prompt)
    await asyncio.to_thread(input, "Press Enter to start...")

    await send_command(command)

    samples = []
    timestamps = []
    for _ in range(num_samples):
        frame = await get_full_hand_frame_async()
        samples.append(frame)
        timestamps.append(time.perf_counter())  # timestamp now

    await send_command(command)
    return np.array(samples), np.array(timestamps)

async def run_calibration(hand):
    """Run full splay and fist calibration."""
    global splaySamples, fistSamples, rollSamples, flexSamples
    global splayTimes, fistTimes, rollTimes, flexTimes

    splaySamples, splayTimes = await calibrate_position("Calibrating splay position. Place palm flat and hold still.", command="CALIB1")
    print("Splay position recorded.")

    rollSamples, rollTimes = await calibrate_position("Calibrating roll position. Hand-shake position, hold still.", command="CALIB2")
    print("Roll position recorded.")

    flexSamples, flexTimes = await calibrate_position("Calibrating flex position. High-five position, hold still.", command="CALIB2")
    print("Flex position recorded.")

    fistSamples, fistTimes = await calibrate_position("Calibrating fist position. Make a fist and hold still.", command="CALIB2")
    print("Fist position recorded.")

    hand.calibrate(splaySamples, splayTimes, fistSamples, fistTimes, rollSamples, rollTimes, flexSamples, flexTimes)

    print("Calibration complete.")
    return hand
