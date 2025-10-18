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
fistSamples = []
rollSamples = []
flexSamples = []

async def calibrate_position(prompt, command, num_samples=200):
    print(prompt)
    await asyncio.to_thread(input, "Press Enter to start...")  # non-blocking input

    await send_command(command)

    samples = []
    for _ in range(num_samples):
        frame = await get_full_hand_frame_async()
        samples.append(frame)

    await send_command(command)  
    return np.array(samples)

async def run_calibration(hand):
    """Run full splay and fist calibration."""
    global splaySamples, fistSamples, rollSamples, flexSamples

    splaySamples = await calibrate_position("Calibrating splay position. Place palm flat and hold still.", command="CALIB1")
    print("Splay position recorded.")

    rollSamples = await calibrate_position("Calibrating roll position. Hand-shake position, hold still.", command="CALIB2")
    print("Fist position recorded.")

    flexSamples = await calibrate_position("Calibrating flex position. High-five position, hold still.", command="CALIB2")
    print("Fist position recorded.")
    
    fistSamples = await calibrate_position("Calibrating fist position. Make a fist and hold still.", command="CALIB2")
    print("Fist position recorded.")

    hand.calibrate(splaySamples, fistSamples, rollSamples, flexSamples)

    print("Calibration complete.")
    return hand
