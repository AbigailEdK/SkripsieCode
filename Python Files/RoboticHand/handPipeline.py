# hand_pipeline.py
import numpy as np
import time
import hand
from bluetoothUtils import get_full_hand_frame, get_full_hand_frame_async, send_command
import asyncio
import time
import numpy as np

# Calibration storage
splaySamples = []
fistSamples = []

async def calibrate_Fistposition(prompt, num_samples=100):
    print(prompt)
    await asyncio.to_thread(input, "Press Enter to start...")  # non-blocking input

    await send_command("CALIB1")  

    samples = []
    for _ in range(num_samples):
        frame = await get_full_hand_frame_async()
        samples.append(frame)

    await send_command("CALIB1")  
    return np.array(samples)

async def calibrate_Splayposition(prompt, num_samples=100):
    print(prompt)
    await asyncio.to_thread(input, "Press Enter to start...")  # non-blocking input

    await send_command("CALIB2")  

    samples = []
    for _ in range(num_samples):
        frame = await get_full_hand_frame_async()
        samples.append(frame)

    await send_command("CALIB2")  
    return np.array(samples)

def run_calibration(hand):
    """Run full splay and fist calibration."""
    global splaySamples, fistSamples

    splaySamples = calibrate_Splayposition("Calibrating splay position. Place palm flat and hold still.")
    print("Splay position recorded.")

    fistSamples = calibrate_Fistposition("Calibrating fist position. Make a fist and hold still.")
    print("Fist position recorded.")

    hand.calibrate(splaySamples, fistSamples)

    print("Calibration complete.")
    return hand
