# hand_pipeline.py
import numpy as np
import asyncio
from hand import Hand
from bluetoothUtils import send_command, get_full_hand_frame_async

# Calibration storage
splaySamples = []
fistSamples = []

async def calibrate_position(prompt, command, num_samples=50):
    """Calibrate a hand position (splay or fist)."""
    print(prompt)

    await asyncio.to_thread(input, "Press Enter to start...")

    await send_command(command)

    if command == "CALIB1":
        await asyncio.sleep(10)  # longer wait for splay

    samples = []
    for _ in range(num_samples):
        frame = await get_full_hand_frame_async()  # waits until a frame is available
        samples.append(frame)
        # print(_, end='\r')

    await send_command(command)  # stop calibration pose
    return np.array(samples)


async def run_calibration(hand):
    """Run full splay and fist calibration."""
    global splaySamples, fistSamples

    splaySamples = await calibrate_position(
        "Calibrating splay position. Place palm flat and hold still.", 
        command="CALIB1"
    )
    print("Splay position recorded.")

    fistSamples = await calibrate_position(
        "Calibrating fist position. Make a fist and hold still.", 
        command="CALIB2"
    )
    print("Fist position recorded.")

    hand.calibrate(splaySamples, fistSamples)
    print("Calibration complete.")

    return hand
