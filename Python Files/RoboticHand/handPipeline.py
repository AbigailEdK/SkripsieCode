# hand_pipeline.py
import numpy as np
import asyncio
from hand import Hand
from bluetoothUtils import send_command, hand_frame_buffer, hand_frame_lock, get_full_hand_frame

# Calibration storage
splaySamples = []
fistSamples = []

async def calibrate_position(prompt, command, num_samples=50):
    """Calibrate a hand position (splay or fist)."""
    print(prompt)
    await asyncio.to_thread(input, "Press Enter to start...")

    await send_command(command)

    samples = []
    for _ in range(num_samples):
        frame = None
        while frame is None:
            frame = get_full_hand_frame()  
            if frame is None:
                await asyncio.sleep(0.001)
        samples.append(frame)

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
