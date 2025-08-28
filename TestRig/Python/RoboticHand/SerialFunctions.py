import serial

def stream_serial(port='COM10', baudrate=115200, timeout=1):
    """
    Continuously read IMU data (ax, ay, az, gx, gy, gz) from a serial port.

    Args:
        port (str): Serial port name (e.g., 'COM10' or '/dev/ttyUSB0').
        baudrate (int): Baud rate for communication.
        timeout (float): Timeout in seconds for reading.

    Yields:
        tuple: (ax, ay, az, gx, gy, gz) as floats
    """
    ser = serial.Serial(port, baudrate, timeout=timeout)
    try:
        while True:
            line = ser.readline().decode('utf-8').strip()
            if line:
                try:
                    ax, ay, az, gx, gy, gz = map(float, line.split(","))
                    yield ax, ay, az, gx, gy, gz
                except ValueError:
                    # Skip corrupted / incomplete lines
                    continue
    except KeyboardInterrupt:
        print("\nStopping serial stream...")
    finally:
        ser.close()
        print("Serial port closed.")

