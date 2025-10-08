# wifi_utils.py
import asyncio
import socket
import threading

# ESP32 AP IP and port
ESP32_IP = "192.168.4.1"  # default for ESP32 AP
ESP32_PORT = 5000

hand_frame_lock = threading.Lock()
hand_frame_buffer = []

full_frame_length = 9 + 6*5  # keep your existing frame length

# TCP client socket
tcp_client = None
reader_task = None
_connected = False

def _read_loop(sock):
    """Blocking reader that continuously receives data from ESP32."""
    global hand_frame_buffer
    try:
        buffer = ""
        while _connected:
            data = sock.recv(1024)
            if not data:
                break
            buffer += data.decode("utf-8")
            while "\n" in buffer:
                line, buffer = buffer.split("\n", 1)
                try:
                    floats = [float(x) for x in line.strip().split(",") if x]
                    with hand_frame_lock:
                        hand_frame_buffer.extend(floats)
                except Exception as e:
                    print("Error parsing line:", e)
    except Exception as e:
        print("TCP read loop error:", e)

def get_full_hand_frame():
    """Return a full hand frame if available, else None."""
    global hand_frame_buffer
    with hand_frame_lock:
        if len(hand_frame_buffer) >= full_frame_length:
            frame = hand_frame_buffer[:full_frame_length]
            hand_frame_buffer = hand_frame_buffer[full_frame_length:]
            return frame
        return None

async def get_full_hand_frame_async():
    """Async version to await until a full frame is available."""
    while True:
        frame = get_full_hand_frame()
        if frame is not None:
            return frame
        await asyncio.sleep(0.001)

async def connect_wifi(ip=ESP32_IP, port=ESP32_PORT):
    """Connect to ESP32 host over TCP and start reading in a background thread."""
    global tcp_client, reader_task, _connected
    tcp_client = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    try:
        tcp_client.connect((ip, port))
        _connected = True
        print(f"Connected to ESP32 at {ip}:{port}")
        # Start read loop in a background thread
        reader_task = threading.Thread(target=_read_loop, args=(tcp_client,), daemon=True)
        reader_task.start()
        return True
    except Exception as e:
        print(f"Failed to connect to ESP32: {e}")
        return False

async def disconnect_wifi():
    """Disconnect TCP connection."""
    global tcp_client, _connected
    _connected = False
    if tcp_client:
        tcp_client.close()
        tcp_client = None
        print("Disconnected from ESP32")

async def send_command(command: str):
    """Send a command string to ESP32 (if your ESP32 handles commands)."""
    global tcp_client
    if tcp_client is None:
        print("Not connected to ESP32")
        return False
    try:
        tcp_client.sendall((command + "\n").encode("utf-8"))
        print(f"Command sent: {command}")
        return True
    except Exception as e:
        print(f"Error sending command: {e}")
        return False
