import socket

def transmit_over_wifi(data, host, port):
    """
    Transmits data over WiFi to a specified host and port.

    Parameters:
        data (str): The data to be transmitted.
        host (str): The IP address of the receiver.
        port (int): The port number of the receiver.

    Returns:
        bool: True if transmission is successful, False otherwise.
    """
    try:
        # Create a socket object
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
            # Connect to the host and port
            s.connect((host, port))
            # Send the data
            s.sendall(data.encode('utf-8'))
            return True
    except Exception as e:
        print(f"Error during transmission: {e}")
        return False