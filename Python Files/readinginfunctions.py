import serial

def read_uart_data(port, baud_rate):
    try:
        # Open the UART port
        with serial.Serial(port, baud_rate, timeout=1) as ser:
            print(f"Listening on {port} at {baud_rate} baud rate...")
            while True:
                # Read data from UART
                if ser.in_waiting > 0:
                    data = ser.readline().decode('utf-8').strip()
                    print(f"Received: {data}")
    except serial.SerialException as e:
        print(f"Error: {e}")
    except KeyboardInterrupt:
        print("\nExiting program.")

if __name__ == "__main__":
    # Replace 'COM3' with your UART port and set the correct baud rate
    uart_port = "/dev/ttyUSB0"  # Example for Linux/macOS
    baud_rate = 9600
    read_uart_data(uart_port, baud_rate)

    