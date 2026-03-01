import serial
import time

# Change this to match your STM's serial device
# You can check with: ls /dev/ttyACM*
SERIAL_PORT = '/dev/ttyACM0'
BAUD_RATE = 115200  # USB CDC ignores baud rate but keep it defined

# Open serial connection
ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=1)
time.sleep(2)  # give STM32 time to reset/enumerate

try:
    while True:
        # Send a message to STM
        message = "CO 20 30 40 \n"
        ser.write(message.encode('utf-8'))
        print(f"Sent -> {message.strip()}")

        # Read any reply from STM
        response = ser.readline().decode('utf-8').strip()
        if response:
            print(f"Received <- {response}")

        break
        time.sleep(1)  # wait a second before next send

except KeyboardInterrupt:
    print("\nExiting...")
finally:
    ser.close()
