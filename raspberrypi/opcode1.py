import serial
import time

SERIAL_PORT = '/dev/ttyACM1'
BAUD_RATE = 115200

ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.2)
time.sleep(2)

try:
    while True:
        message = "CO 19250 52500 30750 \r\n"
        ser.write(message.encode('utf-8'))
        print(f"Sent -> {message.strip()}")

        # Read multiple responses
        start_time = time.time()
        while time.time() - start_time < 2:  # listen for 2 seconds
            if ser.in_waiting > 0:
                response = ser.readline().decode('utf-8', errors='ignore').strip()
                if response:
                    print(f"Received <- {response}")

        time.sleep(1)

except KeyboardInterrupt:
    print("\nExiting...")
finally:
    ser.close()