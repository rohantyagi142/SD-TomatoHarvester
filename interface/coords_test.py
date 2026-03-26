import curses
from serial import Serial
import time

ser: Serial
with Serial('/dev/ttyACM1', 115200, timeout=0.01) as ser:

    ser.write(f"CO 0 0 0".encode("utf-8"))
    # ser.write(f"CA".encode("utf-8"))

    # Wait for and read serial response
    while not ser.in_waiting:
        time.sleep(0.1)
    response: str = ser.readline().decode('utf-8').strip()
    print(response)


    while not ser.in_waiting:
        time.sleep(0.1)
    response: str = ser.readline().decode('utf-8').strip()
    print(response)