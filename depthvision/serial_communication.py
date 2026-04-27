from serial import Serial
from time import sleep


def serial_cmd(serial_conn, cmd_string):

    serial_conn.write(cmd_string.encode()) #Write a command to the STM

    while True: #Wait until a specific response is received from the STM, in this case "FIN". Indicates the arm is finished moving from its last command
        while not serial_conn.in_waiting: 
            sleep(0.1)
        response = serial_conn.readline().decode('utf-8').strip()
        if response != "FIN":
            print(f"Got {response} while waiting for FIN")
        else:
            break

    print("FIN Received")

def send_coords(sortedList):
    """
    The over-arching function that handles moving the arm considering the plant foliage

    Uses serial_cmd() to conduct individual move commands
    """

    serial_conn = Serial('/dev/ttyACM1', 115200, timeout=0.01) #The exact USB port may be different. The STM connects to USB for flashing and another USB for comms.

    cmd_string = "CO 0 0 30000" #Start the movement here, resetting to a known position in case the arm was somehow interrupted
    serial_cmd(serial_conn, cmd_string)

    for coord in sortedList:

        cmd_string = f"CO {coord[0]} {coord[1]} {30000}"
        serial_cmd(serial_conn, cmd_string) #Move to the coordinate in the XY but not Z to avoid getting the arm stuck on foliage

        cmd_string = f"CO {coord[0]} {coord[1]} {coord[2]}"
        serial_cmd(serial_conn, cmd_string)

        cmd_string = f"CO {coord[0]} {coord[1]} {30000}"
        serial_cmd(serial_conn, cmd_string) #After tapping move it back to this "safe" distance away from the plant

    cmd_string = "CO 0 0 20000" #I've found moving to the same position as the "initial" position can cause issues with hanging the STM
    serial_cmd(serial_conn, cmd_string)

