#!/usr/bin/env python3

import time
from serial import Serial
import depthai as dai
import numpy as np
import math
from depthai import MessageQueue, CameraBoardSocket, Pipeline, Device, CalibrationHandler, ADatatype, ImgFrame
from depthai.node import Camera, StereoDepth, Sync
import cv2
from sshkeyboard import stop_listening, listen_keyboard
from ultralytics import YOLO
from ultralytics.engine.results import Results, Boxes
from enum import Enum
from threading import Thread

# Harvester state enumeration
class HarvestState(Enum):
    DISABLED = 0
    IDLE = 1
    TARGET_SELECTION = 2
    EXECUTION = 3
    
    def __str__(self) -> str:
        return {
            "DISABLED": "Disabled",
            "IDLE": "Idle",
            "TARGET_SELECTION": "Select target",
            "EXECUTION": "Harvesting"
        }[self.name]

# Global Constants
ENABLE_MOVEMENT: bool = False

METERS_PER_STEP: int = 0.00619 / 1000
X_STEP_MAX: int = 38500
Y_STEP_MAX: int = 105000
Z_STEP_MAX: int = 81500

def convert_A_from_C_to_G(point_A_in_C):

    # Frame Gantry (base frame)
    G_ORIGIN = np.array([0.0, 0.0, 0.0])
    G_ROT_X = 0.0
    G_ROT_Y = 0.0
    G_ROT_Z = 0.0

    # Frame Camera relative to the origin
    C_ORIGIN = np.array([0.067, 0.95, 0.43])
    C_ROT_X = -38.0   # downward tilt about the X axis
    C_ROT_Y = 0.0
    C_ROT_Z = 0.0

    TRANSLATION = C_ORIGIN - G_ORIGIN

    #Rotation matrix from C to Origin (This should likely never change)
    #And once this has been done we should only be doing translations given the position of the gantry arm

    rx = math.radians(C_ROT_X) #math.sin() expects radians so we convert the angle from degrees to radians
    ry = math.radians(C_ROT_Y)
    rz = math.radians(C_ROT_Z)

    Rx = np.array([
        [1, 0, 0],
        [0, math.cos(rx), -math.sin(rx)],
        [0, math.sin(rx),  math.cos(rx)]
    ])

    Ry = np.array([
        [ math.cos(ry), 0, math.sin(ry)],
        [0, 1, 0],
        [-math.sin(ry), 0, math.cos(ry)]
    ])

    Rz = np.array([
        [math.cos(rz), -math.sin(rz), 0],
        [math.sin(rz),  math.cos(rz), 0],
        [0, 0, 1]
    ])

    #Order matters
    R_CG = Rz @ Ry @ Rx

    p_C = np.array(point_A_in_C, dtype=float)

    #Rotate by Rotation matrix R_CG, and then translate by the translation vector in XYZ from the Camera to the Gantry
    p_G = R_CG @ p_C + TRANSLATION

    return p_G


# Setup coms with oak d camera
def setup_camera() -> tuple[Pipeline, MessageQueue, Camera]: 
    RGB_SOCKET: CameraBoardSocket = CameraBoardSocket.CAM_A
    LEFT_SOCKET: CameraBoardSocket = CameraBoardSocket.CAM_B
    RIGHT_SOCKET: CameraBoardSocket = CameraBoardSocket.CAM_C

    pipeline: Pipeline = Pipeline()
    # platform = pipeline.getDefaultDevice().getPlatform()

    camRgb: Camera = pipeline.create(Camera).build(RGB_SOCKET)
    left: Camera = pipeline.create(Camera).build(LEFT_SOCKET)
    right: Camera = pipeline.create(Camera).build(RIGHT_SOCKET)
    stereo = pipeline.create(StereoDepth)
    sync = pipeline.create(Sync)

    stereo.setExtendedDisparity(True)

    rgbOut = camRgb.requestOutput(size=(1280, 960), enableUndistortion=True)
    leftOut = left.requestOutput(size=(640, 400))
    rightOut = right.requestOutput(size=(640, 400))

    rgbOut.link(sync.inputs["rgb"])
    leftOut.link(stereo.left)
    rightOut.link(stereo.right)

    stereo.depth.link(sync.inputs["depth_aligned"])
    rgbOut.link(stereo.inputAlignTo)

    queue: MessageQueue = sync.out.createOutputQueue()

    return (pipeline, queue, left)

if __name__ == "__main__":

    # Setup camera
    print("Setting up camera")
    pipeline: Pipeline
    queue: MessageQueue
    left: Camera
    pipeline, queue, left = setup_camera()

    # Load model
    print("Loading YOLO model")
    model: YOLO = YOLO("yolov8n.pt")
    
    # Setup opencv window
    print("Setting up opencv")
    window_name: str = "Tomato Harvester"
    cv2.namedWindow(window_name, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(window_name, 1280, 720)

    # Define harvest state
    state: HarvestState = HarvestState.IDLE
    
    # Start keyboard monitoring thread
    print("Starting keyboard monitoring thread")
    def on_release(key: str) -> None:
        global state
        if state == HarvestState.IDLE and key == "space":
            stop_listening()
            state = HarvestState.TARGET_SELECTION 
    keyboard_thread_factory = lambda: Thread(
        target=listen_keyboard,
        kwargs={"on_release": on_release},
        daemon=True,
        )
    keyboard_thread_factory().start()
    

    # Start pipeline and serial communication with stm
    print("Starting pipeline and stm communication")
    stm_serial: Serial
    with (
        pipeline,
        Serial('/dev/ttyACM1', 115200, timeout=0.01) as stm_serial,
    ):
        pipeline.start()

        print("Getting devices")
        device: Device = pipeline.getDefaultDevice()
        calib: CalibrationHandler = device.readCalibration()

        # Enter main loop
        print("Entering main loop")
        print("Press space to enter target mode. Type the number of a detection then press enter to path to it. When the path is complete the program will enter idle mode again.")
        while True:

            # Get RGB and depth frame from the camera
            messageGroup: ADatatype = queue.get()
            assert isinstance(messageGroup, dai.MessageGroup)
            frameRgb = messageGroup["rgb"]
            frameDepth = messageGroup["depth_aligned"]

            # Convert to cv frame and standardize depth
            frame: ImgFrame = frameRgb.getCvFrame()
            depthFrame: ImgFrame = frameDepth.getFrame()  # uint16, depth in millimeters

            result: Results = model(frame, verbose=False)[0]
                
            # Annotate image
            if state != HarvestState.DISABLED and result.boxes is not None:

                    # Filter results by confidence >25% and of the correct class
                    real_detections: list[Boxes] = []
                    box: Boxes
                    for i, box in enumerate(result.boxes):
                        class_id: int = int(box.cls[0])
                        confidence: float = float(box.conf[0]) 
                        
                        if confidence > 0.25 and class_id == 0:
                            real_detections.append((i, box))
                    
                    # Annotate each detection and print info about it
                    print(f"Detected {len(real_detections)} tomatoes:")
                    for idx, (i, box) in enumerate(real_detections):

                        # Get box information
                        x1: int
                        y1: int
                        x2: int
                        y2: int
                        x1, y1, x2, y2 = [int(coord) for coord in box.xyxy[0].tolist()]
                        center: tuple[int, int] = (int(x1+x2)//2, int(y1+y2)//2)

                        # Draw bounding box on frame
                        cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
                        cv2.circle(frame, center, 10, (0, 255, 0), 2)
                        
                        # Add label with confidence
                        class_id: int = int(box.cls[0])
                        confidence: float = float(box.conf[0])
                        class_name: str = result.names[class_id] if result.names else f"Class_{class_id}"
                        label: str = f"{str(idx)}: {confidence:.2f}"
                        cv2.putText(frame, label, (x1, y1-10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)

                        # Calculate depth at center of detection
                        depth: float = depthFrame[center[0], center[1]] / 1000   # In meters

                        # Translate center and depth coordinates to gantry frame coordinates
                        center_to_gantry: tuple[int, int] = (center[0]/METERS_PER_STEP, center[1]/METERS_PER_STEP)
                        coords_gantry: tuple[int, int, int] = convert_A_from_C_to_G([center_to_gantry[0], center_to_gantry[1], depth])
                        
                        # Print detection info
                        print(f"  {idx+1}. {class_name}: depth = {depth:.2f}m | gantry_coords = {coords_gantry}")
            
            # Display next frame
            if state != HarvestState.TARGET_SELECTION:
                cv2.putText(img=frame, text=str(state), org=(0, 50), fontFace=cv2.FONT_HERSHEY_SIMPLEX, fontScale=1.5, color=(255, 255, 255), thickness=3)
                cv2.imshow(window_name, frame)
                cv2.waitKey(1)

            # Change state based on user inputs
            if state == HarvestState.EXECUTION and stm_serial.in_waiting > 0:
                response: str = stm_serial.readline().decode('utf-8').strip()
                if response == "FIN":
                    state = HarvestState.IDLE
                    keyboard_thread_factory().start()
                else:
                    state = HarvestState.DISABLED
                    print(f"Received non FIN response from STM: '{response}'")

            elif state == HarvestState.TARGET_SELECTION:
                usr_input: str = input("Send Command >>> ")
                stm_serial.write(usr_input.encode())

                print("ACK Status: ", end="")
                try:
                    while not stm_serial.in_waiting:
                        time.sleep(0.1)
                except Exception as e:
                    print("Failed")
                    raise e

                response: str = stm_serial.readline().decode('utf-8').strip()
                if response == "ACK":
                    print("Received")
                    state = HarvestState.EXECUTION
                else: 
                    print("Failed")
                    state = HarvestState.DISABLED