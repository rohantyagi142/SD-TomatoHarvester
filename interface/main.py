#!/usr/bin/env python3

import time
from serial import Serial
import depthai as dai
from depthai import MessageQueue, CameraBoardSocket, Pipeline, Device, CalibrationHandler, ADatatype, ImgFrame
from depthai.node import Camera, StereoDepth, Sync
import cv2
from sshkeyboard import stop_listening, listen_keyboard
from ultralytics import YOLO
from ultralytics.engine.results import Results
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
            if state != HarvestState.DISABLED:
                pass # TODO Annotated image
            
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
            
            # # Convert to PIL Image for inference
            # image: Image = Image.fromarray(frameRgb)
            
            # # Crop to square retaining original height, then downscale to 512x512
            # width: int
            # height: int
            # width, height = image.size
            # if width > height:
            #     left = (width - height) // 2
            #     image = image.crop((left, 0, left + height, height))
            # image = image.resize((512, 512))

            # # Run inference
            # print("Running inference...")
            # results = model.infer(image)[0]
            # detections = sv.Detections.from_inference(results)
            
            # # Scale detections back to original frame size
            # if len(detections) > 0:
            #     # Scale back from 512x512 to original crop size, then to full frame
            #     scale_factor = height / 512  # Scale from 512 back to crop size
            #     detections.xyxy *= scale_factor
                
            #     # Adjust for crop offset if image was cropped
            #     if width > height:
            #         left_offset = (width - height) // 2
            #         detections.xyxy[:, [0, 2]] += left_offset  # Add offset to x coordinates
            
            # # Print detection info
            # print(f"🍅 Found {len(detections)} tomato(s):")
            # for i, (bbox, confidence) in enumerate(zip(detections.xyxy, detections.confidence)):
            #     x1, y1, x2, y2 = bbox
            #     center_x = (x1 + x2) / 2
            #     center_y = (y1 + y2) / 2
            #     print(f"  Tomato {i+1}: Center({center_x:.1f}, {center_y:.1f}) | Confidence: {confidence:.2%}")
            
            # # Display frame with detections using matplotlib
            # display_frame_with_boxes(frame_rgb, detections, depthFrame)
            
            # # Check if window is still open
            # if not plt.fignum_exists(fig.number):
            #     print("Window closed, exiting...")
            #     break