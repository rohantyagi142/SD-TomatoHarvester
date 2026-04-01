#!/usr/bin/env python3

import numpy as np
import cv2
import depthai as dai
from ultralytics import YOLO
import math

#Global Values

RGB_WIDTH = 1280
RGB_HEIGHT = 960
#TODO: CHANGE STEREO RES VALUES, EVAL PERFORMANCE CHANGES
STEREO_WIDTH = 640
STEREO_HEIGHT = 400

#Camera Intrinsics (RGB)

CX = 639.747
CY = 475.419
FX = 1039.046
FY = 1038.067


#Function Definitions

def configure_pipeline(pipeline: dai.Pipeline):
    """
    Camera Initialization (DepthAI v3)


    A combination of a couple examples of the DepthAI v3 API (https://docs.luxonis.com/software-v3/depthai/examples/)

    Here's a page specifically explaining how the camera calculates the stereo depth, and also how Extended Disparity is useful for our application
    https://docs.luxonis.com/hardware/platform/depth/configuring-stereo-depth/
    """
    rgbSocket = dai.CameraBoardSocket.CAM_A
    leftSocket = dai.CameraBoardSocket.CAM_B
    rightSocket = dai.CameraBoardSocket.CAM_C

    camRgb = pipeline.create(dai.node.Camera).build(rgbSocket) #Create an RGB pipeline node using the RGB camera 
    left = pipeline.create(dai.node.Camera).build(leftSocket)
    right = pipeline.create(dai.node.Camera).build(rightSocket)
    stereo = pipeline.create(dai.node.StereoDepth) #Create a stereo pipeline node using the left and right camera 
    stereo.setExtendedDisparity(True) #Set Extended Disparity

    sync = pipeline.create(dai.node.Sync) #Sync the stereo pipeline node to the rgb pipeline node

    rgbOut = camRgb.requestOutput(size=(RGB_WIDTH, RGB_HEIGHT), enableUndistortion=True)
    leftOut = left.requestOutput(size=(STEREO_WIDTH, STEREO_HEIGHT))
    rightOut = right.requestOutput(size=(STEREO_WIDTH, STEREO_HEIGHT))

    rgbOut.link(sync.inputs["rgb"])
    leftOut.link(stereo.left)
    rightOut.link(stereo.right)

    stereo.depth.link(sync.inputs["depth_aligned"])
    rgbOut.link(stereo.inputAlignTo) #Align the stereo node to the rgb node

    queue = sync.out.createOutputQueue()
    return queue

def classify_detections(results):

    #TODO: Modify for multiple tomatoes, move the bounding box and crosshair generation to this function
    detected = None
    
    for r in results.boxes:
        
        x1, y1, x2, y2 = map(int, r.xyxy[0])
        conf = float(r.conf[0])

        if detected is None or conf > detected["conf"]:
            detected = {
                "bbox": (x1, y1, x2, y2),
                "conf": conf
            }

    return detected

def convert_A_from_C_to_G(point_A_in_C):
    """
    Coordinate transformation from a point of interest A in reference of the Camera, to in reference of the Gantry

    Point A from (C)amera to (G)antry, this also informs the naming convention for this function
    For example, R_CG means the rotation from camera to gantry

    Coordinates are in meters, and rotations are in degrees, which are then converted to radians
    """

    # Frame Gantry (base frame)
    G_ORIGIN = np.array([0.0, 0.0, 0.0])
    G_ROT_X = 0.0
    G_ROT_Y = 0.0
    G_ROT_Z = 0.0
    # Frame Camera relative to the origin
    C_ORIGIN = np.array([0.067, 0.95, 0.43]) #TODO: Fix these old and poor position estimates of the camera
    C_ROT_X = 38.0  
    C_ROT_Y = 0.0
    C_ROT_Z = 0.0

    TRANSLATION = C_ORIGIN - G_ORIGIN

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

    R_CG = Rz @ Ry @ Rx
    p_C = np.array(point_A_in_C, dtype=float)
    p_G = R_CG @ p_C + TRANSLATION #Rotate and then translate to get the correct coordinate

    return p_G

#END OF FUNCTION DEFINITIONS

model = YOLO("rohan.pt") #TODO: Validate the model doesnt over-generalize random objects in our testing scene
pipeline = dai.Pipeline() 
queue = configure_pipeline(pipeline)

with pipeline:

    pipeline.start()

    windowName = "rgb-with-center-depth"
    cv2.namedWindow(windowName, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(windowName, 1280, 720)

    while True:
        messageGroup = queue.get()
        assert isinstance(messageGroup, dai.MessageGroup)

        rgbFrame = messageGroup["rgb"].getCvFrame()
        results = model(rgbFrame)[0]
        detected = classify_detections(results) 

        depthFrame = messageGroup["depth_aligned"].getFrame()  #depth in millimeters

        if detected:

            x1, y1, x2, y2 = detected["bbox"] #Draws the bounding box
            cv2.rectangle(
                rgbFrame,
                (int(x1), int(y1)),
                (int(x2), int(y2)),
                (0, 255, 0),
                2,
            )

            obj_cx = (x1 + x2) / 2 #Draws the crosshair marker at the center of the bounding box
            obj_cy = (y1 + y2) / 2
            cv2.drawMarker(
                rgbFrame,
                (int(obj_cx), int(obj_cy)),
                (0, 255, 0),
                cv2.MARKER_CROSS,
                20,
                2,
            )

            centerDepth = depthFrame[int(obj_cy), int(obj_cx)]
            Z = centerDepth / 1000.0
            X = (obj_cx - CX) * Z / FX
            Y = -1 * (obj_cy - CY) * Z / FY #Inverted on purpose so the (-) sign actually corresponds with conventional up and down

            #TODO: Port over coord transform function

            camera_coord = np.array([X, Y, Z])
            gantry_coord = convert_A_from_C_to_G(camera_coord)

            label = f"X={gantry_coord[0]:.2f}m, Y={gantry_coord[1]:.2f}m, Z:{gantry_coord[2]:.2f} m"

            cv2.putText(
                rgbFrame,
                label,
                (10, 30),
                cv2.FONT_HERSHEY_SIMPLEX,
                1,
                (0, 255, 0),
                2,
            )

        cv2.imshow(windowName, rgbFrame)
        if cv2.waitKey(1) == ord("q"):
            break

