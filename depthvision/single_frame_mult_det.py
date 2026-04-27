#!/usr/bin/env python3

import numpy as np
import cv2
import depthai as dai
from ultralytics import YOLO
import time

from camera_init import configure_pipeline
from process_model import interpret_model
from coords_transform import convert_A_from_C_to_G
from depth_noise import adjacent_pixels #TODO: Verify this works in the daytime
from path_planner import path_planner
from serial_communication import send_coords

#Camera Intrinsic Values for OAK D S2 PoE
CX = 639.747
CY = 475.419
FX = 1039.046
FY = 1038.067

model = YOLO("tomato.pt") 
pipeline = dai.Pipeline() 
queue = configure_pipeline(pipeline)

with pipeline:

    pipeline.start()

    windowName = "rgb-with-center-depth"
    cv2.namedWindow(windowName, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(windowName, 1280, 960)

    rgbFrame = None
    depthFrame = None
    results = None
    tomatoes = None

    tEnd = time.time() + 3 #3 Second Interval

    while time.time() < tEnd:

        messageGroup = queue.get() #Get a second frame just to make sure the camera has had some time to adjust to lighting
        assert isinstance(messageGroup, dai.MessageGroup)

        rgbFrame = messageGroup["rgb"].getCvFrame() #A frame from the RGB camera, used as an input for OpenCV and YOLO
        depthFrame = messageGroup["depth_aligned"].getFrame()  #Product of the DepthAI API, a 2D array of unsigned integer values in mm showing depth corresponding to each pixel

        results = model(rgbFrame)
        tomatoes = interpret_model(results, rgbFrame) #tomatoes is a list of tuples, coordinate pairs

    unsortedCoords = []

    for tomato in tomatoes:

        #A "tomato" in this context is just a coordinate pair of a bbox center, (x,y)
        obj_cx = tomato[0]
        obj_cy = tomato[1]

        centerDepth = adjacent_pixels(depthFrame, obj_cx, obj_cy) #Check nearby pixels within a range determined by LIMIT, returning 0 if there are no valid depth readings near the center

        if centerDepth == 0:
            print(f"Error reading depth for object centered at X:{obj_cx}px, Y:{obj_cy}px") 
            continue

        Z = centerDepth / 1000.0 #Convert the depth reading to meters
        X = (obj_cx - CX) * Z / FX #Math to convert a pixel value to meters using the depth reading, camera intrinsics, and pixel values
        Y = -1 * (obj_cy - CY) * Z / FY #Inverted on purpose so the (-) sign actually corresponds with conventional up and down

        camera_coord = np.array([X, Y, Z])
        gantry_coord = convert_A_from_C_to_G(camera_coord)

        unsortedCoords.append(gantry_coord)

    sortedCoords = path_planner(unsortedCoords)
    print(f"Sorted {sortedCoords}")

    send_coords(sortedCoords)

    cv2.imshow(windowName, rgbFrame)
    cv2.waitKey(5000) #Wait 5 Seconds
    cv2.destroyAllWindows()
