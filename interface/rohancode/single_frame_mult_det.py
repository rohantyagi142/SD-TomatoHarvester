#!/usr/bin/env python3

import numpy as np
import cv2
import depthai as dai
from ultralytics import YOLO
import math
import copy

#Global Values

RGB_WIDTH = 1280
RGB_HEIGHT = 960
#TODO: CHANGE STEREO RES VALUES, EVAL PERFORMANCE CHANGES
STEREO_WIDTH = 640
STEREO_HEIGHT = 400

CONF = .3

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
    C_ORIGIN = np.array([0.067, 0.95, 0.43]) 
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

def draw_boxes(results, rgbFrame):

    tomatoes = []
    
    for result in results:

        for box in result.boxes:

            if box.conf >= CONF:

                numpyCoords = box.xyxy.numpy().flatten()

                x1 = numpyCoords[0]
                y1 = numpyCoords[1]
                x2 = numpyCoords[2]
                y2 = numpyCoords[3]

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

                tomatoes.append((obj_cx, obj_cy))

    return tomatoes

LIMIT = 3 #How many rings out do we search

def adjacent_pixels(depthFrame, obj_cy, obj_cx):
    """
    A quick and dirty search algorithm given the depthFrame 2D Array giving depth for each pixel as well as the bbox center coords in X and Y (pixel values)

    The algorithm DOES NOT remember points it has already checked, so it will check inner rings when the ring value increases. Scaling this search algorithm to search a wider range is as easy as increasing the LIMIT value, but the algorithm is very costly considering it does not remember previously checked points
    """

    #Check the center first, this is redundant but ensures we start with the best guess for the true object center of mass
    if (depthFrame[int(obj_cy), int(obj_cx)] != 0):
        return depthFrame[obj_cy, obj_cx]

    #Determines how many rings out we search, this search does not keep track of previously checked points
    for ring in range(0, LIMIT):
        
        #Expands the bounds of both for loops with each ring increment, -1 is inclusive which is why its used instead of -2
        for x in range(-1 - ring, 2 + ring):

            for y in range(-1 - ring, 2 + ring):

                #Check the specific entry in the depthFrame with the pixel offsets and check if the reading is valid
                if (depthFrame[int(obj_cy) + y, int(obj_cx) + x] != 0):
                    return depthFrame[obj_cy + y, obj_cx + x]

    return 0

def path_planner(coordinateArray):
    """
    Path planning algorithm, takes in a list of coordinates, and returns a list of coordinates sorted such that the first point is closest to a starting point,
    and then the second point is the closest one to the first point of the sorted list
    """

    sortingList = copy.deepcopy(coordinateArray) #Deep copy the coordinate array, sortingList will have elements deleted from it
    solution = [] #Points will be appended as they are compared against a reference, starting from the origin
    referencePoint = np.array([0,0,0])
        
    while sortingList: #Looping until the sortingList has been emptied, which shows we have acconted for each coordinate
        runningMin = 0
        minimumIndex = 0

        for i in range(len(sortingList)): #Loop through the remaining sortingList
            distance = np.linalg.norm(referencePoint - sortingList[i])

            if (distance < runningMin or runningMin == 0): #Is the newly calculated distance value the minimum, or is this first iteration of this for loop (min = 0)?
                minimumIndex = i 
                runningMin = distance 

        referencePoint = sortingList[minimumIndex] #New reference point is the point that is being added to solutions and removed from the sorting list

        solution.append(referencePoint)
        del sortingList[minimumIndex]

    return solution


#END OF FUNCTION DEFINITIONS

model = YOLO("rohan.pt") 
pipeline = dai.Pipeline() 
queue = configure_pipeline(pipeline)

with pipeline:

    pipeline.start()

    windowName = "rgb-with-center-depth"
    cv2.namedWindow(windowName, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(windowName, 1280, 720)

    messageGroup = queue.get()
    assert isinstance(messageGroup, dai.MessageGroup) #If there is an issue with the DepthAI API on the camera end, this will force an error

    rgbFrame = messageGroup["rgb"].getCvFrame() #A frame from the RGB camera, used as an input for OpenCV and YOLO
    depthFrame = messageGroup["depth_aligned"].getFrame()  #Product of the DepthAI API, a 2D array of unsigned integer values in mm showing depth corresponding to each pixel

    results = model(rgbFrame)
    tomatoes = draw_boxes(results, rgbFrame) #tomatoes is a list of tuples, coordinate pairs

    unsortedCoords = []

    for tomato in tomatoes:

        #A "tomato" in this context is just a coordinate pair of a bbox center, (x,y)
        obj_cx = tomato[0]
        obj_cy = tomato[1]

        centerDepth = adjacent_pixels(depthFrame, obj_cy, obj_cx) #Check nearby pixels within a range determined by LIMIT, returning 0 if there are no valid depth readings near the center

        if centerDepth == 0:
            print(f"Error reading depth for object centered at X:{obj_cx}px, Y:{obj_cy}px") 
            continue

        Z = centerDepth / 1000.0 #Convert the depth reading to meters
        X = (obj_cx - CX) * Z / FX #Math to convert a pixel value to meters using the depth reading, camera intrinsics, and pixel values
        Y = -1 * (obj_cy - CY) * Z / FY #Inverted on purpose so the (-) sign actually corresponds with conventional up and down

        camera_coord = np.array([X, Y, Z])
        gantry_coord = convert_A_from_C_to_G(camera_coord)

        unsortedCoords.append(gantry_coord)

        label = f"X={gantry_coord[0]:.2f}m,Y={gantry_coord[1]:.2f}m,Z:{gantry_coord[2]:.2f} m"

        cv2.putText(
            rgbFrame,
            label,
            (int(obj_cx), int(obj_cy)),
            cv2.FONT_HERSHEY_SIMPLEX,
            1,
            (0, 255, 0),
            2,
        )

    sortedCoords = path_planner(unsortedCoords)
    print(f"Sorted: {sortedCoords}")
     #TODO: Actually test the planner code with IDs

    cv2.imshow(windowName, rgbFrame)
    cv2.waitKey(0)
