# camera_init.py

This file camera pipeline initialization code. This is the meat of where DepthAI API is referenced and documented. Some key links are included to helpful parts of the API to help speed up the learning process if anyone has to work with this from scratch like we did

# coords_transform.py

The camera is located at the top (or optionally at the bottom) of the gantry pointing down at a 38 degree angle. The coordinate calculation returns a 3D coordinate from the camera to the POI, but translating this to be used by the gantry arm required some math

It contains a function to matrix rotate and translate, moving the origin point of the vector from the camera’s perspective to the perspective of the gantry’s bottom left corner, rectifying the angle of the coordinate in the process to be in line with the gantry arm.

# depth_noise.py

Since our approach involved getting the center pixel from a bounding box returned by YOLO, if the pixel happened to be at a noisy spot (below the acceptable confidence value for the DepthAI API) the main script would fail to calculate a 3D coordinate.

A quick and dirty search algorithm that takes the depthFrame 2D Array for each pixel as well as the bounding box center coords in X and Y (pixel values)

Checks closest adjacent pixels for non zero values, if zero that means the depth reading had too low of a confidence value and was thrown out

Uses a variable called LIMIT to determine how far out from the POI to search in “rings”
A weird quirk is for some reason the array is indexed Y,X. Something to keep in mind if the camera is used for the next iteration

# directconnection.txt

The method used to communicate with the PoE camera was to have the Jetson act as a DHCP server, in this file are steps documented on how to implement the direct connection method on Ubuntu 24.04

Since early on in the project we hadn’t purchased the Jetson yet, the camera was tested on a laptop running Ubuntu 24.04, but the JetPack version running on the Jetson later on would run the same version of dnsmasq so this method is cross compatible

The text file also has some useful commands listed at the end that help with the setup process for those less familiar with Linux terminal commands

# path_planner.py

Contains the path planning algorithm for sorting the tomatoes to optimize for distance traveled. The algorithm is simple: given an initial position, the next closest tomato is chosen and used as the new position to refer to. Repeat until the list of tomatoes has been exhausted.

# process_model.py

This function is responsible for filtering the model results for confidence using the CONF variable, draws the bounding boxes around valid objects, and then converts the objects into pixel coordinates that can be handled by the CPU.

This function can be expanded as needed to print out information like confidence values or any specific model values, as the model output gets passed directly into the function. Making this valuable for debugging/evaluating the model.

# serial_communication.py

Handles the USB communication with the STM. Takes in an array of 3D points in steps and handles how the gantry moves to tomatoes

To avoid foliage between tomatoes, the gantry arm moves on the X and Y first, staying back on the Z axis some set safe distance, moving in Z, and then retracting to go to the next tomato and repeat

# single_frame_mult_det.py

One of the two software approaches to compiling all the software components. It runs without any user input, initializing the camera, running the model on a frame after a set amount of seconds of the camera running, and iterates through the list of identified tomatoes getting a valid depth reading using the depth noise fix algorithm. If it can’t find a valid depth the tomato gets thrown out, otherwise, the full 3D coordinate is found and transformed, then sorted. The sorted list is then processed and sent to the STM. Finally the labeled frame is shown on screen 
