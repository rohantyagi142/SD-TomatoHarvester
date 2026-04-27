def adjacent_pixels(depthFrame, obj_cx, obj_cy):
    """
    A quick and dirty search algorithm given the depthFrame 2D Array giving depth for each pixel as well as the bbox center coords in X and Y (pixel values)

    The algorithm DOES NOT remember points it has already checked, so it will check inner rings when the ring value increases. Scaling this search algorithm to search a wider range is as easy as increasing the LIMIT value, but the algorithm is very costly considering it does not remember previously checked points
    """

    LIMIT = 6 #How many rings out do we search

    #Check the center first, this is redundant but ensures we start with the best guess for the true object center of mass
    if (depthFrame[int(obj_cy), int(obj_cx)] != 0):
        return depthFrame[int(obj_cy), int(obj_cx)]

    #Determines how many rings out we search, this search does not keep track of previously checked points
    for ring in range(0, LIMIT):
        
        #Expands the bounds of both for loops with each ring increment, -1 is inclusive which is why its used instead of -2
        for x in range(-1 - ring, 2 + ring):

            for y in range(-1 - ring, 2 + ring):

                #Check the specific entry in the depthFrame with the pixel offsets and check if the reading is valid
                if (depthFrame[int(obj_cy) + y, int(obj_cx) + x] != 0):
                    return depthFrame[int(obj_cy) + y, int(obj_cx) + x]

    return 0
