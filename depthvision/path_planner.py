import numpy as np

METERS_PER_STEP: float = 0.00619 / 1000
X_STEP_MAX = 38500 
Y_STEP_MAX = 105000
Z_STEP_MAX = 81500 #Physical bounds for each axis, ranging from 0 to the number for max, cumulation of each value cannot exceed this value

def path_planner(coordinateArray):
    """
    Path planning algorithm, takes in a list of coordinates, and returns a list of coordinates sorted such that the first point is closest to a starting point,
    and then the second point is the closest one to the first point of the sorted list

    The code flows this way:

    Coordinates come in as meters in coordinateArray -> Each coordinate is converted to steps and then appended to sortingList
    sortingList is checked one element at a time according to the criteria above, as a point is chosen it is removed from the sortingList and added to the solution
    Since the for loop (and the while loop) is bounded by the length of the sortingList, the algorithm works as long as there are any elements in the list
    solution is the return value that contains the coordinates in steps
    """

    sortingList = []

    for i in range(len(coordinateArray)):
        
        xSteps = int(coordinateArray[i][0] / METERS_PER_STEP) #Convert the X portion of the coordinate into steps and cast to int for the motors
        if (xSteps >= X_STEP_MAX or xSteps <= 0): #Check the X component, is it within the bounds of the gantry arm? If not we disqualify the entire coordinate and move on
           print(f"Coordinate {coordinateArray[i]} is out of bounds in the X direction (Steps= {xSteps} ), removing from the path")
           continue
        ySteps = coordinateArray[i][1] / METERS_PER_STEP
        if (ySteps >= Y_STEP_MAX or ySteps <= 0):
           print(f"Coordinate {coordinateArray[i]} is out of bounds in the Y direction (Steps= {ySteps} ), removing from the path")
           continue
        zSteps = coordinateArray[i][2] / METERS_PER_STEP
        if (zSteps >= Z_STEP_MAX or zSteps <= 0):
           print(f"Coordinate {coordinateArray[i]} is out of bounds in the Z direction (Steps= {zSteps} ), removing from the path")
           continue
        sortingList.append(np.array([xSteps, ySteps, zSteps])) #Append to the sorting list

    solution = [] #Points will be appended as they are compared against a reference, starting from the origin
    referencePoint = np.array([38500,105000,0]) #The starting point of reference
        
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
