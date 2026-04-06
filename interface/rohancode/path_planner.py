import numpy as np
import copy

def path_planner(coordinateArray):

    sortingList = copy.deepcopy(coordinateArray)
    solution = []
    referencePoint = np.array([0,0,0])
        
    while sortingList:    
        runningMin = 0
        minimumIndex = 0
        print(f"Reference Point is {referencePoint}")
        for i in range(len(sortingList)):

            distance = np.linalg.norm(referencePoint - sortingList[i])
            print(f"Referencing {referencePoint}, and measuring against {sortingList[i]}. Distance = {distance}, Current Minimum = {runningMin}")

            if (distance < runningMin or runningMin == 0):
                minimumIndex = i
                runningMin = distance

        referencePoint = sortingList[minimumIndex]

        print(f"Appending {referencePoint} to the solution")
        solution.append(referencePoint)
        del sortingList[minimumIndex]

    return solution

coordinates = []

coord =  np.array([-3, -4, -5])
coordinates.append(coord)
coord = np.array([6, 7, 8])
coordinates.append(coord)
coord = np.array([0, 1, 2])
coordinates.append(coord)

print(coordinates)

solution = path_planner(coordinates)

print(solution)
