import numpy as np
import copy
import math


CX: float = 639.747
CY: float = 475.419
FX: float = 1039.046
FY: float = 1038.067 

METERS_PER_STEP: float = 0.00619 / 1000

class TH_Geometry:
    
    
    @staticmethod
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
        C_ORIGIN = np.array([0.08, 0.925, -0.25]) #.067, .95, -.25 TOP MOUNT
        #C_ORIGIN = np.array([0.08, -.22, -0.25]) 
        #C_ROT_X = -45.0                            Commented is when the camera is mounted on the bottom of the gantry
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

    @staticmethod
    def coords_gantry_m_to_steps(coords: np.ndarray) -> list[int]:
        """
        Converts coodinates in gantry meters to gantry steps.
        """
        return list(int(x / METERS_PER_STEP) for x in coords)

    @staticmethod
    def path_planner(coordinateArray):
        """
        Sorts and returns points in an optimal route.
        """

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
