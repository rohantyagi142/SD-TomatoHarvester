import numpy as np

def convert_A_from_C_to_G(point_A_in_C):
    """
    Coordinate transformation from a point of interest A in reference of the Camera, to in reference of the Gantry

    Point A from (C)amera to (G)antry, this also informs the naming convention for this function
    For example, R_CG means the rotation from camera to gantry

    Coordinates are in meters, and rotations are in degrees, which are then converted to radians
    """

    # Gantry Frame Origin(the tip of the end effector when its at the bottom left positon 0,0,0)
    G_ORIGIN = np.array([0.0, 0.0, 0.0])
    G_ROT_X = 0.0
    G_ROT_Y = 0.0
    G_ROT_Z = 0.0
    # Camera Frame relative to the Gantry Frame Origin
    C_ORIGIN = np.array([0.08, 0.925, -0.25]) #.067, .95, -.25 #TOP MOUNT
    #C_ORIGIN = np.array([0.08, -.21, -0.17]) #.067, .95, -.25 #BOTTOM MOUNT
    C_ROT_X = 38.0 #Top mount
    #C_ROT_X = -45.0 #Bottom mount
    C_ROT_Y = 0.0
    C_ROT_Z = 0.0

    TRANSLATION = C_ORIGIN - G_ORIGIN

    rx = np.deg2rad(C_ROT_X) #np.sin() expects radians so we convert the angle from degrees to radians
    ry = np.deg2rad(C_ROT_Y)
    rz = np.deg2rad(C_ROT_Z)

    Rx = np.array([
        [1, 0, 0],
        [0, np.cos(rx), -np.sin(rx)],
        [0, np.sin(rx),  np.cos(rx)]
    ])
    Ry = np.array([
        [ np.cos(ry), 0, np.sin(ry)],
        [0, 1, 0],
        [-np.sin(ry), 0, np.cos(ry)]
    ])
    Rz = np.array([
        [np.cos(rz), -np.sin(rz), 0],
        [np.sin(rz),  np.cos(rz), 0],
        [0, 0, 1]
    ])

    R_CG = Rz @ Ry @ Rx
    p_C = np.array(point_A_in_C, dtype=float)
    p_G = R_CG @ p_C + TRANSLATION #Rotate and then translate to get the correct coordinate

    return p_G
