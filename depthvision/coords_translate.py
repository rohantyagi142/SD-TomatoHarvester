import numpy as np
import math

def transform_camera_to_gantry(point_in_camera):
    """
    Transforms coordinates from camera frame to gantry arm frame.
    
    Args:
        point_in_camera (list or tuple): [x, y, z] coordinates in camera frame
        
    Returns:
        list: [x, y, z] coordinates in gantry arm frame
    """
    # Camera origin relative to gantry (G) frame
    C_ORIGIN = np.array([0.067, 0.95, 0.43])
    
    # Rotation angles from camera to gantry (in degrees)
    C_ROT_X = -38.0   # downward tilt about the X axis
    C_ROT_Y = 0.0
    C_ROT_Z = 0.0

    # Convert rotation angles to radians
    rx = math.radians(C_ROT_X)
    ry = math.radians(C_ROT_Y)
    rz = math.radians(C_ROT_Z)

    # Rotation matrices for each axis
    Rx = np.array([
        [1, 0, 0],
        [0, math.cos(rx), -math.sin(rx)],
        [0, math.sin(rx),  math.cos(rx)]
    ])

    Ry = np.array([
        [math.cos(ry), 0, math.sin(ry)],
        [0, 1, 0],
        [-math.sin(ry), 0, math.cos(ry)]
    ])

    Rz = np.array([
        [math.cos(rz), -math.sin(rz), 0],
        [math.sin(rz),  math.cos(rz), 0],
        [0, 0, 1]
    ])

    # Combine rotation matrices (order matters)
    R_CG = Rz @ Ry @ Rx

    # Translation vector from camera to gantry
    TRANSLATION = C_ORIGIN

    # Convert input point to numpy array
    p_C = np.array(point_in_camera, dtype=float)

    # Apply transformation: rotate then translate
    p_G = R_CG @ p_C + TRANSLATION
    
    return p_G.tolist()

# Example usage:
if __name__ == "__main__":
    import sys
    print("Enter camera coordinates (x y z):")
    while True:
        try:
            input_line = input()
            if input_line.lower() in ['exit', 'quit']:
                break
            point_in_camera = list(map(float, input_line.split()))
            point_in_gantry = transform_camera_to_gantry(point_in_camera)
            print(f"Gantry coordinates: {point_in_gantry}")
        except ValueError:
            print("Please enter valid numbers separated by spaces.")
