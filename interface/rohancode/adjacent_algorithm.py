
"""
A quick and dirty search algorithm given the depthFrame 2D Array giving depth for each pixel as well as the bbox center coords in X and Y (pixel values)

The algorithm DOES NOT remember points it has already checked, so it will check inner rings when the ring value increases. Scaling this search algorithm to search a wider range is as easy as increasing the LIMIT value, but the algorithm is very costly considering it does not remember previously checked points
"""

LIMIT = 3

for ring in range(0, LIMIT):
    
    for x in range(-1 - ring, 2 + ring):

        for y in range(-1 - ring, 2 + ring):

            print(f"X Offset = {x}, Y Offset = {y}")

