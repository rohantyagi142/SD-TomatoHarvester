
import numpy as np
import cv2

def interpret_model(results, rgbFrame):
    """

    Takes in raw model results and utilizes them as needed for debugging. In this case it draws a box, a crosshair in the middle for the point of interest, and writes the confidence value to each tomato
    
    Confidence value can be changed by editing CONF. 

    """

    CONF = .3

    tomatoes = []
    
    for result in results:

        for box in result.boxes:

            if box.conf >= CONF:

                numpyCoords = box.xyxy.cpu().numpy().flatten() #Looks busy, but it converts the bbox corners into a format we can easily read and handle with a CPU
                #Since the model is run on a GPU, the output of it is a GPU Tensor, which cannot be utilized directly by the CPU which runs the python code.

                x1 = numpyCoords[0]
                y1 = numpyCoords[1]
                x2 = numpyCoords[2]
                y2 = numpyCoords[3] #The corners of the bounding box

                cv2.rectangle( #Draws the bbox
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
                    cv2.MARKER_CROSS, #Draws the crosshair
                    20,
                    2,
                )
                
                label = f"CONF:{float(box.conf.cpu()):.2f}" # Label string to print Confidence value rounded to 2 decimal points

                cv2.putText(
                    rgbFrame,
                    label,
                    (int(x2), int(y2)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    1,
                    (0, 255, 0),
                    2,
                )

                tomatoes.append((obj_cx, obj_cy)) #Append just the X and Y pixels to the list of tomatoes

    return tomatoes
