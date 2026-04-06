from enum import Enum
from interface.th_serial import TH_Serial
from ultralytics.engine.results import Results, Boxes
from interface.th_cam import TH_Cam
from interface.th_visuals import TH_Visuals
from interface.th_model import TH_Model
from time import sleep
import numpy as np

# Harvester state enumeration
class HarvestState(Enum):
    DISABLED = 0
    IDLE = 1
    TARGET_SELECTION = 2
    EXECUTION = 3
    
    def __str__(self) -> str:
        return {
            "DISABLED": "Disabled",
            "IDLE": "Idle",
            "TARGET_SELECTION": "Select target",
            "EXECUTION": "Harvesting"
        }[self.name]

class TH_Interface:
    """
    Manages user interaction and calls functions according to users actions.
    """
    
    def __init__(self):
        pass
    
    @staticmethod
    def run() -> None:
        """
        Module run entry point. Runs the interface loop
        """
        # Request and initialize resources
        visual: TH_Visuals
        cam: TH_Cam
        serial_con: TH_Serial
        model: TH_Model
        with (
            TH_Visuals("Tomato Harvester") as visual,
            TH_Cam() as cam,
            TH_Model("interface/model_weights.pt") as model,
            # TH_Serial("/def/ttyACM1") as serial_con,
        ):

            # Define variables for later use
            frames: tuple[np.ndarray, np.ndarray]
            rgb_frame: np.ndarray
            depth_frame: np.ndarray
            results: Results

            # Pass the first frame to the model so it can start running
            model.set_input_frame(cam.get_frame())

            # Main loop
            print("Entering interface loop")
            while True:
                
                # If the model does not have new results, sleep then check again
                if not model.new_results():
                    sleep(0.1)
                    continue

                # Get the next frame and pass it to the model
                model.set_input_frame(cam.get_frame())

                # Get results
                frames, results = model.get_results()
                rgb_frame, depth_frame = frames
                
                # Show the new frame
                visual.show_frame(results.plot())

                sleep(0.1)
