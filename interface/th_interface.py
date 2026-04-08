from enum import Enum
from ultralytics.engine.results import Results
from interface.th_serial import TH_Serial
from interface.th_cam import TH_Cam
from interface.th_visuals import TH_Visuals
from interface.th_model import TH_Model
from threading import Thread, Event, Lock
from types import TracebackType
from typing import Optional, Type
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
            "EXECUTION": "Working"
        }[self.name]

class TH_Interface:
    """
    Manages user interaction and calls functions according to users actions.
    """
    
    def __init__(
        self,
        visual: TH_Visuals,
        cam: TH_Cam,
        model: TH_Model,
        serial: TH_Serial,
    ):
        # Resource variables
        self.visual: TH_Visuals = visual 
        self.cam: TH_Cam = cam
        self.model: TH_Model = model
        self.serial: TH_Serial = serial

        # Threading instance variables
        self.run: Event = Event()
        self.lock: Lock = Lock()

        self._latest_input: Optional[str] = None
        self._enable_input: bool = False
        
    def start_input_thread(self) -> None:
        print("Starting controller thread")
        Thread(target=self.input_loop, daemon=True).start()

    def input_loop(self) -> None:
        """
        Main thread enters this section to block for user input and handle keyboard interrupt safely
        """
        while True:
            with self.lock:
                en: bool = self._enable_input
            if not en:
                sleep(0.1)
                continue
            
            raw_input: str = input(">>> ")
            if raw_input == "exit":
                self.run.clear()
                return

            with self.lock:
                self._latest_input = raw_input
                self._enable_input = False
    
    def get_input(self) -> Optional[str]:
        with self.lock:
            raw_input: str = self._latest_input
            self._latest_input = None
            return raw_input

    def enable_next_input(self) -> None:
        with self.lock:
            self._enable_input = True
    
    def controller_loop(self) -> None:
        """
        Thread that coordinates other resources
        """
        self.run.set()

        # Define variables for later use
        frames: tuple[np.ndarray, np.ndarray]
        rgb_frame: np.ndarray
        depth_frame: np.ndarray
        results: Optional[Results] = None

        state: HarvestState = HarvestState.IDLE

        # Pass the first frame to the model so it can start running
        self.model.set_input_frame(self.cam.get_frame())

        # Main loop
        print("Entering interface loop")
        self.enable_next_input()
        while self.run.is_set():
            
            # Manage model and visuals
            if self.model.new_results():

                # Get the next frame and pass it to the model
                self.model.set_input_frame(self.cam.get_frame())
                
                # Get results
                frames, results = self.model.get_results()
                rgb_frame, depth_frame = frames

            # Parse user input and update state machine
            usr_input: Optional[str] = self.get_input()
            if usr_input is not None:
                tokens: list[str] = usr_input.split()
                
                # Ping command
                if tokens[0] == "ping":
                    print("Pong")
                    self.enable_next_input()

                # Home command
                if usr_input == "home":
                    self.serial.send("HOME ")
                    print("Waiting for ack")
                    self.serial.await_ack()
                    print("Got ack")
                    self.enable_next_input()

                # List tomatoes command
                if tokens[0] == "ls":
                    if not results:
                        print("Model has not produced any results yet")
                    else:
                        id_list: np.ndarray
                        coords_list: np.ndarray
                        id_list, coords_list = TH_Model.get_coords(depth_frame, results)
                        for tomato_id, center in zip(id_list, coords_list):
                            print(f"Tomato {tomato_id:<2} | {center[0]:<10.3f}{center[1]:<10.3f}{center[2]:<10.3f}")
                    self.enable_next_input()

                # Go to single tomato command
                if tokens[0] == "pick" and tokens[1].isdigit():
                    target_id: int = int(tokens[1])
                    if target_id in results.boxes.id:
                        print("Moving to tomato")
                    else:
                        print(f"Tomato with id {target_id} not found.")

                # Automatic picking
                if tokens[0] == "pick" and tokens[1] == "all":
                    print("To be implmeneted")
                    self.enable_next_input()

            # Show the the next frame, then sleep
            if results:
                self.visual.show_frame(results.plot(
                    line_width=2,
                    conf=False,
                    probs=False,
                ))
            sleep(0.1)
