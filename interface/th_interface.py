from enum import Enum
from ultralytics.engine.results import Results
from interface.th_serial import TH_Serial
from interface.th_cam import TH_Cam
from interface.th_visuals import TH_Visuals
from interface.th_model import TH_Model
from interface.th_geometry import TH_Geometry
from threading import Thread, Event, Lock
from types import TracebackType
from typing import Optional, Type
from time import sleep
from torch import Tensor
import numpy as np
import cv2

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
        prev_serial_busy: bool = False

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

                # Conf command
                if tokens[0] == "conf":
                    if len(tokens) == 1:
                        print(f"Current model confidence threshold = {self.model.conf}")
                    else:
                        self.model.conf = float(tokens[1])
                        print(f"Set model confidence threshold to {float(tokens[1])}")
                    self.enable_next_input()

                # Home command
                if tokens[0] == "home":
                    self.serial.home()

                # Execute sequence of raw commands
                if tokens[0] == "execute":
                    cmd_list: list[str] = eval(" ".join(tokens[1:]))
                    self.serial.execute_cmds(cmd_list)

                # List tomatoes command
                if tokens[0] == "ls":
                    if not results:
                        print("Model has not produced any results yet")
                    else:
                        id_list: np.ndarray
                        coords_list: np.ndarray
                        id_list, coords_list = TH_Model.get_coords(depth_frame, results)
                        print(f"{'Tomato':<10} | {'X cam m':<10}{'Y cam m':<10}{'Z cam m':<10} | {'X gan m':<10}{'Y gan m':10}{'Z gan m':<10} | {'X gan step':<12}{'Y gan step':<12}{'Z gan step':<12}")
                        for tomato_id, center in zip(id_list, coords_list):
                            coords_gantry_metric: np.ndarray = TH_Geometry.convert_A_from_C_to_G(center)
                            coords_gantry_steps: np.ndarray = TH_Geometry.coords_gantry_m_to_steps(coords_gantry_metric) 
                            print(f"{tomato_id:<10} | {center[0]:<10.3f}{center[1]:<10.3f}{center[2]:<10.3f} | {coords_gantry_metric[0]:<10.3f}{coords_gantry_metric[1]:<10.3f}{coords_gantry_metric[2]:<10.3f} | {coords_gantry_steps[0]:<12}{coords_gantry_steps[1]:<12}{coords_gantry_steps[2]:<12}")
                    self.enable_next_input()

                # Move to coordinates
                if tokens[0] == "move":
                    if not self.serial.move(int(tokens[1]), int(tokens[2]), int(tokens[3])):
                        print("An input is out of bounds, cannot move.")
                        self.enable_next_input()

                # Go to single tomato command
                if tokens[0] == "pick" and tokens[1].isdigit():
                    target_id: int = int(tokens[1])

                    id_list: np.ndarray
                    coords_list: np.ndarray
                    id_list, coords_list = TH_Model.get_coords(depth_frame, results) 
                    coord: Optional[np.ndarray] = next(
                        (c for i, c in zip(id_list, coords_list) if i == target_id),
                        None
                    )

                    if coord is None:
                        print("Tomato not found")
                        self.enable_next_input()
                    else:
                        x: int
                        y: int
                        z: int
                        x, y, z = tuple(
                            TH_Geometry.coords_gantry_m_to_steps(TH_Geometry.convert_A_from_C_to_G(coord))
                        )
                        print(f"Moving to tomato {target_id} at {x} {y} {z}")
                        self.serial.move(x, y, z)

                # Automatic picking
                if tokens[0] == "pick" and tokens[1] == "all":

                    # Get the list of tomato centers in gantry step coords
                    id_list: np.ndarray
                    coords_list: np.ndarray
                    id_list, coords_list = TH_Model.get_coords(depth_frame, results)
                    coords_list = list(
                       np.array(TH_Geometry.coords_gantry_m_to_steps(TH_Geometry.convert_A_from_C_to_G(c)))
                       for c in coords_list
                    )

                    # Plan
                    coords_list = TH_Geometry.path_planner(coords_list)
                    print(coords_list)

                    # Assemble route 
                    route_list: list[np.ndarray] = []
                    tomato: np.ndarray
                    for tomato in coords_list:
                        route_list.append(tomato + np.array([0, 0, -20000]))
                        route_list.append(tomato + np.array([0, 0, -5000]))
                        route_list.append(tomato + np.array([0, 0, -20000]))
                    route_list.append(route_list[-1] + np.array([0, 0, 1000-route_list[-1][2]]))

                    # Execute commands
                    self.serial.execute_cmds(
                        list(f"CO {target[0]} {target[1]} {target[2]}" for target in route_list)
                    )

            # Enable input again if ACK is received
            if not self.serial.is_busy() and prev_serial_busy:
                self.enable_next_input()
            prev_serial_busy = self.serial.is_busy()

            # Show the the next frame, then sleep
            if results:
                self.visual.show_frame(
                    results.plot(
                        line_width=2,
                        conf=False,
                        probs=False,
                    )
                )
            else:
                self.visual.show_frame(self.cam.get_frame()[0])
            sleep(0.1)
