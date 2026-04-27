from enum import Enum
from ultralytics.engine.results import Results
from interface.th_serial import TH_Serial, X_STEP_MAX, Y_STEP_MAX, Z_STEP_MAX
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
        """
        Gets the last input the user entered. If the user has not provided another input since this was called
        last, this function returns None.
        """
        with self.lock:
            raw_input: str = self._latest_input
            self._latest_input = None
            return raw_input

    def enable_next_input(self) -> None:
        """
        Must be called after a user input is received to prompt the input thread to get another input from the user.
        A command that needs time to run can delay calling this function to force the user to wait for the command
        completeion before they can enter a new command.
        """
        with self.lock:
            self._enable_input = True
    
    def controller_loop(self) -> None:
        """
        Thread that coordinates other resources and runs the main state machine of the gantry.
        """
        self.run.set()

        # Define variables for later use
        frames: tuple[np.ndarray, np.ndarray]
        rgb_frame: np.ndarray
        depth_frame: np.ndarray
        results: Optional[Results] = None
        prev_serial_busy: bool = False

        id_list: Optional[np.ndarray] = None
        coords_cam_m: Optional[np.ndarray] = None
        coords_gan_m: Optional[np.ndarray] = None
        coords_gan_steps: Optional[np.ndarray] = None
        coords_in_range: Optional[np.ndarray] = None

        # Pass the first frame to the model so it can start running
        self.model.set_input_frame(self.cam.get_frame())

        # Main loop
        print("Entering interface loop")
        self.enable_next_input()
        while self.run.is_set():
            
            # Manage model and visuals
            if self.model.new_results():

                # Get results
                frames, results = self.model.get_results()
                rgb_frame, depth_frame = frames
                if results.boxes.id is not None:
                    id_list, coords_cam_m = TH_Model.get_coords(depth_frame, results)
                    coords_gan_m = np.array(list(TH_Geometry.convert_A_from_C_to_G(cam_m) for cam_m in coords_cam_m))
                    coords_gan_steps = np.array(list(TH_Geometry.coords_gantry_m_to_steps(gan_m) for gan_m in coords_gan_m))
                    coords_in_range = np.array(list(
                        (0 <= xyz[0] <= X_STEP_MAX and 0 <= xyz[1] <= Y_STEP_MAX and 0 <= xyz[2] <= Z_STEP_MAX)
                        for xyz in coords_gan_steps
                    ))

                # Get the next frame and pass it to the model
                self.model.set_input_frame(self.cam.get_frame())

            # Parse user input and update state machine
            usr_input: Optional[str] = self.get_input()
            if usr_input is not None:
                tokens: list[str] = usr_input.split()
                
                # Ping command
                if tokens[0] == "ping":
                    print("Pong")
                    self.enable_next_input()

                # Conf command
                elif tokens[0] == "conf":
                    if len(tokens) == 1:
                        print(f"Current model confidence threshold = {self.model.conf}")
                    else:
                        self.model.conf = float(tokens[1])
                        print(f"Set model confidence threshold to {float(tokens[1])}")
                    self.enable_next_input()

                # Home command
                elif tokens[0] == "home":
                    self.serial.home()

                # Move to origin command
                elif tokens[0] == "moveo":
                    self.serial.execute_cmds(["CO 1000 1000 1000"])

                # Execute sequence of raw commands
                elif tokens[0] == "execute":
                    cmd_list: list[str] = eval(" ".join(tokens[1:]))
                    self.serial.execute_cmds(cmd_list)

                # List tomatoes command
                elif tokens[0] == "ls":
                    if not results:
                        print("Model has not produced any results yet")
                    else:
                        print(f"{'Tomato':<10} | {'X cam m':<10}{'Y cam m':<10}{'Z cam m':<10} | {'X gan m':<10}{'Y gan m':10}{'Z gan m':<10} | {'X gan step':<12}{'Y gan step':<12}{'Z gan step':<12}")
                        for tom_id, cam_m, gan_m, gan_steps in zip(id_list, coords_cam_m, coords_gan_m, coords_gan_steps):
                            print(f"{tom_id:<10} | {cam_m[0]:<10.3f}{cam_m[1]:<10.3f}{cam_m[2]:<10.3f} | {gan_m[0]:<10.3f}{gan_m[1]:<10.3f}{gan_m[2]:<10.3f} | {gan_steps[0]:<12}{gan_steps[1]:<12}{gan_steps[2]:<12}")
                    self.enable_next_input()

                # Move to coordinates
                elif tokens[0] == "move":
                    if not self.serial.move(int(tokens[1]), int(tokens[2]), int(tokens[3])):
                        print("An input is out of bounds, cannot move.")
                        self.enable_next_input()

                # Go to single tomato command
                elif tokens[0] == "pick" and tokens[1].isdigit():
                    target_id: int = int(tokens[1])

                    loc_gan_steps: Optional[np.ndarray] = next(
                        (c for i, c in zip(id_list, coords_gan_steps) if i == target_id),
                        None
                    )

                    if loc_gan_steps is None:
                        print("Tomato not found")
                        self.enable_next_input()
                    else:
                        x: int
                        y: int
                        z: int
                        x, y, z = tuple(loc_gan_steps)
                        print(f"Moving to tomato {target_id} at {x} {y} {z}")
                        self.serial.move(x, y, z)

                # Automatic picking
                elif tokens[0] == "pick" and tokens[1] == "all":

                    # Plan
                    reachable_coords: list[np.ndarray] = list(c for c, v in zip(coords_gan_steps, coords_in_range) if v)
                    print(f"Picking {len(reachable_coords)} tomatoes")
                    print("\n".join(str(c) for c in reachable_coords))

                    reachable_coords = TH_Geometry.path_planner(reachable_coords)

                    # Assemble route 
                    route_list: list[np.ndarray] = []
                    tomato: np.ndarray
                    for tomato in reachable_coords:
                        route_list.append(tomato + np.array([0, 0, -20000]))
                        route_list.append(tomato + np.array([0, 0, -5000]))
                        route_list.append(tomato + np.array([0, 0, -20000]))
                    route_list.append(route_list[-1] + np.array([0, 0, 1000-route_list[-1][2]]))

                    # Execute commands
                    self.serial.execute_cmds(
                        list(f"CO {target[0]} {target[1]} {target[2]}" for target in route_list)
                    )

                # Invlaid command
                else:
                    print("Invalid command")
                    self.enable_next_input()

            # Enable input again if ACK is received
            if not self.serial.is_busy() and prev_serial_busy:
                self.enable_next_input()
            prev_serial_busy = self.serial.is_busy()

            # Show the the next frame, then sleep
            if results is not None and id_list is not None:
                self.visual.show_frame(
                    TH_Visuals.plot_frames(
                        results.orig_img,
                        id_list,
                        results.boxes.xyxy,
                        coords_in_range,
                    )
                )
            else:
                self.visual.show_frame(self.cam.get_frame()[0])
            sleep(0.1)
