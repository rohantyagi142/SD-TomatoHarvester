from __future__ import annotations
from types import TracebackType
from typing import Optional, Type
from threading import Thread, Lock, Event
from time import sleep
from interface.th_geometry import CX, CY, FX, FY
from ultralytics import YOLO
from ultralytics.engine.results import Results
from pathlib import Path
import numpy as np
from torch import Tensor

class TH_Model:
    """
    Starts a thread that runs a YOLO model on input frames as often as possible.
    If multiple result requests are made before the model can run again, the latest results are returned.
    """
    
    def __init__(self, weights_file: Path, conf: float = 0.7):
        self.weights_file: Path = weights_file
        self.conf: float = conf
        self.model: YOLO = YOLO(self.weights_file)

        # Threading instance variables
        self.model_thread: Optional[Thread] = None
        self.run: Event = Event()
        self.lock: Lock = Lock()
        self._new_results_ready: bool = False
        self._new_frame: bool = False
        self._input_frame: Optional[tuple[np.ndarray, np.ndarray]] = None
        self._output_frame: Optional[tuple[np.ndarray, np.ndarray]] = None
        self._output_results: Optional[Results] = None

    def __enter__(self) -> TH_Model:
        print("Setting up model and starting model thread")
        self.run.set()
        self.model_thread = Thread(target=self.model_thread_func)
        self.model_thread.start()
        return self

    def __exit__(
        self,
        exc_type: Optional[Type[BaseException]],
        exc_val: Optional[BaseException],
        exe_tb: Optional[TracebackType],
    ) -> None:
        print("Stopping model thread")
        self.run.clear()
        if self.model_thread.is_alive():
            self.model_thread.join()

    def set_input_frame(self, frame: tuple[np.ndarray, np.ndarray]) -> None:
        """
        Sets the input frame and flags model to run on it.
        
        :param frame: New input frame
        """
        with self.lock:
            self._input_frame = frame
            self._new_frame = True

    def new_results(self) -> bool:
        """
        Checks if new reults are ready.
        
        :returns: True if new results are ready, false otherwise
        """
        with self.lock:
            return self._new_results_ready

    def get_results(self) -> tuple[tuple[np.ndarray, np.ndarray], Results]:
        """
        Gets the last frame and results the model ran on.

        :returns: The last frame the model ran on and result the model produced
        """
        with self.lock:
            self._new_results_ready = False
            return (self._output_frame, self._output_results)

    def model_thread_func(self) -> None:
        """
        Thread that runs the model on input frames as often as possible.
        """
        
        new_frame: bool = False
        frame: tuple[np.ndarray, np.ndarray]

        print("Entering model loop")
        while self.run.is_set():

            # Update state in thread safely
            with self.lock:
                new_frame = self._new_frame
                frame = self._input_frame

            # If there is a new frame then run model, otherwise sleep for a bit
            if new_frame:
                results: Results = self.model.track(
                    source=frame[0],
                    persist=True,
                    conf=self.conf,
                    verbose=False,
                )[0]
                with self.lock:
                    self._new_frame = False
                    self._new_results_ready = True
                    self._output_frame = frame
                    self._output_results = results
            else:
                sleep(0.1)

    @staticmethod
    def adjacent_pixels(depth_frame, obj_cx, obj_cy):
        """
        A quick and dirty search algorithm given the depthFrame 2D Array giving depth for each pixel as well as the bbox center coords in X and Y (pixel values)

        The algorithm DOES NOT remember points it has already checked, so it will check inner rings when the ring value increases. Scaling this search algorithm to search a wider range is as easy as increasing the LIMIT value, but the algorithm is very costly considering it does not remember previously checked points
        """
        LIMIT = 3

        #Check the center first, this is redundant but ensures we start with the best guess for the true object center of mass
        if (depth_frame[int(obj_cy), int(obj_cx)] != 0):
            return depth_frame[obj_cy, obj_cx]

        #Determines how many rings out we search, this search does not keep track of previously checked points
        for ring in range(0, LIMIT):
            
            #Expands the bounds of both for loops with each ring increment, -1 is inclusive which is why its used instead of -2
            for x in range(-1 - ring, 2 + ring):

                for y in range(-1 - ring, 2 + ring):

                    #Check the specific entry in the depthFrame with the pixel offsets and check if the reading is valid
                    if (depth_frame[int(obj_cy) + y, int(obj_cx) + x] != 0):
                        return depth_frame[obj_cy + y, obj_cx + x]

        return 0

    @staticmethod
    def get_coords(depth_frame: np.ndarray, results: Results) -> tuple[np.ndarray, np.ndarray]:
        """
        Extracts a list of object ids and coordinates in meters from the camera coordinate frame.
        """
        id_list: list[int] = []
        coords_list: list[tuple[float, float, float]] = []

        tomato_id: int
        xywh: np.ndarrauy
        for tomato_id, xywh in zip(results.boxes.id, (x.numpy() for x in results.boxes.xywh)):
            id_list.append(int(tomato_id))
            
            # Calculate depth at center of detection
            depth: float = TH_Model.adjacent_pixels(depth_frame, int(xywh[0]), int(xywh[1])) / 1000   # In meters

            # Translate center and depth coordinates to gantry frame coordinates
            coords_list.append((
                (xywh[0] - CX) * depth / FX,
                -1 * (xywh[1] - CY) * depth / FY, #Inverted on purpose so the (-) sign actually corresponds with conventional up and down 
                depth,
            ))

        return (np.asarray(id_list), np.array(coords_list))