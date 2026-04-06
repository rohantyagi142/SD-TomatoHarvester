from __future__ import annotations
from ultralytics import YOLO
from ultralytics.engine.results import Results, Boxes
from types import TracebackType
from typing import Optional, Type
from pathlib import Path
from threading import Thread, Lock, Event
import numpy as np
from time import sleep

class TH_Model:
    """
    Starts a thread that runs a YOLO model on input frames as often as possible.
    If multiple result requests are made before the model can run again, the latest results are returned.
    """
    
    def __init__(self, weights_file: Path):
        self.weights_file: Path = weights_file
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
                    conf=0.7,
                    verbose=False,
                )[0]
                with self.lock:
                    self._new_frame = False
                    self._new_results_ready = True
                    self._output_frame = frame
                    self._output_results = results
            else:
                sleep(0.1)
