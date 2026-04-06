from __future__ import annotations
import cv2
from types import TracebackType
from typing import Type, Optional
import numpy as np

class TH_Visuals:
    
    def __init__(self, window_name: str, win_x: int = 1280, win_y: int = 720):
        self.window_name: str = window_name
        self.win_x: int = win_x
        self.win_y: int = win_y

    def __enter__(self) -> TH_Visuals:
        print("Setting up opencv")
        cv2.namedWindow(self.window_name, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(self.window_name, self.win_x, self.win_y)
        return self

    def __exit__(
        self,
        exc_type: Optional[Type[BaseException]],
        exc_val: Optional[BaseException],
        exe_tb: Optional[TracebackType],
    ) -> None:
        print("Closing opencv windows")
        cv2.destroyAllWindows()

    def show_frame(self, frame: np.ndarray) -> None:
        cv2.imshow(self.window_name, frame)
        cv2.waitKey(1)