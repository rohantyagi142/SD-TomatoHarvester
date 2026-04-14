from __future__ import annotations
import cv2
from types import TracebackType
from typing import Type, Optional
import numpy as np

GREEN: tuple[int, int, int] = (0, 255, 0)
GREY: tuple[int, int, int] = (200, 200, 200)

class TH_Visuals:
    
    def __init__(self, window_name: str, win_x: int = 900, win_y: int = 700):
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

    @staticmethod
    def plot_frames(img: np.ndarray, id_list: np.ndarray, xyxy_list: np.ndarray, loc_valid_list: np.ndarray) -> np.ndarray:
        for tom_id, xyxy, valid in zip(id_list, xyxy_list, loc_valid_list):

            pt1: tuple[int, int] = tuple(int(x) for x in xyxy[0:2])
            pt2: tuple[int, int] = tuple(int(x) for x in xyxy[2:4])
            color: tuple[int, int, int] = GREEN if valid else GREY

            cv2.rectangle(img, pt1, pt2, color, 2)
            cv2.putText(img, str(tom_id), (pt1[0], pt1[1]-10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)

        return img