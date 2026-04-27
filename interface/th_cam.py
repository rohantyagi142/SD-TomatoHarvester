from __future__ import annotations
from types import TracebackType
from typing import Optional, Type
from depthai import MessageQueue, CameraBoardSocket, Pipeline, ADatatype
from depthai.node import Camera, StereoDepth, Sync
import numpy as np
from time import sleep

class TH_Cam:
    """
    Object that manages the oakd depth camera. Designed so a frame is retreived from the camera only when it is required.
    """

    def __init__(self):
        self.pipeline: Pipeline
        self.queue: MessageQueue
        self.cam: Camera
        self.pipeline, self.queue, self.cam = TH_Cam.setup_cam()
        
    def __enter__(self) -> TH_Cam:
        print("Starting depth cam pipeline")
        self.pipeline.start()
        return self

    def __exit__(
        self,
        exc_type: Optional[Type[BaseException]],
        exc_val: Optional[BaseException],
        exe_tb: Optional[TracebackType],
    ) -> None:
        print("Stopping pipeline")
        self.pipeline.stop()

    def get_frame(self) -> tuple[np.ndarray, np.ndarray]:
        """
        Gets a single rgb and depth frame from the oak d camera.
        """
        messageGroup: ADatatype = self.queue.get()
        return (
            messageGroup["rgb"].getCvFrame(),
            messageGroup["depth_aligned"].getFrame()  # uint16, depth in millimeters
        )

    @staticmethod
    def setup_cam() -> tuple[Pipeline, MessageQueue, Camera]: 
        """
        Sets up the oak d depth camera according to examples in their docuentation.
        """
        print("Setting up depth camera")
        RGB_SOCKET: CameraBoardSocket = CameraBoardSocket.CAM_A
        LEFT_SOCKET: CameraBoardSocket = CameraBoardSocket.CAM_B
        RIGHT_SOCKET: CameraBoardSocket = CameraBoardSocket.CAM_C

        pipeline: Pipeline = Pipeline()

        camRgb: Camera = pipeline.create(Camera).build(RGB_SOCKET)
        left: Camera = pipeline.create(Camera).build(LEFT_SOCKET)
        right: Camera = pipeline.create(Camera).build(RIGHT_SOCKET)
        stereo = pipeline.create(StereoDepth)
        sync = pipeline.create(Sync)

        stereo.setExtendedDisparity(True)

        rgbOut = camRgb.requestOutput(size=(1280, 960), enableUndistortion=True)
        leftOut = left.requestOutput(size=(640, 400))
        rightOut = right.requestOutput(size=(640, 400))

        rgbOut.link(sync.inputs["rgb"])
        leftOut.link(stereo.left)
        rightOut.link(stereo.right)

        stereo.depth.link(sync.inputs["depth_aligned"])
        rgbOut.link(stereo.inputAlignTo)

        queue: MessageQueue = sync.out.createOutputQueue()
        
        return (pipeline, queue, camRgb)

                