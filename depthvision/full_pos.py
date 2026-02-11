#!/usr/bin/env python3

import numpy as np
import cv2
import depthai as dai
from ultralytics import YOLO

model = YOLO("yolov8n.pt")
#TARGET_CLASS = 47  # Apple in COCO
TARGET_CLASS = 0 # Human in COCO

RGB_SOCKET = dai.CameraBoardSocket.CAM_A
LEFT_SOCKET = dai.CameraBoardSocket.CAM_B
RIGHT_SOCKET = dai.CameraBoardSocket.CAM_C

pipeline = dai.Pipeline()
platform = pipeline.getDefaultDevice().getPlatform()

camRgb = pipeline.create(dai.node.Camera).build(RGB_SOCKET)
left = pipeline.create(dai.node.Camera).build(LEFT_SOCKET)
right = pipeline.create(dai.node.Camera).build(RIGHT_SOCKET)
stereo = pipeline.create(dai.node.StereoDepth)
sync = pipeline.create(dai.node.Sync)

stereo.setExtendedDisparity(True)

rgbOut = camRgb.requestOutput(size=(1280, 960), enableUndistortion=True)
leftOut = left.requestOutput(size=(640, 400))
rightOut = right.requestOutput(size=(640, 400))

rgbOut.link(sync.inputs["rgb"])
leftOut.link(stereo.left)
rightOut.link(stereo.right)

stereo.depth.link(sync.inputs["depth_aligned"])
rgbOut.link(stereo.inputAlignTo)

queue = sync.out.createOutputQueue()

# Connect to device and start pipeline
with pipeline:
    pipeline.start()

    device = pipeline.getDefaultDevice()
    calib = device.readCalibration()

    rgb_width = 1280
    rgb_height = 960

    K = calib.getCameraIntrinsics(
        RGB_SOCKET,
        rgb_width,
        rgb_height
    )

    fx = K[0][0]
    fy = K[1][1]
    cx = K[0][2]
    cy = K[1][2]

    print("\n=== RGB Camera Intrinsics ===")
    print(f"fx={fx:.3f}, fy={fy:.3f}, cx={cx:.3f}, cy={cy:.3f}")

    windowName = "rgb-with-center-depth"
    cv2.namedWindow(windowName, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(windowName, 1280, 720)

    while True:
        messageGroup = queue.get()
        assert isinstance(messageGroup, dai.MessageGroup)

        frameRgb = messageGroup["rgb"]
        frameDepth = messageGroup["depth_aligned"]

        frame = frameRgb.getCvFrame()
        results = model(frame)[0]

        depthFrame = frameDepth.getFrame()  # uint16, depth in millimeters

        h, w = frame.shape[:2]
        frame_cx = w / 2
        frame_cy = h / 2

        detected = None

        for r in results.boxes:
            cls = int(r.cls[0])
            if cls != TARGET_CLASS:
                continue

            x1, y1, x2, y2 = map(int, r.xyxy[0])
            conf = float(r.conf[0])

            if detected is None or conf > detected["conf"]:
                detected = {
                    "bbox": (x1, y1, x2, y2),
                    "conf": conf
                }

        if detected:
            x1, y1, x2, y2 = detected["bbox"]

            obj_cx = (x1 + x2) / 2
            obj_cy = (y1 + y2) / 2

            centerDepth = depthFrame[int(obj_cy), int(obj_cx)]

            if centerDepth == 0:
                depthText = "Depth:invalid"
                X = Y = 0
            else:
                Z = centerDepth / 1000.0
                depthText = f"Depth:{Z:.2f} m"

                X = (obj_cx - cx) * Z / fx
                Y = (obj_cy - cy) * Z / fy

            cv2.drawMarker(
                frame,
                (int(obj_cx), int(obj_cy)),
                (0, 255, 0),
                cv2.MARKER_CROSS,
                20,
                2,
            )

            cv2.rectangle(
                frame,
                (int(x1), int(y1)),
                (int(x2), int(y2)),
                (0, 255, 0),
                2,
            )

            if X > 0:
                x_pos = "Rt"
            else:
                x_pos = "Lt"

            if Y > 0:
                y_pos = "Dn"
            else:
                y_pos = "Up"

            if X is not None:
                position_text = f"X={abs(X):.2f}m {x_pos}, Y={abs(Y):.2f}m {y_pos}"
            else:
                position_text = "X=invalid, Y=invalid"

            label = f"{depthText} | {position_text}"

            cv2.putText(
                frame,
                label,
                (10, 30),
                cv2.FONT_HERSHEY_SIMPLEX,
                1,
                (0, 255, 0),
                2,
            )

        cv2.imshow(windowName, frame)
        if cv2.waitKey(1) == ord("q"):
            break

