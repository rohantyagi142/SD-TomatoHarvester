from typing import Any
import time
import cv2
import numpy as np
from PIL import Image
from inference import get_model
import supervision as sv
import depthai as dai

if __name__ == "__main__":

    # load roboflow model
    print("getting model from roboflow")
    model = get_model(model_id="tomato-detection-6e2bq/5")

    # Create trackers
    print("Creating trackers and anatators")
    tracker: sv.ByteTrack = sv.ByteTrack(
        track_activation_threshold=0.5,
        lost_track_buffer=60,
        minimum_consecutive_frames=30,
    )

    # Connect to camera
    print("Connecting to camera")
    RGB_SOCKET = dai.CameraBoardSocket.CAM_A
    LEFT_SOCKET = dai.CameraBoardSocket.CAM_B
    RIGHT_SOCKET = dai.CameraBoardSocket.CAM_C

    # Create Annotators
    print("Creating annotators")
    box_annotator: sv.BoxAnnotator = sv.BoxAnnotator(color_lookup=sv.ColorLookup.INDEX)
    label_annotator: sv.LabelAnnotator = sv.LabelAnnotator(color_lookup=sv.ColorLookup.INDEX)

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

    # Create cv2 window
    print("Creating cv2 window")
    window_name: str = "tomato_harvester"
    cv2.namedWindow(window_name, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(window_name, 1280, 720)

    # Connect to device and start pipeline
    print("Starting pipeline")
    with pipeline:
        pipeline.start()

        device = pipeline.getDefaultDevice()
        calib = device.readCalibration()

        last_time: float = time.time()
        time_delta: float

        # Main Loop
        print("\nStarting tomato detection...")
        print("-" * 50)

        while True:

            print("Getting frame")
            messageGroup = queue.get()
            assert isinstance(messageGroup, dai.MessageGroup)

            frameRgb = messageGroup["rgb"]
            frameDepth = messageGroup["depth_aligned"]

            # # BGR → RGB
            # rgb_frame: cv2.typing.MatLike = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            frame: np.ndarray = frameRgb.getCvFrame()
            image: Image.Image = Image.fromarray(frame)

            # Crop to square retaining original height, then downscale to 512x512
            print("Scaling")
            width: int
            height: int
            width, height = image.size
            if width > height:
                left: int = (width - height) // 2
                image = image.crop((left, 0, left + height, height))
            image = image.resize((512, 512))

            # Inference
            print("Inferring")
            results: Any = model.infer(image)[0]
            detections: sv.Detections = sv.Detections.from_inference(results)

            # Update trackers
            print("Update trackers")
            detections = tracker.update_with_detections(detections)

            # Create annotations
            print("Annotating")
            labels: list[str] = [f"#{id}" for id in detections.tracker_id]
            annotated_frame = box_annotator.annotate(scene=image, detections=detections)
            annotated_frame = label_annotator.annotate(
                scene=annotated_frame,
                detections=detections,
                labels=labels,
            )

            # Print tomato locations and confidences if any persisting detections
            time_delta = time.time() - last_time
            last_time = time.time()
            print(
                f"🍅 Found {len(detections)} persisting tomato(s) in {time_delta} seconds:"
            )
            for i, (bbox, confidence) in enumerate(
                zip(detections.xyxy, detections.confidence)
            ):
                x1, y1, x2, y2 = bbox
                center_x = (x1 + x2) / 2
                center_y = (y1 + y2) / 2
                print(
                    f"  Tomato {i+1}: Center({center_x:.1f}, {center_y:.1f}) | Confidence: {confidence:.2%}"
                )
            print("-" * 30)

            # RGB → BGR
            annotated_np: np.ndarray = np.array(annotated_frame)
            annotated_bgr: cv2.typing.MatLike = cv2.cvtColor(
                annotated_np, cv2.COLOR_RGB2BGR
            )

            # Add FPS overlay
            fps: float = 1.0 / time_delta if time_delta > 0 else 0
            cv2.putText(
                annotated_bgr,
                f"FPS: {fps:.1f}",
                (10, 30),
                cv2.FONT_HERSHEY_SIMPLEX,
                1,
                (20, 20, 255),
                2,
            )

            # Display
            print("Displaying frame")
            cv2.imshow(window_name, frame)
            cv2.waitKey(1)

    # Cleanup
    cv2.destroyAllWindows()
