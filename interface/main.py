from typing import Any
import time
import cv2
import numpy as np
from PIL import Image
from inference import get_model
import supervision as sv


# Find All Available Cameras
def find_all_cameras(max_index=10):
    available_cameras = []

    for i in range(max_index):
        cap = cv2.VideoCapture(i)

        if cap.isOpened():
            # Get camera info
            width = cap.get(cv2.CAP_PROP_FRAME_WIDTH)
            height = cap.get(cv2.CAP_PROP_FRAME_HEIGHT)
            fps = cap.get(cv2.CAP_PROP_FPS)
            available_cameras.append(
                {
                    "index": i,
                    "width": int(width),
                    "height": int(height),
                    "fps": int(fps),
                }
            )

        cap.release()

    return available_cameras


# Display camera options and let user select
def select_camera():
    cameras = find_all_cameras()

    if not cameras:
        print("Error: No cameras found.")
        exit()

    print("Available cameras:")
    print("-" * 50)
    for cam in cameras:
        print(
            f"Camera {cam['index']}: {cam['width']}x{cam['height']} @ {cam['fps']}fps"
        )

    while True:
        try:
            choice = int(input(f"\nSelect camera (0-{len(cameras)-1}): "))
            if 0 <= choice < len(cameras):
                selected_cam = cameras[choice]
                cap = cv2.VideoCapture(selected_cam["index"])
                if cap.isOpened():
                    print(f"Using camera {selected_cam['index']}")
                    return cap, selected_cam["index"]
                else:
                    print("Failed to open selected camera. Please try another.")
            else:
                print("Invalid selection. Please try again.")
        except ValueError:
            print("Please enter a valid number.")


if __name__ == "__main__":

    # Select camera
    cap, cam_index = select_camera()

    last_time: float = time.time()
    time_delta: float

    # Create trackers
    tracker: sv.ByteTrack = sv.ByteTrack(
        track_activation_threshold=0.5,
        lost_track_buffer=60,
        minimum_consecutive_frames=30,
    )

    # Create Annotators
    box_annotator = sv.BoxAnnotator(color_lookup=sv.ColorLookup.INDEX)
    label_annotator = sv.LabelAnnotator(color_lookup=sv.ColorLookup.INDEX)

    # Load Roboflow Model
    print("Getting model from roboflow")
    model = get_model(model_id="tomato-detection-6e2bq/5")

    # Main Loop
    print("\nStarting tomato detection...")
    print("-" * 50)

    while True:

        ret: bool
        frame: cv2.typing.MatLike
        ret, frame = cap.read()

        if not ret:
            print("Failed to grab frame, exiting...")
            break

        # BGR → RGB
        rgb_frame: cv2.typing.MatLike = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        image: Image.Image = Image.fromarray(rgb_frame)

        # Crop to square retaining original height, then downscale to 512x512
        width: int
        height: int
        width, height = image.size
        if width > height:
            left: int = (width - height) // 2
            image = image.crop((left, 0, left + height, height))
        image = image.resize((512, 512))

        # Inference
        results: Any = model.infer(image)[0]
        detections: sv.Detections = sv.Detections.from_inference(results)

        # Update trackers
        detections = tracker.update_with_detections(detections)

        # Create annotations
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
        if len(detections) > 0:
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
        cv2.imshow("Tomato Detection (Webcam)", annotated_bgr)
        cv2.waitKey(1)

    # Cleanup
    cap.release()
    cv2.destroyAllWindows()
