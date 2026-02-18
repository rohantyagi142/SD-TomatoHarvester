import cv2
import numpy as np
from PIL import Image
from inference import get_model
import supervision as sv
import time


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

    # Create Annotators
    box_annotator = sv.BoxAnnotator()
    label_annotator = sv.LabelAnnotator()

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
        rgb_frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        image = Image.fromarray(rgb_frame)

        # Crop to square retaining original height, then downscale to 512x512
        w, h = image.size
        if w > h:
            left = (w - h) // 2
            image = image.crop((left, 0, left + h, h))
        image = image.resize((512, 512))

        # Inference
        results = model.infer(image)[0]
        detections = sv.Detections.from_inference(results)

        # Filter detections by confidence (>50%)
        high_confidence_mask = detections.confidence > 0.5
        filtered_detections = detections[high_confidence_mask]

        # Print tomato locations and confidences if any high-confidence detections
        time_delta = time.time() - last_time
        last_time = time.time()
        if len(filtered_detections) > 0:
            print(
                f"🍅 Found {len(filtered_detections)} tomato(s) in {time_delta} seconds:"
            )
            for i, (bbox, confidence) in enumerate(
                zip(filtered_detections.xyxy, filtered_detections.confidence)
            ):
                x1, y1, x2, y2 = bbox
                center_x = (x1 + x2) / 2
                center_y = (y1 + y2) / 2
                print(
                    f"  Tomato {i+1}: Center({center_x:.1f}, {center_y:.1f}) | Confidence: {confidence:.2%}"
                )
            print("-" * 30)

        # Annotate only high-confidence detections
        annotated = box_annotator.annotate(scene=image, detections=filtered_detections)

        annotated = label_annotator.annotate(
            scene=annotated, detections=filtered_detections
        )

        # RGB → BGR
        annotated_np = np.array(annotated)
        annotated_bgr = cv2.cvtColor(annotated_np, cv2.COLOR_RGB2BGR)

        # Add FPS overlay
        fps = 1.0 / time_delta if time_delta > 0 else 0
        cv2.putText(
            annotated_bgr,
            f"FPS: {fps:.1f}",
            (10, 30),
            cv2.FONT_HERSHEY_SIMPLEX,
            1,
            (255, 255, 255),
            2,
        )

        # Display
        cv2.imshow("Tomato Detection (Webcam)", annotated_bgr)
        cv2.waitKey(1)

    # Cleanup
    cap.release()
    cv2.destroyAllWindows()
