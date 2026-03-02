#!/usr/bin/env python3

import numpy as np
import depthai as dai
from inference import get_model
import matplotlib.pyplot as plt
import matplotlib.patches as patches
from PIL import Image
import supervision as sv

# load roboflow model
print("getting model from roboflow")
model = get_model(model_id="tomato-detection-6e2bq/5")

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

# Setup matplotlib for real-time display
plt.ion()  # Interactive mode
fig, ax = plt.subplots(figsize=(12, 8))
plt.title("Tomato Harvester - Detection Results")

def display_frame_with_boxes(frame, detections):
    ax.clear()
    ax.imshow(frame)
    ax.set_title("Tomato Detection")
    ax.axis('off')  # Hide axes for cleaner look
    
    # Draw bounding boxes
    if detections is not None and len(detections.xyxy) > 0:
        for i, (bbox, confidence) in enumerate(zip(detections.xyxy, detections.confidence)):
            x1, y1, x2, y2 = bbox
            width = x2 - x1
            height = y2 - y1
            
            # Create rectangle patch
            rect = patches.Rectangle(
                (x1, y1),
                width,
                height,
                linewidth=2,
                edgecolor='red',
                facecolor='none'
            )
            ax.add_patch(rect)
            
            # Add label with confidence
            label = f"Tomato {i+1}: {confidence:.2%}"
            ax.text(
                x1,
                y1-10,
                label,
                fontsize=10,
                color='red',
                bbox=dict(boxstyle="round,pad=0.3", facecolor='white', alpha=0.8)
            )
    
    plt.pause(0.001)  # Small pause to update display
    plt.draw()

# Connect to device and start pipeline
print("Starting pipeline...")
with pipeline:
    pipeline.start()

    device = pipeline.getDefaultDevice()
    calib = device.readCalibration()

    print("Starting detection loop. Close the matplotlib window to exit.")
    
    try:
        while True:
            messageGroup = queue.get()
            assert isinstance(messageGroup, dai.MessageGroup)

            frameRgb = messageGroup["rgb"]
            frameDepth = messageGroup["depth_aligned"]

            frame = frameRgb.getCvFrame()
            
            # Convert BGR to RGB for inference and display
            frame_rgb = frame[:, :, ::-1]  # Convert BGR to RGB
            
            # Convert to PIL Image for inference
            image = Image.fromarray(frame_rgb)
            
            # Crop to square retaining original height, then downscale to 512x512
            width, height = image.size
            if width > height:
                left = (width - height) // 2
                image = image.crop((left, 0, left + height, height))
            image = image.resize((512, 512))

            # Run inference
            print("Running inference...")
            results = model.infer(image)[0]
            detections = sv.Detections.from_inference(results)
            
            # Scale detections back to original frame size
            if len(detections) > 0:
                # Scale back from 512x512 to original crop size, then to full frame
                scale_factor = height / 512  # Scale from 512 back to crop size
                detections.xyxy *= scale_factor
                
                # Adjust for crop offset if image was cropped
                if width > height:
                    left_offset = (width - height) // 2
                    detections.xyxy[:, [0, 2]] += left_offset  # Add offset to x coordinates
            
            # Print detection info
            print(f"🍅 Found {len(detections)} tomato(s):")
            for i, (bbox, confidence) in enumerate(zip(detections.xyxy, detections.confidence)):
                x1, y1, x2, y2 = bbox
                center_x = (x1 + x2) / 2
                center_y = (y1 + y2) / 2
                print(f"  Tomato {i+1}: Center({center_x:.1f}, {center_y:.1f}) | Confidence: {confidence:.2%}")
            
            # Display frame with detections using matplotlib
            display_frame_with_boxes(frame_rgb, detections)
            
            # Check if window is still open
            if not plt.fignum_exists(fig.number):
                print("Window closed, exiting...")
                break
                
    except KeyboardInterrupt:
        print("\nStopping detection...")
    finally:
        plt.close('all')
        print("Cleanup complete.")