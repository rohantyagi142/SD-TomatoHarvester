import cv2

cap = cv2.VideoCapture(0, cv2.CAP_AVFOUNDATION)

print("Opened:", cap.isOpened())

# Force safe resolution
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

while True:

    ret, frame = cap.read()

    print("Frame:", ret, "Shape:", None if frame is None else frame.shape)

    if not ret or frame is None:
        print("Failed frame")
        break

    cv2.imshow("Test", frame)

    if cv2.waitKey(1) == 27:
        break

cap.release()
cv2.destroyAllWindows()

