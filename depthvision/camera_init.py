import depthai as dai

RGB_WIDTH = 1280
RGB_HEIGHT = 960
#TODO: CHANGE STEREO RES VALUES, EVAL PERFORMANCE CHANGES
STEREO_WIDTH = 640
STEREO_HEIGHT = 400

def configure_pipeline(pipeline: dai.Pipeline):
    """
    Camera Initialization (DepthAI v3)


    A combination of a couple examples of the DepthAI v3 API (https://docs.luxonis.com/software-v3/depthai/examples/)

    Here's a page specifically explaining how the camera calculates the stereo depth, and also how Extended Disparity is useful for our application
    https://docs.luxonis.com/hardware/platform/depth/configuring-stereo-depth/
    """
    rgbSocket = dai.CameraBoardSocket.CAM_A
    leftSocket = dai.CameraBoardSocket.CAM_B
    rightSocket = dai.CameraBoardSocket.CAM_C

    camRgb = pipeline.create(dai.node.Camera).build(rgbSocket) #Create an RGB pipeline node using the RGB camera 
    left = pipeline.create(dai.node.Camera).build(leftSocket)
    right = pipeline.create(dai.node.Camera).build(rightSocket)
    stereo = pipeline.create(dai.node.StereoDepth) #Create a stereo pipeline node using the left and right camera 
    stereo.setExtendedDisparity(True) #Set Extended Disparity

    sync = pipeline.create(dai.node.Sync) #Sync the stereo pipeline node to the rgb pipeline node

    rgbOut = camRgb.requestOutput(size=(RGB_WIDTH, RGB_HEIGHT), enableUndistortion=True)
    leftOut = left.requestOutput(size=(STEREO_WIDTH, STEREO_HEIGHT))
    rightOut = right.requestOutput(size=(STEREO_WIDTH, STEREO_HEIGHT))

    rgbOut.link(sync.inputs["rgb"])
    leftOut.link(stereo.left)
    rightOut.link(stereo.right)

    stereo.depth.link(sync.inputs["depth_aligned"])
    rgbOut.link(stereo.inputAlignTo) #Align the stereo node to the rgb node

    queue = sync.out.createOutputQueue()
    return queue
