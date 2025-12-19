import rospy

import cv2

import numpy as np

import math

from math import nan

from sensor_msgs.msg import Image, CameraInfo

from geometry_msgs.msg import PointStamped, Point

from cv_bridge import CvBridge

from clover import long_callback, srv

import tf2_ros

import tf2_geometry_msgs

from std_srvs.srv import Trigger



rospy.init_node('aruco_color_follower', disable_signals=True)



get_telemetry = rospy.ServiceProxy('get_telemetry', srv.GetTelemetry)

navigate = rospy.ServiceProxy('navigate', srv.Navigate)

land = rospy.ServiceProxy('land', Trigger)



bridge = CvBridge()



tf_buffer = tf2_ros.Buffer()

tf_listener = tf2_ros.TransformListener(tf_buffer)



camera_info = rospy.wait_for_message('main_camera/camera_info', CameraInfo)

camera_matrix = np.float64(camera_info.K).reshape(3, 3)

distortion = np.float64(camera_info.D).flatten()



aruco_dict = cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_100)

aruco_params = cv2.aruco.DetectorParameters_create()



color_ranges = {

    'c_red': [(0, 150, 150), (15, 255, 255), (160, 150, 150), (180, 255, 255)],

    'c_green': [(33, 19, 105), (77, 255, 255)],

    'c_blue': [(95, 255, 85), (120, 255, 255)]

}



def img_xy_to_point(xy, dist):

    xy = cv2.undistortPoints(xy, camera_matrix, distortion, P=camera_matrix)[0][0]

    xy -= camera_info.width // 2, camera_info.height // 2

    fx = camera_matrix[0, 0]

    fy = camera_matrix[1, 1]

    return Point(x=xy[0] * dist / fx, y=xy[1] * dist / fy, z=dist)



def get_center_of_mass(mask):

    M = cv2.moments(mask)

    if M['m00'] == 0:

        return None

    return int(M['m10'] / M['m00']), int(M['m01'] / M['m00'])



def navigate_wait(x=0, y=0, z=0, yaw=float('nan'), speed=0.5, frame_id='body', auto_arm=False):

    res = navigate(x=x, y=y, z=z, yaw=yaw, speed=speed, frame_id=frame_id, auto_arm=auto_arm)

    if not res.success:

        raise Exception(res.message)

    while not rospy.is_shutdown():

        telem = get_telemetry(frame_id='navigate_target')

        if math.sqrt(telem.x ** 2 + telem.y ** 2 + telem.z ** 2) < 0.2:

            return

        rospy.sleep(0.2)



def land_wait():

    land()

    while get_telemetry().armed:

        rospy.sleep(0.2)



@long_callback

def image_callback(msg):

    img = bridge.imgmsg_to_cv2(msg, 'bgr8')

    img_hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)



    corners, ids, _ = cv2.aruco.detectMarkers(img, aruco_dict, parameters=aruco_params)

    if ids is not None:

        cv2.aruco.drawDetectedMarkers(img, corners, ids)

        rvecs, tvecs, _ = cv2.aruco.estimatePoseSingleMarkers(corners, 0.05, camera_matrix, distortion)



        for i in range(len(ids)):

            marker_id = ids[i][0]

            cv2.putText(img, f"ID: {marker_id}", tuple(np.mean(corners[i][0], axis=0).astype(int)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 0), 2)

            cv2.drawFrameAxes(img, camera_matrix, distortion, rvecs[i], tvecs[i], 0.1)



    masks = {}

    for color_name, ranges in color_ranges.items():

        if len(ranges) == 2:

            masks[color_name] = cv2.inRange(img_hsv, np.array(ranges[0]), np.array(ranges[1]))

        elif len(ranges) == 4:

            mask1 = cv2.inRange(img_hsv, np.array(ranges[0]), np.array(ranges[1]))

            mask2 = cv2.inRange(img_hsv, np.array(ranges[2]), np.array(ranges[3]))

            masks[color_name] = cv2.bitwise_or(mask1, mask2)



    for color_name, mask in masks.items():

        contours, _ = cv2.findContours(mask, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)

        for contour in contours:

            if cv2.contourArea(contour) > 500:

                x, y, w, h = cv2.boundingRect(contour)

                cv2.rectangle(img, (x, y), (x + w, y + h), (0, 255, 0), 2)

                cv2.putText(img, color_name, (x, y - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 0), 2)



    cv2.imshow("Detected Objects and ArUco Markers", img)

    cv2.waitKey(1)



def main():

    image_sub = rospy.Subscriber('main_camera/image_raw', Image, image_callback, queue_size=1)



    navigate_wait(z=1, frame_id='body', auto_arm=True)

    rospy.sleep(2)



    markers = [

        {'id': 20, 'x': 0, 'y': 0, 'z': 1, 'speed': 0.5},

        {'id': 27, 'x': 0, 'y': 0, 'z': 1, 'speed': 0.5},

        {'id': 97, 'x': 0, 'y': 0, 'z': 1, 'speed': 0.5},

        {'id': 'map', 'x': 3, 'y': 3, 'z': 1, 'speed': 0.5}

    ]



    for marker in markers:

        frame_id = f"aruco_{marker['id']}" if isinstance(marker['id'], int) else 'aruco_map'

        navigate_wait(x=marker['x'], y=marker['y'], z=marker['z'], speed=marker['speed'], frame_id=frame_id)

        rospy.sleep(2)



    land_wait()



if __name__ == '__main__':

    try:

        main()

    except rospy.ROSInterruptException:

        pass