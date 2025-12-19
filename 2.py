from clover import srv
from std_srvs.srv import Trigger
from sensor_msgs.msg import Image
from std_msgs.msg import Empty
from cv_bridge import CvBridge
import rospy
import math
import time
import cv2
import cv2.aruco as aruco
import numpy as np
import threading
import os

rospy.init_node('unified_detector', log_level=rospy.ERROR)

get_telemetry = rospy.ServiceProxy('get_telemetry', srv.GetTelemetry)
navigate = rospy.ServiceProxy('navigate', srv.Navigate)
land = rospy.ServiceProxy('land', Trigger)

image_pub = rospy.Publisher('/detection_image', Image, queue_size=1)

bridge = CvBridge()
mission_running = False
mission_thread = None

aruco_dict = aruco.getPredefinedDictionary(aruco.DICT_4X4_1000)
try:
    aruco_detector = cv2.aruco.ArucoDetector(aruco_dict)
    use_new_api = True
except:
    aruco_params = aruco.DetectorParameters_create()
    use_new_api = False

def navigate_wait(x=0, y=0, z=0, speed=0.5, frame_id='body', auto_arm=False):
    try:
        navigate(x=x, y=y, z=z, yaw=float('nan'), speed=speed, frame_id=frame_id, auto_arm=auto_arm)
    except:
        return False
    
    timeout = 30
    start_time = time.time()
    
    while time.time() - start_time < timeout and not rospy.is_shutdown():
        try:
            telem = get_telemetry(frame_id='navigate_target')
            distance = math.sqrt(telem.x ** 2 + telem.y ** 2 + telem.z ** 2)
            
            if distance < 0.3:
                return True
            
            time.sleep(0.5)
        except:
            time.sleep(0.5)
    
    return True

def land_wait():
    try:
        land()
        timeout = 20
        start_time = time.time()
        while get_telemetry().armed and not rospy.is_shutdown():
            if time.time() - start_time > timeout:
                break
            time.sleep(0.2)
        return True
    except:
        return False

def set_led_color(r=0, g=0, b=0):
    try:
        os.system(f"rosservice call /led/set_effect \"{{effect: 'fill', r: {r}, g: {g}, b: {b}}}\" > /dev/null 2>&1")
        return True
    except:
        return False

def process_image(image_msg):
    if not mission_running:
        return
    
    try:
        cv_image = bridge.imgmsg_to_cv2(image_msg, "bgr8")
        processed_image = cv_image.copy()
        
        height, width = processed_image.shape[:2]
        
        gray = cv2.cvtColor(cv_image, cv2.COLOR_BGR2GRAY)
        
        if use_new_api:
            corners, ids, rejected = aruco_detector.detectMarkers(gray)
        else:
            corners, ids, rejected = cv2.aruco.detectMarkers(gray, aruco_dict, parameters=aruco_params)
        
        if ids is not None:
            if use_new_api:
                cv2.aruco.drawDetectedMarkers(processed_image, corners, ids)
            else:
                cv2.aruco.drawDetectedMarkers(processed_image, corners, ids)
        
        try:
            ros_image = bridge.cv2_to_imgmsg(processed_image, "bgr8")
            ros_image.header.stamp = rospy.Time.now()
            ros_image.header.frame_id = "camera"
            image_pub.publish(ros_image)
        except:
            pass
            
    except:
        pass

def flight_mission():
    global mission_running
    
    mission_running = True
    
    try:
        navigate_wait(z=1.5, frame_id='body', auto_arm=True, speed=0.5)
        time.sleep(3)
        set_led_color(g=255)
        time.sleep(3)
        set_led_color()
        
        navigate_wait(x=0, y=0, z=1.5, frame_id='aruco_2', speed=0.5)
        time.sleep(3)
        
        navigate_wait(x=0, y=0, z=1.5, frame_id='aruco_12', speed=0.5)
        time.sleep(3)
        
        navigate_wait(x=0, y=0, z=1.5, frame_id='aruco_13', speed=0.5)
        time.sleep(3)
        
        navigate_wait(x=0, y=0, z=1.5, frame_id='aruco_3', speed=0.5)
        time.sleep(3)
        
        navigate_wait(x=0, y=0, z=1.5, frame_id='aruco_9', speed=0.5)
        time.sleep(3)
        
        navigate_wait(x=0, y=0, z=1.5, frame_id='aruco_99', speed=0.5)
        time.sleep(3)
        
        navigate_wait(x=0, y=0, z=1.5, frame_id='aruco_90', speed=0.5)
        time.sleep(3)
        
        navigate_wait(x=0, y=0, z=1.5, frame_id='aruco_0', speed=0.5)
        time.sleep(3)
        
        navigate_wait(x=0, y=0, z=1.5, frame_id='aruco_50', speed=0.5)
        time.sleep(3)
        set_led_color(r=255)
        time.sleep(3)
        set_led_color()
        time.sleep(3)
        navigate_wait(x=0, y=0, z=0.3, frame_id='aruco_50', speed=0.2)
        print("Груз доставлен пострадавшему [ID – красный]")
        navigate_wait(x=0, y=0, z=1.5, frame_id='aruco_50', speed=0.2)
        time.sleep(3)
        
        navigate_wait(x=0, y=0, z=1.5, frame_id='aruco_95', speed=0.5)
        time.sleep(3)
        set_led_color(g=255)
        time.sleep(3)
        set_led_color()
        time.sleep(3)
        navigate_wait(x=0, y=0, z=0.3, frame_id='aruco_95', speed=0.2)
        print("Груз доставлен пострадавшему [ID – зеленый]")
        navigate_wait(x=0, y=0, z=1.5, frame_id='aruco_95', speed=0.2)
        time.sleep(3)
        
        navigate_wait(x=0, y=0, z=1.5, frame_id='aruco_21', speed=0.5)
        time.sleep(3)
        set_led_color(b=255)
        time.sleep(3)
        set_led_color()
        time.sleep(3)
        navigate_wait(x=0, y=0, z=0.3, frame_id='aruco_21', speed=0.2)
        print("Груз доставлен пострадавшему [ID – синий]")
        navigate_wait(x=0, y=0, z=1.5, frame_id='aruco_21', speed=0.2)
        time.sleep(3)
        
        navigate_wait(x=0, y=0, z=1.5, frame_id='aruco_0', speed=0.5)
        time.sleep(3)
        
        navigate_wait(x=0, y=0, z=0, frame_id='aruco_0', speed=0.2)
        time.sleep(3)
        
        land_wait()
        
    except:
        pass
    finally:
        mission_running = False

def start_mission_callback(msg):
    global mission_thread
    
    if mission_running:
        return
    
    mission_thread = threading.Thread(target=flight_mission)
    mission_thread.daemon = True
    mission_thread.start()

def main():
    rospy.wait_for_service('get_telemetry', timeout=10)
    rospy.wait_for_service('navigate', timeout=10)
    rospy.wait_for_service('land', timeout=10)
    
    image_topic = '/main_camera/image_raw'
    rospy.Subscriber(image_topic, Image, process_image)
    
    rospy.Subscriber('/start_mission', Empty, start_mission_callback)
    
    time.sleep(2)
    
    def auto_start():
        if not mission_running:
            start_mission_callback(Empty())
    
    rospy.Timer(rospy.Duration(5), lambda event: auto_start(), oneshot=True)
    
    rospy.spin()

if name == 'main':
    try:
        main()
    except KeyboardInterrupt:
        pass
    except:
        pass
