#!/usr/bin/env python3

from clover import srv
from std_srvs.srv import Trigger
from aruco_pose.msg import MarkerArray
from clover.srv import SetLEDEffect
import rospy
import math
import time
import os

rospy.init_node('scout_mission')

get_telemetry = rospy.ServiceProxy('get_telemetry', srv.GetTelemetry)
navigate = rospy.ServiceProxy('navigate', srv.Navigate)
land = rospy.ServiceProxy('land', Trigger)
set_led_effect = rospy.ServiceProxy('led/set_effect', SetLEDEffect)

MAP_FILE = '/home/clover/map.txt'
if os.path.exists(MAP_FILE):
    os.remove(MAP_FILE)

processed_beacons = []
pause_navigation = False

def navigate_wait(x=0, y=0, z=0, speed=0.5, frame_id='body', auto_arm=False):
    while pause_navigation:
        rospy.sleep(0.1)
    
    res = navigate(x=x, y=y, z=z, yaw=float('nan'), speed=speed, frame_id=frame_id, auto_arm=auto_arm)

    start_time = time.time()
    while time.time() - start_time < 30:
        if pause_navigation:
            while pause_navigation:
                rospy.sleep(0.1)
            navigate(x=x, y=y, z=z, yaw=float('nan'), speed=speed, frame_id=frame_id)
            start_time = time.time()
        
        telem = get_telemetry(frame_id='navigate_target')
        distance = math.sqrt(telem.x**2 + telem.y**2 + telem.z ** 2)
        
        if distance < 0.3:
            return
        rospy.sleep(0.2)

def land_wait():
    land()
    while get_telemetry().armed:
        rospy.sleep(0.2)

def led_rainbow():
    try:
        for i in range(20):
            r = int(255 * (i / 20))
            b = int(255 * (1 - i / 20))
            try:
                set_led_effect(r=r, g=0, b=b)
            except:
                pass
            time.sleep(0.15)
        set_led_effect(r=0, g=0, b=0)
    except:
        pass

def markers_callback(msg):
    global processed_beacons, pause_navigation
    
    for marker in msg.markers:
        marker_id = marker.id
        
        if marker_id in [100, 101, 102] and marker_id not in processed_beacons:
            pos = marker.pose.position
            print(f"ID: {marker_id}, X: {pos.x:.2f}, Y: {pos.y:.2f}, Z: {pos.z:.2f}")
            
            pause_navigation = True
            time.sleep(0.5)
            
            telem = get_telemetry(frame_id='aruco_map')
            navigate(x=telem.x, y=telem.y, z=telem.z, frame_id='aruco_map', speed=0)
            time.sleep(2)
            
            led_rainbow()
            
            with open(MAP_FILE, 'a') as f:
                f.write(f"ID: {marker_id}, X: {pos.x:.2f}, Y: {pos.y:.2f}, Z: {pos.z:.2f}\n")
            
            processed_beacons.append(marker_id)
            
            pause_navigation = False
            time.sleep(1)

rospy.Subscriber('/aruco_detect/markers', MarkerArray, markers_callback)

time.sleep(3)

try:
    navigate_wait(z=1.5, frame_id='body', auto_arm=True, speed=0.5)
    time.sleep(2)
    
    navigate_wait(x=0, y=0, z=1.5, frame_id='aruco_0', speed=0.5)
    time.sleep(2)
    
    navigate_wait(x=0, y=0, z=1.5, frame_id='aruco_2', speed=0.5)
    time.sleep(2)
    
    navigate_wait(x=0, y=0, z=3.5, frame_id='aruco_2', speed=0.3)
    time.sleep(2)
    
    navigate_wait(x=0, y=0, z=3.5, frame_id='aruco_3', speed=0.5)
    time.sleep(2)
    
    navigate_wait(x=0, y=0, z=1.5, frame_id='aruco_3', speed=0.3)
    time.sleep(2)
    
    navigate_wait(x=0, y=0, z=1.5, frame_id='aruco_9', speed=0.5)
    time.sleep(2)
    
    navigate_wait(x=0, y=0, z=1.5, frame_id='aruco_99', speed=0.5)
    time.sleep(2)
    
    navigate_wait(x=0, y=0, z=1.5, frame_id='aruco_90', speed=0.5)
    time.sleep(2)
    
    navigate_wait(x=0, y=0, z=0.5, frame_id='aruco_90', speed=0.2)
    navigate_wait(x=0, y=0, z=0.3, frame_id='aruco_90', speed=0.1)
    
    land_wait()
    
except:
    pause_navigation = False
    land()