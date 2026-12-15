#!/usr/bin/env python3
from concurrent.futures import ThreadPoolExecutor
import csv
import math
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from detour import FloorMap, candidates
from relative_depth import RelativeDepth
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from scipy.optimize import least_squares


def path_points(name):
    t = np.linspace(0, 1, 181)
    a = 2*np.pi*t
    paths = {'line': (1.38*t, 0*t), 'circle': (.46*np.sin(a), .46*(1-np.cos(a))),
             's_curve': (1.38*t, .15*np.sin(a)**2*np.sin(a)),
             'eight': (.60*np.sin(a), .27*np.sin(2*a))}
    if name == 'rectangle':
        corners = [[0, 0], [1, 0], [1, .55], [0, .55], [0, 0]]
        return np.vstack([np.linspace(p, q, 45, endpoint=False) for p, q in zip(corners, corners[1:])] + [corners[-1:]])
    return np.column_stack(paths[name])


def camera_pose(gray, K, prior, marker_map):
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    params = cv2.aruco.DetectorParameters_create()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    binary = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY|cv2.THRESH_OTSU)[1]
    # A broad sky region can dominate the global threshold at low exposure.
    low = cv2.threshold(gray, 40, 255, cv2.THRESH_BINARY)[1]
    for image in (binary, low, gray):
        corners, ids, _ = cv2.aruco.detectMarkers(image, dictionary, parameters=params)
        if ids is not None:
            estimate = fit_pose(corners,ids,K,prior,marker_map)
            if estimate is not None:
                return estimate
    return None


def fit_pose(corners, ids, K, prior, marker_map):
    world, pixels = [], []
    for tag, ident in zip(corners, ids.ravel()):
        if ident >= len(marker_map):
            continue
        x,y,z,angle = marker_map[ident]
        co,si = math.cos(angle),math.sin(angle)
        for left, height in ((.15,.15),(-.15,.15),(-.15,-.15),(.15,-.15)):
            world.append((x-.005*co-left*si,y-.005*si+left*co,z+height))
        pixels.extend(tag[0])
    if not world:
        return None
    points, uv = np.array(world), np.array(pixels)
    def residual(p):
        x, y, yaw = p
        dx, dy = points[:,0]-x, points[:,1]-y
        depth = np.maximum(.05, dx*np.cos(yaw)+dy*np.sin(yaw))
        right = dx*np.sin(yaw)-dy*np.cos(yaw)
        proj = np.column_stack((K[0,2]+K[0,0]*right/depth, K[1,2]+K[1,1]*(.111-points[:,2])/depth))
        return np.r_[(proj-uv).ravel(), (p-prior)*[5.,18.,24.]]
    fit = least_squares(residual, prior, max_nfev=14, loss='soft_l1')
    tag_ok = np.max(np.abs(fit.fun[:-3]).reshape(-1,8),axis=1) < 3
    if tag_ok.any() and not tag_ok.all():
        points, uv = points[np.repeat(tag_ok,4)], uv[np.repeat(tag_ok,4)]
        fit = least_squares(residual, fit.x, max_nfev=12)
    if np.max(np.abs(fit.fun[:-3])) < 3:
        return tuple(fit.x)
    return None


class Driver(Node):
    def __init__(self, route, pose, folder, avoid, model, controller):
        super().__init__('jetbot_driver')
        if controller=='timed' and route!='line':
            raise ValueError('Timed profile requires the line route')
        self.path, self.mode, self.folder = path_points(route), pose, Path(folder)
        self.marker_map = json.loads((Path(get_package_share_directory('jetbot_lab'))/'markers.json').read_text())
        self.regulator, self.net = controller, None if model=='none' else RelativeDepth(model)
        self.pool = ThreadPoolExecutor(max_workers=1) if self.net else None
        self.pending = None
        self.floor = FloorMap() if avoid=='on' and route=='line' and pose=='markers' else None
        if self.floor:
            self.path[:,0] *= 1.86/1.38
        self.wait_anchor, self.detouring = None, False
        self.folder.mkdir(parents=True, exist_ok=True)
        self.out = (self.folder/'control.csv').open('x', buffering=1)
        self.log = csv.writer(self.out)
        self.log.writerow('t,state,x,y,yaw,range_m,side_m,v,w,progress,camera_pose,depth_roi_relative,infer_ms'.split(','))
        self.K = self.odom = None
        self.state, self.progress, self.clear, self.seen_exit = 'INIT', 0, 0, False
        self.started = None
        self.prior, self.last_pose = np.zeros(3), None
        self.last_wall, self.last_stamp, self.saved = time.monotonic(), None, -1
        self.bridge, self.pub = CvBridge(), self.create_publisher(Twist, '/jetbot/cmd_vel', 5)
        self.create_subscription(CameraInfo, '/jetbot/camera_info', self.info, qos_profile_sensor_data)
        if pose=='odom':
            self.create_subscription(Odometry, '/jetbot/odom', self.locate, 10)
        self.create_subscription(Image, '/jetbot/rgb', self.frame, qos_profile_sensor_data)

    def info(self, msg):
        self.K = np.array(msg.k).reshape(3, 3)

    def locate(self, msg):
        p = msg.pose.pose
        angle = 2*math.atan2(p.orientation.z, p.orientation.w)
        self.odom = (p.position.x, p.position.y, angle, msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9)

    def stop(self):
        self.pub.publish(Twist())

    def frame(self, msg):
        if self.pending is not None:
            return
        bgr = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        if self.net:
            self.pending = (msg, bgr, self.pool.submit(self.net.infer,bgr))
        else:
            self.drive(msg, bgr, None, None)

    def finish_depth(self):
        if self.pending and self.pending[2].done():
            msg, bgr, job = self.pending
            self.pending = None
            try:
                field, latency = job.result()
            except (cv2.error, ValueError) as err:
                self.get_logger().error(str(err))
                self.state = 'FAULT'
                self.stop()
                return
            self.drive(msg, bgr, field, latency)

    def drive(self, msg, rgb, field, latency):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
        if self.K is None or stamp == 0:
            self.stop()
            return

        hsv = cv2.cvtColor(rgb, cv2.COLOR_BGR2HSV)
        marker = camera_pose(cv2.cvtColor(rgb, cv2.COLOR_BGR2GRAY), self.K, self.prior, self.marker_map)
        if marker:
            self.prior = np.asarray(marker)
        pose = marker if self.mode == 'markers' else (self.odom[:3] if self.odom and abs(stamp-self.odom[3])<.4 else None)
        mask = cv2.inRange(hsv, (0,100,55), (9,255,255)) | cv2.inRange(hsv, (170,100,55), (179,255,255))
        contours = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]
        distance = side = relative = math.nan
        if contours and cv2.contourArea(max(contours,key=cv2.contourArea)) > 15:
            u, v, w, h = cv2.boundingRect(max(contours,key=cv2.contourArea))
            if field is not None:
                roi = field[v+h//4:v+max(h//4+1,3*h//4),u+w//4:u+max(w//4+1,3*w//4)]
                relative = float(np.median(roi))
            distance = self.K[1,1]*.22/h
            side = (u+w/2-self.K[0,2])*distance/self.K[0,0]
        floor = cv2.inRange(hsv, (35,35,30), (95,255,255))
        visible = np.mean(floor[205:245, 165:235]) > 200
        clear_side = np.isfinite(side) and abs(side) > .26
        danger = distance < .50 and abs(side) < .22
        if self.floor and pose:
            self.floor.observe(floor,self.K,pose,stamp)
        if self.started is None and pose:
            self.started = stamp
        previous = self.state
        stale = self.last_stamp is not None and (stamp <= self.last_stamp or stamp-self.last_stamp > .6)
        if pose is not None:
            self.last_pose = stamp
        missing = pose is None and self.last_pose is not None and stamp-self.last_pose>.5
        delayed = self.get_clock().now().nanoseconds*1e-9-stamp>.55
        if delayed or stale or self.state=='FAULT' or missing:
            self.state = 'FAULT'
        elif self.state=='GOAL':
            pass
        elif pose is None:
            self.stop()
        elif self.floor and self.detouring:
            self.state = 'AVOID'
        elif danger:
            self.state, self.clear, self.seen_exit = 'WAIT', 0, False
            if self.floor and pose:
                if self.wait_anchor is None or abs(side-self.wait_anchor[1])>.035:
                    self.wait_anchor = (stamp, side)
                if stamp-self.wait_anchor[0]>1.2:
                    for route in candidates(pose,distance,side,self.path[-1]):
                        if self.floor.free(route[:24],stamp):
                            self.path, self.progress, self.detouring, self.state = route, 0, True, 'AVOID'
                            break
        elif self.state=='WAIT':
            self.seen_exit |= clear_side
            self.clear = self.clear+1 if visible and self.seen_exit and (clear_side or not np.isfinite(side)) else 0
            if self.clear >= 3:
                self.state = 'TRACK'
        elif visible:
            self.state = 'TRACK'
        else:
            self.state = 'UNKNOWN'
        cmd = Twist()
        if self.state in ('TRACK','AVOID') and pose:
            x, y, yaw = pose
            region = self.path[self.progress:self.progress+28]
            self.progress += int(np.argmin(np.hypot(region[:,0]-x, region[:,1]-y)))
            forward = self.path[self.progress:]
            ahead = np.flatnonzero(np.hypot(forward[:,0]-x, forward[:,1]-y) >= .17)
            dx, dy = forward[ahead[0] if len(ahead) else -1] - [x,y]
            remaining = np.linalg.norm(self.path[-1]-[x,y])
            elapsed = stamp-(self.started or stamp)
            length, speed, accel = self.path[-1,0], .10, .12
            duration = length/speed+speed/accel
            time_done = self.regulator!='timed' or elapsed>=duration
            if self.progress >= len(self.path)-10 and remaining < .055 and time_done:
                self.state = 'GOAL'
            else:
                bearing = math.atan2(dy,dx)-yaw
                limit = .09 if self.detouring or relative <= 2.518 else .135
                cmd.linear.x = min(limit, max(.045, remaining)) if math.cos(bearing)>.5 else 0.
                if self.regulator=='timed':
                    ramp = speed/accel
                    if elapsed<ramp:
                        ref, feed = .5*accel*elapsed**2, accel*elapsed
                    elif elapsed<duration-ramp:
                        ref, feed = speed*(elapsed-ramp/2), speed
                    else:
                        left = max(0.,duration-elapsed)
                        ref, feed = length-.5*accel*left**2, accel*left
                    cmd.linear.x = float(np.clip(feed+.8*(ref-x),0,limit))
                angular = 2*max(.085,cmd.linear.x)*math.sin(bearing)/max(.055,math.hypot(dx,dy))
                if self.regulator=='heading':
                    angular = 2*math.atan2(math.sin(bearing), math.cos(bearing))
                cmd.angular.z = float(np.clip(angular, -1.15, 1.15))
        if self.detouring and self.state=='AVOID':
            upcoming = self.path[self.progress:self.progress+15]
            if not self.floor.free(upcoming,stamp):
                self.state, cmd = 'BLOCKED', Twist()
            else:
                cmd.linear.x = min(cmd.linear.x,.09)
        self.pub.publish(cmd)
        self.log.writerow([stamp,self.state,*(pose or (None,)*3),distance,side,cmd.linear.x,cmd.angular.z,self.progress,int(marker is not None),relative,latency])
        if previous!=self.state or int(stamp*3)>self.saved:
            cv2.imwrite(str(self.folder/f'{stamp:08.3f}_{self.state}.jpg'), rgb)
            self.saved = int(stamp*3)
        self.last_wall, self.last_stamp = time.monotonic(), stamp


if __name__=='__main__':
    rclpy.init()
    node = Driver(*sys.argv[1:7])
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.1)
            node.finish_depth()
            if time.monotonic()-node.last_wall>1 and node.last_stamp is not None:
                node.stop()
                if node.state != 'FAULT':
                    node.log.writerow([node.get_clock().now().nanoseconds*1e-9,'FAULT',None,None,None,None,None,0.,0.,node.progress,0,None,None])
                node.state = 'FAULT'
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.stop()
        if node.pool:
            node.pool.shutdown(wait=False, cancel_futures=True)
        node.out.close()
        node.destroy_node()
