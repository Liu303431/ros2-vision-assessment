#!/usr/bin/env python3
"""Drive on odometry to acquire a view, then close the loop with RGB-D and TF."""
import csv
import time
from pathlib import Path

import cv2
import message_filters
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_path
from cv_bridge import CvBridge
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener, TransformException
from detector import Detector, NAMES, annotate
from servo import locate, command


class Alignment(Node):
    def __init__(self):
        super().__init__('alignment')
        self.park_client = self.create_client(Trigger, '/pickup/park')
        self.grasp_client = self.create_client(Trigger, '/pickup/grasp')
        self.target = NAMES.index(self.declare_parameter('target','tool').value)
        self.grasp = self.declare_parameter('grasp',True).value
        folder = self.declare_parameter('save_dir','vision_run').value
        self.folder = Path(folder)
        (self.folder/'camera').mkdir(exist_ok=True,parents=True)
        self.detector = Detector(get_package_share_path('training_vision')/'model/cargo.npz')
        self.bridge = CvBridge()
        self.tf = Buffer()
        self.listener = TransformListener(self.tf,self)
        self.vel = self.create_publisher(TwistStamped,'/base/cmd_vel',1)
        self.debug = self.create_publisher(Image,'/vision/detections',1)
        self.info = self.pair = self.odom = None
        self.create_subscription(CameraInfo,'/training/camera/camera_info',self.calibrate,qos_profile_sensor_data)
        self.create_subscription(Odometry,'/base/odom',self.feedback_base,qos_profile_sensor_data)
        streams = [message_filters.Subscriber(self,Image,'/training/camera/'+name,
                   qos_profile=qos_profile_sensor_data) for name in ['image','depth_image']]
        self.sync = message_filters.ApproximateTimeSynchronizer(streams,5,.03)
        self.sync.registerCallback(self.receive)

    def calibrate(self, msg):
        self.info = (msg.k[0],msg.k[4],msg.k[2],msg.k[5])

    def feedback_base(self, msg):
        self.odom = msg

    def receive(self, rgb, depth):
        self.pair = (rgb,depth)

    def drive(self, v=0., w=0.):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_footprint'
        msg.twist.linear.x = float(v)
        msg.twist.angular.z = float(w)
        self.vel.publish(msg)

    def align(self, log):
        state = 'enter'
        good = missing = 0
        last = None
        deadline = time.monotonic()+60
        while rclpy.ok() and time.monotonic()<deadline:
            rclpy.spin_once(self,timeout_sec=.08)
            if self.pair is None or self.odom is None or self.info is None:
                continue
            rgb, depth = self.pair
            self.pair = None
            stamp = rclpy.time.Time.from_msg(rgb.header.stamp)
            if (self.get_clock().now()-stamp).nanoseconds>300000000:
                self.drive()
                continue
            try:
                transform = self.tf.lookup_transform('base_footprint','camera_optical_frame',
                                                     rclpy.time.Time()).transform
            except TransformException:
                self.drive()
                continue
            q = transform.rotation
            rot = Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix()
            t = transform.translation
            translation = np.array([t.x,t.y,t.z])
            frame = self.bridge.imgmsg_to_cv2(rgb,'bgr8')
            z = self.bridge.imgmsg_to_cv2(depth,'passthrough')
            if depth.encoding=='16UC1':
                z = z.astype('f')*.001
            predictions = self.detector.predict(frame, .74 if last is not None else .92)
            target = None
            score = 0.
            for idx,confidence,box in predictions:
                if idx!=self.target:
                    continue
                measured = locate(z,box,self.info,rot,translation)
                if measured is None or not .32<measured[0]<1.5:
                    continue
                if last is not None and abs(np.linalg.norm(last)-np.linalg.norm(measured))>.24:
                    continue
                target,score = measured,confidence
                break
            v=w=0.
            if state=='enter':
                if self.odom.pose.pose.position.x < .62:
                    v=.20
                else:
                    state='search'
            if state=='search':
                w=.34 if self.target in (0,1) else -.34
                if target is not None:
                    state='track'
            if state=='track':
                if target is None:
                    good=0
                    missing+=1
                    if missing>6:
                        self.drive()
                        raise RuntimeError('Lost block. Inspect camera frames and depth.')
                else:
                    missing=0
                    last=target
                    v,w,done=command(*target)
                    good=good+1 if done else 0
            self.drive(v,w)
            debug = annotate(frame,[p for p in predictions if p[1]>=.95 or p[0]==self.target])
            self.debug.publish(self.bridge.cv2_to_imgmsg(debug,'bgr8',header=rgb.header))
            ms = stamp.nanoseconds//1000000
            cv2.imwrite(str(self.folder/'camera'/f'{ms}.jpg'),debug)
            x,y = target if target is not None else ('','')
            log.writerow([ms/1000,state,x,y,score,v,w,good])
            if good>=6:
                self.get_logger().info(f'Aligned with {NAMES[self.target]} at {x:.3f}, {y:.3f} m')
                return
        raise TimeoutError('No stable alignment in 60 seconds')

    def execute(self):
        try:
            # 先让机械臂移开，避免手腕遮挡标签。
            self.request_arm(self.park_client, timeout=90.)
            with (self.folder/'servo.csv').open('w', buffering=1) as f:
                log = csv.writer(f)
                log.writerow(['time','state','x','y','confidence','v','w','stable'])
                self.align(log)
        finally:
            self.drive()
        if self.grasp:
            self.request_arm(self.grasp_client, timeout=240.)

    def request_arm(self, client, timeout):
        name = client.srv_name
        if not client.wait_for_service(timeout_sec=10.):
            raise TimeoutError(f'{name} unavailable. Check pickup_cpp with serve:=true')
        future = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done():
            # Trigger 不能取消远端动作，超时后不要自动重发。
            future.cancel()
            raise TimeoutError(f'{name} timed out. Check arm state before retrying')
        reply = future.result()
        if not reply.success:
            raise RuntimeError(f'{name} failed: {reply.message}')
        self.get_logger().info(f'{name}: {reply.message}')


if __name__=='__main__':
    rclpy.init()
    node = Alignment()
    try:
        node.execute()
    finally:
        node.destroy_node()
        rclpy.shutdown()
