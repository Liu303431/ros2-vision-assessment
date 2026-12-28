"""Exercise the installed teleop executable through a pseudo-terminal, audit ROS feedback."""
import csv
import os
import pty
import subprocess
import time
from pathlib import Path
import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from rclpy.qos import qos_profile_sensor_data


def test():
    rclpy.init()
    node = rclpy.create_node('keyboard_check')
    path = Path(os.environ['SIM_OUTPUT'])
    values = {}
    rows = []
    for topic,kind in [('cmd_vel',TwistStamped), ('odom',Odometry), ('joints',JointState)]:
        name = '/base/'+topic if topic!='joints' else '/joint_states'
        node.create_subscription(kind,name,lambda msg,k=topic:values.update({k:msg}),qos_profile_sensor_data)
    master,slave = pty.openpty()
    with (path/'official.log').open('w') as log:
        proc = subprocess.Popen(['/opt/ros/jazzy/lib/teleop_twist_keyboard/teleop_twist_keyboard',
            '--ros-args','-p','stamped:=true','-p','use_sim_time:=true',
            '-p','speed:=0.22','-p','turn:=1.2','-r','cmd_vel:=/base/cmd_vel'],
            stdin=slave,stdout=log,stderr=log)
        try:
            for key,seconds in [('',1.3),('i',1.25),('k',.45),(',',.85),('k',.45),('j',1.15),
                                ('k',.45),('l',1.15),('k',.45),('i',.9),('silence',1.35)]:
                start = time.monotonic()
                next_key = start
                while time.monotonic()-start < seconds:
                    if len(key)==1 and time.monotonic()>=next_key:
                        os.write(master,key.encode())
                        next_key += .14
                    rclpy.spin_once(node,timeout_sec=.02)
                    if len(values)<3:
                        continue
                    odom = values['odom']
                    joints = values['joints']
                    twist = odom.twist.twist
                    stamp = odom.header.stamp
                    t = stamp.sec+stamp.nanosec*1e-9
                    if rows and rows[-1][0]==t:
                        continue
                    wheels = [joints.velocity[joints.name.index(k+'_wheel_joint')]
                              for k in ['front_left','rear_left','front_right','rear_right']]
                    rows.append((t,key,values['cmd_vel'].twist.linear.x,values['cmd_vel'].twist.angular.z,
                                 twist.linear.x,twist.angular.z,*wheels))
        finally:
            os.write(master,b'\x03')
            proc.wait(timeout=5)
            os.close(master)
            os.close(slave)
    with (path/'drive.csv').open('w') as f:
        writer=csv.writer(f)
        writer.writerow(['time','key','v_cmd','w_cmd','v_odom','w_odom','fl','rl','fr','rr'])
        writer.writerows(rows)
    for key,col,sign in [('i',4,1),(',',4,-1),('j',5,1),('l',5,-1)]:
        peak=max(sign*r[col] for r in rows if r[1]==key)
        print(key,peak)
        assert peak > .1
    for key in ('k','silence'):
        section=[r for r in rows if r[1]==key]
        stop=section[-1]
        print(key,stop)
        assert max(abs(v) for v in stop[4:])<.03
    assert stop[2]>.1
    node.destroy_node()
    rclpy.shutdown()


if __name__=='__main__':
    test()
