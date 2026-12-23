"""Passive /tf sampling, no motion commands. Log only new transforms."""
from pathlib import Path
import csv, math, time, datetime
from tf2_ros import Buffer, TransformListener, TransformException
from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import qos_profile_sensor_data
from points import ROOT

def capture(path=None):
    rclpy.init()
    n=rclpy.create_node('outbound_position_recorder')
    buf=Buffer()
    listener=TransformListener(buf,n)
    od=[]
    n.create_subscription(Odometry,'/odom',lambda msg:od.__setitem__(slice(None),[msg]),qos_profile_sensor_data)
    dest=ROOT/'tracks'
    dest.mkdir(exist_ok=True)
    if path is None: path=dest/datetime.datetime.now().strftime('track_%Y%m%d_%H%M%S.csv')
    with path.open('x',buffering=1) as stream:
        w=csv.writer(stream)
        w.writerow(['time_ns','x','y','yaw','odom_time_ns','odom_x','odom_y','odom_yaw','segment'])
        prev=None;seg=0
        def stamp(m):
            z=m.header.stamp
            return z.sec*10**9+z.nanosec
        def yaw(q):return 2*math.atan2(q.z,q.w)
        def tick():
            nonlocal prev,seg
            try:t=buf.lookup_transform('map','base_footprint',rclpy.time.Time())
            except TransformException:return
            ts=stamp(t)
            if not od or abs(ts-time.time_ns())>800000000 or abs(ts-stamp(od[0]))>250000000:return
            p=t.transform.translation
            o=od[0].pose.pose
            a=yaw(t.transform.rotation)
            if prev:
                dt=(ts-prev[0])*1e-9
                if dt<.075:return
                if dt>.55 or math.hypot(p.x-prev[1],p.y-prev[2])>.07 or abs(math.remainder(a-prev[3],math.tau))>.3:seg+=1
            prev=(ts,p.x,p.y,a)
            w.writerow([*prev,stamp(od[0]),o.position.x,o.position.y,yaw(o.orientation),seg])
        n.create_timer(.1,tick)
        end=time.monotonic()+7200
        while rclpy.ok() and time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.25)
if __name__=='__main__':
    import sys
    from rclpy.executors import ExternalShutdownException
    try:
        capture(Path(sys.argv[1]) if len(sys.argv)>1 else None)
    except ExternalShutdownException:
        pass
