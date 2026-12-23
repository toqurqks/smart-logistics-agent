"""Verify A with stationary scans. --apply updates localization only."""
import argparse
import math
import os
import time
import numpy as np
import yaml
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from return_nav36 import Return, vector, locate, angle, pose

def near(p, q, xy, yaw):
    return math.dist(p[:2], q[:2]) <= xy and abs(angle(p[2]-q[2])) <= yaw

def measure_a(app):
    with open('soarm_outbound.yaml') as f:
        a = vector(yaml.safe_load(f)['start'])
    samples = []
    for _ in range(3):
        current = app.stationary()
        s = app.scan
        scan = dict(header=dict(frame_id=s.header.frame_id), ranges=s.ranges,
                    angle_min=s.angle_min, angle_increment=s.angle_increment,
                    range_min=s.range_min, range_max=s.range_max)
        p, quality = locate(scan, a)
        if quality < .9 or not near(p, a, .04, .1):
            raise RuntimeError('A 위치 및 방향 재확인 필요')
        samples.append(p)
    estimated = np.median(samples, axis=0)
    if not all(near(p, estimated, .015, .025) for p in samples):
        raise RuntimeError('스캔 불안정')
    print('지도', current, '라이다', estimated, flush=True)
    return current, estimated

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--apply', action='store_true')
    args = parser.parse_args()
    if os.getenv('ROS_DOMAIN_ID') != '36':
        parser.error('domain 36 required')
    rclpy.init()
    app = Return(False)
    n = app.node
    try:
        pub = n.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
        cur, p = measure_a(app)
        if args.apply and not near(cur, p, .02, .04):
            if pub.get_subscription_count() != 1:
                raise RuntimeError('AMCL 연결 확인 필요')
            msg = PoseWithCovarianceStamped()
            msg.header.frame_id = 'map'
            msg.header.stamp = n.get_clock().now().to_msg()
            msg.pose.pose = pose(p).pose
            msg.pose.covariance[0] = msg.pose.covariance[7] = .0004
            msg.pose.covariance[35] = .0016
            pub.publish(msg)
            time.sleep(2)
            cur, p = measure_a(app)
        if not near(cur, p, .035, .06):
            raise RuntimeError('지도 위치 불일치')
    finally:
        n.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
