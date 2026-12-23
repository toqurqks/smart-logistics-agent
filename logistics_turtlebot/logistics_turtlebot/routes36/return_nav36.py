"""Nav2 return only. No velocity publisher, clearing, recovery or automatic retry."""
import argparse
import math
import os
import time
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import BackUp, ComputePathToPose, FollowPath, Spin
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener, TransformException
from return_dock import angle, stage, goal, route, cfg, locate, decision, report, reference, offset

def vector(p):
    return np.array([p['x'],p['y'],p['yaw_rad']])

def pose(p):
    q=PoseStamped()
    q.header.frame_id='map'
    q.pose.position.x=float(p[0])
    q.pose.position.y=float(p[1])
    q.pose.orientation.z=math.sin(p[2]/2)
    q.pose.orientation.w=math.cos(p[2]/2)
    return q

def age(msg):
    return time.time()-msg.header.stamp.sec-msg.header.stamp.nanosec*1e-9

class Return:
    def __init__(self,execute):
        self.node=rclpy.create_node('soarm_return_only')
        self.execute=execute
        self.tf=Buffer()
        self.listener=TransformListener(self.tf,self.node)
        self.scan=self.odom=None
        self.node.create_subscription(LaserScan,'/scan',lambda m:setattr(self,'scan',m),qos_profile_sensor_data)
        self.node.create_subscription(Odometry,'/odom',lambda m:setattr(self,'odom',m),qos_profile_sensor_data)
        self.clients={}
        if execute:
            for action,name in [(BackUp,'backup'),(Spin,'spin'),(ComputePathToPose,'compute_path_to_pose'),(FollowPath,'follow_path')]:
                self.clients[action]=ActionClient(self.node,action,'/'+name)

    def stationary(self):
        until=time.monotonic()+12
        start=time.time()
        while time.monotonic()<until:
            rclpy.spin_once(self.node,timeout_sec=.12)
            if not self.scan or not self.odom: continue
            if not (-.2<age(self.scan)<.5 and -.2<age(self.odom)<.5): continue
            if time.time()-age(self.scan)<start+.3: continue
            v=self.odom.twist.twist
            if abs(v.linear.x)>.005 or abs(v.angular.z)>.02: continue
            try:
                t=self.tf.lookup_transform('map','base_footprint',rclpy.time.Time())
            except TransformException:
                continue
            if abs(age(t))>1.5: continue
            p=t.transform.translation
            q=t.transform.rotation
            return np.array([p.x,p.y,angle(2*math.atan2(q.z,q.w))])
        raise RuntimeError('정지 상태의 최신 TF, 오도메트리, 라이다 확인 실패')

    def measure(self):
        poses=[]
        for _ in range(3):
            hint=self.stationary()
            s=self.scan
            data=dict(header=dict(frame_id=s.header.frame_id),ranges=s.ranges,angle_min=s.angle_min,
                      angle_increment=s.angle_increment,range_min=s.range_min,range_max=s.range_max)
            p,_=locate(data,hint)
            poses.append(p)
        p=np.median(poses,axis=0)
        if any(math.dist(q[:2],p[:2])>.015 or abs(angle(q[2]-p[2]))>.025 for q in poses):
            raise RuntimeError('정지 스캔 간 위치 차이 과다')
        report(p)
        return p

    def action(self,kind,g,timeout):
        if not self.execute: raise RuntimeError('점검 전용')
        client=self.clients[kind]
        if not client.wait_for_server(timeout_sec=5):
            raise RuntimeError(kind.__name__+' 서버 응답 없음')
        f=client.send_goal_async(g)
        rclpy.spin_until_future_complete(self.node,f,timeout_sec=6)
        h=f.result()
        if h is None or not h.accepted:
            raise RuntimeError('명령 수락 미확인. Nav2 상태 확인 필요')
        result=h.get_result_async()
        try:
            rclpy.spin_until_future_complete(self.node,result,timeout_sec=timeout)
            if not result.done() or result.result().status!=4:
                raise RuntimeError(kind.__name__+' 미완료')
            return result.result().result
        finally:
            if not result.done():
                rclpy.spin_until_future_complete(self.node,h.cancel_goal_async(),timeout_sec=5)

    def spin(self,delta):
        if abs(delta)<.012: return
        g=Spin.Goal()
        g.target_yaw=float(angle(delta))
        g.time_allowance.sec=35
        self.action(Spin,g,38)

    def reverse(self,distance):
        g=BackUp.Goal()
        g.target.x=-float(distance)
        g.speed=float(cfg['speed_m_s'])
        g.time_allowance.sec=math.ceil(distance/.016)+4
        self.action(BackUp,g,g.time_allowance.sec+3)

    def go(self,p):
        g=ComputePathToPose.Goal()
        g.goal=pose(p)
        g.planner_id='GridBased'
        path=self.action(ComputePathToPose,g,10).path
        if not path.poses: raise RuntimeError('경로 없음')
        cmd=FollowPath.Goal()
        cmd.path=path
        cmd.controller_id='FollowPath'
        cmd.goal_checker_id='general_goal_checker'
        self.action(FollowPath,cmd,85)
        if math.dist(self.stationary()[:2],p[:2])>.10:
            raise RuntimeError('경유점 도달 미확인')

    def dock(self):
        previous=None
        for _ in range(16):
            p=self.measure()
            mode,value=decision(p)
            if mode=='AT_A': return
            if mode=='ALIGN':
                self.spin(value)
            elif mode=='BACKUP':
                remaining=offset(p)[0]
                if previous is not None and previous-remaining<.004:
                    raise RuntimeError('후진 진행 부족')
                previous=remaining
                self.reverse(value)
            else:
                raise RuntimeError('진입 오차 초과. 정렬점에서 재정렬 필요')
        raise RuntimeError('도킹 미완료')

    def run(self,phase):
        reference()
        if not self.execute:
            self.measure()
            return
        p=self.stationary()
        b=vector(route['start'])
        wp2,wp1,_=map(vector,route['waypoints'])
        origin={'B':b,'wp_1':wp1,'stage':stage}[phase]
        if math.dist(p[:2],origin[:2])>.10 or abs(angle(p[2]-origin[2]))>.28:
            raise RuntimeError('선택한 시작 지점과 현재 위치 불일치')
        if phase=='B':
            self.reverse(.39)
            self.spin(angle(wp2[2]-self.stationary()[2]))
            self.go(wp2)
            self.reverse(.24)
            p=self.stationary()
            self.spin(angle(math.atan2(wp1[1]-p[1],wp1[0]-p[0])-p[2]))
            self.go(wp1)
        if phase!='stage':
            p=self.stationary()
            self.spin(angle(math.atan2(stage[1]-p[1],stage[0]-p[0])-p[2]))
            self.go(stage)
        self.dock()
        print('A 도킹 위치 확인 완료')

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--execute-from',choices=['B','wp_1','stage'])
    args=parser.parse_args()
    if os.environ.get('ROS_DOMAIN_ID')!='36': parser.error('ROS_DOMAIN_ID=36 필요')
    rclpy.init()
    app=Return(bool(args.execute_from))
    try: app.run(args.execute_from)
    finally:
        app.node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
