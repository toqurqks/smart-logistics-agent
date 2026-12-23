"""Nav2 only, one outbound stage per call. No motion without --execute."""
import argparse, os, math, yaml, rclpy
from rclpy.signals import SignalHandlerOptions
from return_nav36 import Return, vector, pose, angle, ComputePathToPose, FollowPath
from nav2_msgs.action import DriveOnHeading
from nav2_msgs.srv import IsPathValid
from nav_msgs.msg import Path as RosPath
from rclpy.action import ActionClient
from pathlib import Path

def run(app, phase, execute):
    n=app.node
    d=yaml.safe_load(Path(__file__).with_name('soarm_outbound.yaml').read_text())
    a=vector(d['start'])
    goals=list(map(vector,d['waypoints']))
    p=app.stationary()
    print('현재 map',p,flush=True)
    if phase=='start':
        measured=app.measure()
        if math.dist(measured[:2],a[:2])>.04 or abs(angle(measured[2]-a[2]))>.1 or math.dist(p[:2],measured[:2])>.05:
            raise RuntimeError('A 출발 자세가 아닙니다')
        if not execute:return
        app.clients[DriveOnHeading]=ActionClient(n,DriveOnHeading,'/drive_on_heading')
        g=DriveOnHeading.Goal()
        g.target.x=.22
        g.speed=.028
        g.time_allowance.sec=16
        app.action(DriveOnHeading,g,20)
    elif phase=='left':
        measured=app.measure()
        if math.dist(measured[:2],p[:2])>.035 or abs(angle(measured[2]-p[2]))>.06:
            raise RuntimeError('라이다와 지도 자세 불일치. 재위치 확인 필요')
        if math.dist(p[:2],[.81,1.19])>.18:
            raise RuntimeError('1번 앞 회전 구역 위치 확인 필요')
        delta=angle(math.atan2(goals[0][1]-p[1],goals[0][0]-p[0])-p[2])
        if not 0<delta<1.45:raise RuntimeError('좌회전 각도 확인 필요')
        c=n.create_client(IsPathValid,'/is_path_valid')
        if not c.wait_for_service(timeout_sec=5):raise RuntimeError('경로 검사 불가')
        steps=math.ceil(math.degrees(delta))
        for i in range(steps+1):
            path=RosPath()
            path.header.frame_id='map'
            path.poses=[pose([p[0],p[1],p[2]+delta*i/steps])]
            f=c.call_async(IsPathValid.Request(path=path))
            rclpy.spin_until_future_complete(n,f,timeout_sec=2)
            if not f.done() or not f.result().is_valid:
                raise RuntimeError(f'좌회전 {math.degrees(delta*i/steps):.1f}도 지점 검사 실패')
        print('왼쪽 회전 검사 통과',math.degrees(delta),flush=True)
        if not execute:return
        current=app.stationary()
        if math.dist(current[:2],p[:2])>.02 or abs(angle(current[2]-p[2]))>.04:
            raise RuntimeError('회전 전 위치 변경')
        app.spin(delta)
        q=app.stationary()
        print('회전 후 위치',q)
        if abs(angle(q[2]-p[2]-delta))>.15:raise RuntimeError('회전 오차 초과')
        return
    else:
        i=['1','2','B'].index(phase)
        origin=goals[i-1] if i else [a[0]+.22*math.cos(a[2]),a[1]+.22*math.sin(a[2]),a[2]]
        if i==0 and math.dist(p[:2],[.81,1.19])<=.18:
            target_yaw=math.atan2(goals[0][1]-p[1],goals[0][0]-p[0])
            if abs(angle(target_yaw-p[2]))>.18:raise RuntimeError('1번 방향 정렬 필요')
        elif math.dist(p[:2],origin[:2])>.105:
            raise RuntimeError('구간 시작 위치 불일치')
        goal=goals[i]
        g=ComputePathToPose.Goal()
        g.goal=pose(goal);g.planner_id='GridBased'
        path=app.action(ComputePathToPose,g,10).path
        if not path.poses or path.header.frame_id!='map':raise RuntimeError('경로 없음')
        c=n.create_client(IsPathValid,'/is_path_valid')
        if not c.wait_for_service(timeout_sec=5):raise RuntimeError('경로 검사 불가')
        f=c.call_async(IsPathValid.Request(path=path))
        rclpy.spin_until_future_complete(n,f,timeout_sec=5)
        if not f.done():raise RuntimeError('경로 검사 응답 시간 초과')
        if not f.result().is_valid:raise RuntimeError('경로 유효성 실패')
        print('Nav2 valid',len(path.poses),'목표',goal,flush=True)
        if not execute:return
        cmd=FollowPath.Goal()
        cmd.path=path;cmd.controller_id='FollowPath';cmd.goal_checker_id='general_goal_checker'
        app.action(FollowPath,cmd,100)
    q=app.stationary()
    print('정지 위치',q,flush=True)
    if phase=='start':
        if abs(math.dist(p[:2],q[:2])-.22)>.05:raise RuntimeError('출발 거리 확인 필요')
    elif math.dist(q[:2],goal[:2])>.08 or abs(angle(q[2]-goal[2]))>.2:
        raise RuntimeError('목표 도달 미확인')
    print(phase,'완료',flush=True)

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('phase',choices=['start','left','1','2','B'])
    parser.add_argument('--execute',action='store_true')
    args=parser.parse_args()
    if os.environ.get('ROS_DOMAIN_ID')!='36':parser.error('ROS_DOMAIN_ID=36 필요')
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    app=Return(True)
    try:run(app,args.phase,args.execute)
    finally:
        app.node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
