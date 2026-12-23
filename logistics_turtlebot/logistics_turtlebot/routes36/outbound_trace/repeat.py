"""Check a saved route without motion by default. --execute explicitly runs Nav2."""
import sys,os,argparse
from plan import *
from nav2_msgs.srv import IsPathValid
from nav_msgs.msg import Path as RosPath
from nav2_msgs.action import FollowPath
sys.path.insert(0,str(BASE))
from return_nav36 import Return
from align_A36 import measure_a, near
from rclpy.signals import SignalHandlerOptions
import subprocess

def check_start(app):
    cur, measured = measure_a(app)
    if not near(cur, measured, .035, .06) or not near(cur, route()[0], .04, .1):
        raise RuntimeError('A 출발 자세 불일치')

def record():
    # Keep a separate CSV even when the two-hour background logger expires.
    folder = ROOT/'runs'
    folder.mkdir(exist_ok=True)
    path = folder/f'run_{time.time_ns()}.csv'
    proc = subprocess.Popen([sys.executable, str(ROOT/'capture.py'), str(path)],
                            start_new_session=True)
    print('이번 주행 기록',path,flush=True)
    return proc, path


def frozen():
    data=json.loads((ROOT/'candidate.json').read_text())
    if data['map_hash']!=digest():raise ValueError('지도 또는 경유점 변경')
    paths=data['legs']
    if len(paths)!=3:raise ValueError('구간 수 오류')
    for i,line in enumerate(paths):
        if len(line)<2 or any(len(p)!=3 or not all(map(math.isfinite,p)) for p in line):
            raise ValueError('좌표 오류')
        if math.dist(line[0][:2],route()[i][:2])>.05 or math.dist(line[-1][:2],route()[i+1][:2])>.02:
            raise ValueError('시작 또는 종료 지점 불일치')
        if max(math.dist(a[:2],b[:2]) for a,b in zip(line,line[1:]))>.06:
            raise ValueError('경로 끊김')
    return paths

def run(execute=False):
    paths=frozen()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    app=Return(execute)
    recorder=None
    n=app.node
    try:
        check=n.create_client(IsPathValid,'/is_path_valid')
        if not check.wait_for_service(timeout_sec=6):raise RuntimeError('경로 검사 서버 연결 실패')
        check_start(app)
        def valid_here():
            p = RosPath()
            p.header.frame_id = 'map'
            p.poses = [pose(app.stationary().tolist())]
            return wait(n, check.call_async(IsPathValid.Request(path=p))).is_valid
        here = valid_here()
        print('현재 차체 위치', '통과' if here else '실패', flush=True)
        def checked(i):
            p=RosPath();p.header.frame_id='map'
            p.poses=[pose(pt) for pt in paths[i]]
            result=wait(n,check.call_async(IsPathValid.Request(path=p)))
            label = ['A→1','1→2','2→B'][i]
            print(label, len(p.poses), '점', '통과' if result.is_valid else '실패', flush=True)
            if not result.is_valid and result.invalid_pose_indices:
                print('Nav2 실패 인덱스', list(result.invalid_pose_indices)[:10])
            return p if result.is_valid else None
        if not all([checked(i) is not None for i in range(3)]) or not here:
            if not execute and not here:
                from compare_maps36 import obstacles, hits, Image, np, dock
                grid = np.array(Image.open(BASE / dock.read('soarm_map.yaml')['image']))
                cells = obstacles(grid)
                cur = app.stationary()
                count = hits(cur, cells)
                print(f'정적 지도 참고 검사 — 차체 영역과 겹치는 장애물 {count}칸')
                blocked = [j+1 for j,q in enumerate(paths[0]) if hits(q,cells)]
                if blocked:
                    print('A→1 정적 지도 겹침 지점 (1부터 시작)', blocked)
                print('현장에서 장착물과 주변 구조물 간격을 확인하세요.')
            raise RuntimeError('현재 비용지도에서 후보 경로 사용 불가')
        if not execute:return
        recorder, log = record()
        deadline = time.monotonic()+10
        while time.monotonic()<deadline:
            if log.exists() and len(log.read_text().splitlines())>=4:break
            time.sleep(.2)
        else:raise RuntimeError('경로 기록 시작 실패')
        check_start(app)
        for i in range(3):
            if recorder.poll() is not None:raise RuntimeError('기록기 중단')
            cur=app.stationary()
            if math.dist(cur[:2],route()[i][:2])>.065 or abs(math.remainder(cur[2]-route()[i][2],math.tau))>.18:
                raise RuntimeError('구간 출발 자세 불일치')
            p=checked(i)
            if p is None or not valid_here():raise RuntimeError('경로 변경 감지')
            g=FollowPath.Goal()
            g.path=p;g.controller_id='FollowPath';g.goal_checker_id='general_goal_checker'
            app.action(FollowPath,g,95)
            end=app.stationary()
            if math.dist(end[:2],route()[i+1][:2])>.065:raise RuntimeError('도착 오차 초과')
            if not near(end,route()[i+1],.065,.18):raise RuntimeError('도착 방향 확인 필요')
            print('도착',i+1,end,flush=True)
    finally:
        if recorder is not None:
            recorder.terminate()
            recorder.wait(timeout=5)
        n.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--execute',action='store_true')
    args=parser.parse_args()
    if os.environ.get('ROS_DOMAIN_ID')!='36':parser.error('ROS_DOMAIN_ID=36 required')
    try:
        run(args.execute)
    except (RuntimeError, ValueError, TimeoutError) as exc:
        sys.exit(f'중단 — {exc}')
    except KeyboardInterrupt:
        sys.exit('사용자 중단. 현장에서 정지 확인 필요')
