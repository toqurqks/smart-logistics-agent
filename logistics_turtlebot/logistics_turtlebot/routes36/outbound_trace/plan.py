"""Compute only. This module has no robot motion client."""
import rclpy,time,json,hashlib
from rclpy.action import ActionClient
from nav2_msgs.action import ComputePathThroughPoses as Plan
from geometry_msgs.msg import PoseStamped
from points import *

def pose(p):
    q=PoseStamped()
    q.header.frame_id='map'
    q.pose.position.x,q.pose.position.y=p[:2]
    q.pose.orientation.z=math.sin(p[2]/2)
    q.pose.orientation.w=math.cos(p[2]/2)
    return q

def digest():
    h=hashlib.sha256()
    for file in ['soarm_map.yaml','soarm_map.pgm','soarm_outbound.yaml','outbound_trace/history.csv']:
        h.update((BASE/file).read_bytes())
    return h.hexdigest()

def wait(n,f):
    rclpy.spin_until_future_complete(n,f,timeout_sec=10)
    if not f.done():raise TimeoutError('Nav2 timeout')
    return f.result()

def compute():
    rclpy.init()
    n=rclpy.create_node('outbound_plan_only')
    c=ActionClient(n,Plan,'/compute_path_through_poses')
    if not c.wait_for_server(timeout_sec=10): raise RuntimeError('planner offline')
    time.sleep(3)
    paths=[]
    for start,stops in zip(route(),legs()):
        g=Plan.Goal()
        g.use_start=True;g.start=pose(start);g.planner_id='GridBased'
        g.goals=[pose(p) for p in stops]
        h=wait(n,c.send_goal_async(g))
        if not h.accepted:raise RuntimeError('plan rejected')
        r=wait(n,h.get_result_async())
        if r.status!=4:raise RuntimeError(f'plan failed: {r.status}')
        ps=r.result.path
        if not ps.poses or ps.header.frame_id!='map':raise RuntimeError('no map path')
        line=[]
        for item in ps.poses:
            p=item.pose.position;q=item.pose.orientation
            line.append([p.x,p.y,2*math.atan2(q.z,q.w)])
        errors=[min(math.dist(p[:2],s[:2]) for p in line) for s in stops]
        print(len(line),'points, errors (m)',errors,'max gap',max(math.dist(a[:2],b[:2]) for a,b in zip(line,line[1:])))
        if max(errors)>.05:raise RuntimeError('anchor missed')
        paths.append(line)
    result=dict(map_hash=digest(),source='Nav2 planned candidate, not measured',timestamp=time.time(),legs=paths)
    (ROOT/'candidate.json').write_text(json.dumps(result))
    n.destroy_node();rclpy.shutdown()
if __name__=='__main__':compute()
