"""Return-only alignment from wp_1. Default is a read-only check, never motion."""
import argparse
import math
import time
from pathlib import Path
import numpy as np
import yaml
from scipy.optimize import least_squares
from scipy.ndimage import map_coordinates
from dock36_pose import dist, res, ox, oy, fit

ROOT = Path(__file__).resolve().parent
def read(name):
    return yaml.safe_load((ROOT / name).read_text())

cfg = read('return_dock.yaml')
route = read(cfg['route'])
a = route['waypoints'][-1]
goal = np.array([a[k] for k in ('x','y','yaw_rad')])
if route['frame_id'] != 'map' or a['name'] != 'A' or route['map_file'] != 'soarm_map.yaml':
    raise ValueError('복귀 지도와 A 좌표 확인 필요')
c,s = math.cos(goal[2]),math.sin(goal[2])
axis = np.array([c,s])
stage = goal.copy()
stage[:2] += cfg['stage_distance_m'] * axis
tol = cfg['position_tolerance_m']
yaw_tol = math.radians(cfg['yaw_tolerance_deg'])

def angle(a):
    return math.remainder(a, math.tau)

def offset(p):
    dx,dy,dt = p-goal
    return np.array([dx*c+dy*s, -dx*s+dy*c, angle(dt)])

def locate(scan, hint):
    # Include a local seed at the estimated stage. The original fit was tuned for A.
    r=np.asarray(scan['ranges'])
    t=np.arange(len(r))*scan['angle_increment']+scan['angle_min']
    good=(r>max(.15,scan.get('range_min',0))) & (r<min(3.8,scan.get('range_max',10)))
    if good.sum()<100 or scan.get('header',{}).get('frame_id','').split('/')[-1]!='base_scan':
        raise ValueError('라이다 데이터 부족 또는 좌표계 오류')
    r,t=r[good],t[good]
    def residual(p):
        x,y,yaw=p
        u=x-.064*math.cos(yaw)+r*np.cos(t+yaw)
        v=y-.064*math.sin(yaw)+r*np.sin(t+yaw)
        return map_coordinates(dist,[len(dist)-.5-(v-oy)/res,(u-ox)/res-.5],order=1,cval=12)
    fits=[]
    for dx in (-.09,0,.09):
        for da in (-.055,.055):
            seed=hint+np.array([dx,0.,da])
            fits.append(least_squares(residual,seed,loss='cauchy',f_scale=1.5,max_nfev=50))
    best=min(fits,key=lambda m:m.cost)
    p=best.x
    quality=float(np.mean(best.fun<1.5))
    if quality<.78 or math.dist(p[:2],hint[:2])>.16 or abs(angle(p[2]-hint[2]))>.2:
        raise ValueError('지도와 라이다 위치 불일치')
    return p,quality

def decision(p):
    x,y,t=offset(p)
    if math.hypot(x,y)<=tol and abs(t)<=yaw_tol:
        return 'AT_A',0.
    if x<=0 or x>cfg['stage_distance_m']+.13:
        return 'REPOSITION',0.
    # A positive lateral offset needs a positive heading while reversing.
    correction=angle(math.atan2(y,x)-t)
    if x>=.52 and abs(correction)>.012:
        if abs(correction)>.25:
            return 'REPOSITION',0.
        return 'ALIGN',correction
    lateral=y*math.cos(t)-x*math.sin(t)
    if abs(lateral)>.016 or abs(t)>yaw_tol:
        return 'REPOSITION',0.
    step=cfg['fine_reverse_m'] if x<=cfg['fine_zone_m'] else cfg['coarse_reverse_m']
    distance=min(step,x-.009)
    if distance<.008:
        return 'REPOSITION',0.
    return 'BACKUP',distance

def report(p):
    x,y,t=offset(p)
    print(f'A 기준 앞 {x*100:.1f} cm, 왼쪽 {y*100:.1f} cm, 방향 {math.degrees(t):.1f}°',*decision(p),flush=True)

def reference():
    p,quality=locate(read(cfg['reference']),goal)
    if quality<.85 or decision(p)[0]!='AT_A':
        raise ValueError('도킹 기준과 복귀 A 불일치')

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('scans',nargs='*')
    args=parser.parse_args()
    reference()
    print('정렬점',stage,'A',goal)
    for file in args.scans:
        print(file,end=' ')
        p,q=locate(read(file),goal)
        report(p)
