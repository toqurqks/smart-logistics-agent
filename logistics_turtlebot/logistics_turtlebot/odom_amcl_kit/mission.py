"""One explicit action per invocation. stdout JSON, progress on stderr."""
import argparse, math, os, sys, json, yaml, fcntl, signal
from pathlib import Path
from math import atan2,pi,dist,remainder
def read(p):return yaml.safe_load(Path(p).read_text())
def reply(**kw):print(json.dumps(kw,ensure_ascii=False,allow_nan=False),flush=True)
def validate(points):
    if len(points)<2:raise ValueError('at least two points')
    for i,w in enumerate(points):
        if not w['name'] or len(w['pose'])!=3 or not all(math.isfinite(v) for v in w['pose']):
            raise ValueError('invalid waypoint')
        if i and not isinstance(w['reverse'],bool):raise ValueError('reverse must be boolean')
def geometry(p,w):
    x,y,_=w['pose']
    return dist(p[:2],[x,y]),remainder(atan2(y-p[1],x-p[0])+(pi if w['reverse'] else 0)-p[2],2*pi)
def step(p,prev,w):
    d,a=geometry(p,w)
    if d<=.035:return dict(action='position_in_tolerance',meters=0.,radians=0.)
    x,y=prev['pose'][:2]
    dx,dy=w['pose'][0]-x,w['pose'][1]-y
    t=max(0.,min(1.,((p[0]-x)*dx+(p[1]-y)*dy)/max(1e-10,dx*dx+dy*dy)))
    if dist(p[:2],[x+t*dx,y+t*dy])>.10:raise ValueError('outside segment')
    if abs(a)>.055:
        if d<.16 or (prev['name'] in ('A','B','start','goal') and dist(p[:2],prev['pose'][:2])<.25):
            return dict(action='manual_alignment',meters=0.,radians=0.)
        return dict(action='turn',meters=0.,radians=max(-.35,min(.35,a)))
    return dict(action='translate',meters=(-1 if w['reverse'] else 1)*min(.14,d-.012),radians=0.)
def segment_offset(p,prev,w):
    x,y=prev['pose'][:2]
    dx,dy=w['pose'][0]-x,w['pose'][1]-y
    t=max(0.,min(1.,((p[0]-x)*dx+(p[1]-y)*dy)/max(1e-10,dx*dx+dy*dy)))
    return dist(p[:2],[x+t*dx,y+t*dy])
def plan_from_current(p,prev,w,*,max_corridor_m=.45,align_final_yaw=False):
    """Replan directly from current AMCL pose `p` to waypoint `w`."""
    d,a=geometry(p,w)
    if d<=.035:
        if align_final_yaw:
            yaw_err=remainder(w['pose'][2]-p[2],2*pi)
            if abs(yaw_err)>.06:
                return dict(action='turn',meters=0.,radians=max(-.25,min(.25,yaw_err)),
                            remaining_m=round(d,4),offset_m=0.,replanned=True,reason='final_yaw_align')
        return dict(action='position_in_tolerance',meters=0.,radians=0.,
                    remaining_m=round(d,4),offset_m=0.,replanned=False,reason='arrived')
    perp=segment_offset(p,prev,w)
    if perp>max_corridor_m:
        raise ValueError(f'outside segment ({perp:.3f}m > {max_corridor_m:.2f}m)')
    replanned=perp>.10
    reason='replan_from_offset' if replanned else 'on_track'
    if abs(a)>.055:
        near_zone=d<.16 or (prev['name'] in ('A','B','start','goal') and dist(p[:2],prev['pose'][:2])<.25)
        max_turn=.20 if near_zone else .35
        return dict(action='turn',meters=0.,radians=max(-max_turn,min(max_turn,a)),
                    remaining_m=round(d,4),offset_m=round(perp,4),replanned=replanned,reason=reason)
    return dict(action='translate',meters=(-1 if w['reverse'] else 1)*min(.14,d-.012),radians=0.,
                remaining_m=round(d,4),offset_m=round(perp,4),replanned=replanned,reason=reason)
def navigate_to_waypoint(rt_mod,mission_name,index,prev,w,*,execute=False,align_final_yaw=True,
                         max_steps=40,max_replans=6,max_corridor_m=.45):
    """Drive to waypoint `w`, stopping, re-localizing via AMCL and replanning on drift."""
    cur_pose=rt_mod.check()['pose']
    op=plan_from_current(cur_pose,prev,w,max_corridor_m=max_corridor_m,align_final_yaw=align_final_yaw)
    if not execute:
        return dict(status='no_motion',mission=mission_name,index=index,target=w['name'],
                    pose=cur_pose,steps=0,replans=0,logs=[],**op)
    logs=[]
    replans=0
    best_dist=geometry(cur_pose,w)[0]
    stalled_translates=0
    for step_no in range(1,max_steps+1):
        op=plan_from_current(cur_pose,prev,w,max_corridor_m=max_corridor_m,align_final_yaw=align_final_yaw)
        if op['action']=='position_in_tolerance':
            return dict(status='arrived',mission=mission_name,index=index,target=w['name'],
                        final_pose=cur_pose,steps=step_no-1,replans=replans,logs=logs,**op)
        print(f"[goto {mission_name}:{index}->{w['name']}] step={step_no} action={op['action']} "
              f"d={op['remaining_m']:.3f}m off={op['offset_m']:.3f}m "
              f"m={op['meters']:.3f} rad={op['radians']:.3f} replan={op['replanned']}",
              flush=True,file=sys.stderr)
        res=rt_mod.execute_with_driver(
            f'{mission_name}_{index}_{step_no}',
            op['meters'],op['radians'],cur_pose,recoverable_drift=True,
        )
        if res.get('log'):logs.append(res['log'])
        cur_pose=res['pose']
        if res['status']=='replan_needed':
            replans+=1
            print(f"[replan {replans}/{max_replans}] reason={res['reason']} new_pose={cur_pose}",
                  flush=True,file=sys.stderr)
            if replans>max_replans:
                return dict(status='max_replans_exceeded',mission=mission_name,index=index,
                            target=w['name'],final_pose=cur_pose,steps=step_no,
                            replans=replans,reason=res['reason'],logs=logs)
            continue
        if op['action']=='translate':
            new_dist=geometry(cur_pose,w)[0]
            if best_dist-new_dist>=.005:
                best_dist=new_dist
                stalled_translates=0
            else:
                stalled_translates+=1
                if stalled_translates>=3:
                    return dict(status='no_progress',mission=mission_name,index=index,
                                target=w['name'],final_pose=cur_pose,steps=step_no,
                                replans=replans,logs=logs)
    return dict(status='max_steps_exceeded',mission=mission_name,index=index,target=w['name'],
                final_pose=cur_pose,steps=max_steps,replans=replans,logs=logs)
def main():
    cfg=read('settings.yaml')
    missions=read('routes.yaml')['missions']
    arg=argparse.ArgumentParser()
    sub=arg.add_subparsers(dest='op',required=True)
    for k in ['bringup','localize','check','help']:sub.add_parser(k)
    for k in ['plan','rviz','preview','step','goto','run']:
        cmd=sub.add_parser(k)
        cmd.add_argument('mission',choices=missions.keys())
        if k=='preview':
            cmd.add_argument('--from-current',action='store_true')
            cmd.add_argument('--loops',type=int,default=0)
            cmd.add_argument('--speed',type=float,default=1.0)
        if k in ('step','goto'):
            cmd.add_argument('index',type=int)
            cmd.add_argument('--execute',action='store_true')
        if k=='step':
            cmd.add_argument('--replan',action='store_true')
        if k in ('goto','run'):
            if k=='run':
                cmd.add_argument('--execute',action='store_true')
                cmd.add_argument('--from-index',type=int,default=1)
            cmd.add_argument('--align-yaw',action='store_true')
            cmd.add_argument('--max-steps',type=int,default=40)
            cmd.add_argument('--max-replans',type=int,default=6)
            cmd.add_argument('--max-corridor',type=float,default=.45)
    if len(sys.argv)==1:return arg.print_help()
    a=arg.parse_args()
    if a.op=='help':return arg.print_help()
    if hasattr(a,'mission'):
        pts=missions[a.mission]
        validate(pts)
    if a.op=='plan':
        legs=[]
        for i,(u,v) in enumerate(zip(pts,pts[1:]),1):
            d,_=geometry(u['pose'],v)
            legs.append(dict(index=i,start=u['name'],target=v['name'],reverse=v['reverse'],meters=round(d,4),pose=v['pose']))
        return reply(status='preview',mission=a.mission,legs=legs,example=cfg['example_only'])
    if type(cfg['domain'])!=int or not 0<=cfg['domain']<=232:raise ValueError('set domain in settings.yaml')
    os.environ.update(ROS_DOMAIN_ID=str(cfg['domain']),ROS_LOCALHOST_ONLY='0',
                      TURTLEBOT3_MODEL=cfg['model'],LDS_MODEL=cfg['lds'])
    if a.op=='bringup':os.execlp('ros2','ros2','launch','turtlebot3_bringup','robot.launch.py')
    if a.op=='preview':
        argv=[sys.executable,'-s','preview.py',a.mission,'--loops',str(a.loops),'--speed',str(a.speed)]
        if a.from_current:argv.append('--from-current')
        os.execv(sys.executable,argv)
    if a.op in ('locate','localize','step','goto','run'):
        m=Path(cfg['map']).resolve()
        if not (m.parent/read(m)['image']).is_file():raise ValueError('map image missing')
    if a.op=='localize':
        os.execlp('ros2','ros2','launch','nav2_bringup','localization_launch.py',
            'map:='+str(m),'params_file:='+str(Path('localization.yaml').resolve()),
            'use_sim_time:=false','use_composition:=False')
    if a.op=='rviz':
        import subprocess
        proc=subprocess.Popen([sys.executable,'-s','display.py',a.mission])
        try:subprocess.run(['rviz2','-d',str(Path('route.rviz').resolve())],check=True)
        finally:
            proc.terminate()
            proc.wait()
        return
    if a.op in ('step','goto','run'):
        if a.op in ('step','goto') and not 1<=a.index<len(pts):raise ValueError('use a target index from plan')
        if a.op=='run' and not 1<=a.from_index<len(pts):raise ValueError('use a valid --from-index from plan')
        if cfg.get('example_only') is not False:raise ValueError('replace example data first')
        if a.execute:
            lock=open(Path.home()/('.odom_step_'+str(cfg['domain'])+'.lock'),'a')
            fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    import runtime as rt
    signal.signal(signal.SIGTERM,signal.default_int_handler)
    rt.init()
    try:
        state=rt.check()
        if a.op=='check':return reply(status='stationary',**state)
        if a.op=='goto':
            out=navigate_to_waypoint(
                rt,a.mission,a.index,pts[a.index-1],pts[a.index],
                execute=a.execute,align_final_yaw=a.align_yaw,
                max_steps=a.max_steps,max_replans=a.max_replans,max_corridor_m=a.max_corridor,
            )
            return reply(**out)
        if a.op=='run':
            results=[]
            for idx in range(a.from_index,len(pts)):
                out=navigate_to_waypoint(
                    rt,a.mission,idx,pts[idx-1],pts[idx],
                    execute=a.execute,align_final_yaw=a.align_yaw,
                    max_steps=a.max_steps,max_replans=a.max_replans,max_corridor_m=a.max_corridor,
                )
                results.append(out)
                if a.execute and out['status']!='arrived':
                    return reply(status='mission_stopped',mission=a.mission,stopped_at=idx,results=results)
            return reply(status='mission_finished' if a.execute else 'no_motion',mission=a.mission,results=results)
        w=pts[a.index]
        if a.replan:
            op=plan_from_current(state['pose'],pts[a.index-1],w)
            info=dict(mission=a.mission,index=a.index,target=w['name'],before=state,**op)
            if not a.execute or op['action']=='position_in_tolerance':
                return reply(status='no_motion',**info)
            res=rt.execute_with_driver(a.mission+'_'+str(a.index),op['meters'],op['radians'],state['pose'],recoverable_drift=True)
            if res['status']=='replan_needed':
                # Re-plan once from newly settled AMCL pose
                op2=plan_from_current(res['pose'],pts[a.index-1],w)
                return reply(status='replan_needed',reason=res['reason'],after=res['pose'],
                             next_plan=op2,log=res['log'],**info)
            return reply(status='step_finished',after=res['pose'],log=res['log'],**info)
        op=step(state['pose'],pts[a.index-1],w)
        info=dict(mission=a.mission,index=a.index,target=w['name'],before=state,**op)
        if not a.execute or op['action'] in ('position_in_tolerance','manual_alignment'):
            return reply(status='no_motion',**info)
        path=rt.execute(a.mission+'_'+str(a.index),op['meters'],op['radians'],state['pose'])
        reply(status='step_finished',after=rt.check()['pose'],log=path,**info)
    finally:rt.close()
if __name__=='__main__':
    try:main()
    except KeyboardInterrupt:
        reply(status='interrupted')
        sys.exit(130)
    except Exception as e:
        reply(status='error',reason=str(e))
        sys.exit(1)
