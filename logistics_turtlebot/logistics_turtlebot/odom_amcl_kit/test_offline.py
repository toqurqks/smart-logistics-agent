from mission import step,read,validate,geometry
import math
missions=read('routes.yaml')['missions']
for name,points in missions.items():
    validate(points)
    for u,v in zip(points,points[1:]):
        d,turn=geometry(u['pose'],v)
        yaw=u['pose'][2]+turn
        signed=-d if v['reverse'] else d
        end=[u['pose'][0]+signed*math.cos(yaw),u['pose'][1]+signed*math.sin(yaw)]
        assert math.dist(end,v['pose'][:2])<1e-6
        assert step(v['pose'],u,v)['action']=='position_in_tolerance'
        if d>.04:
            a=step([*u['pose'][:2],yaw],u,v)
            assert a['meters']*signed>0 and abs(a['meters'])<=.14
    print(name,len(points)-1,'legs OK')
u,v=missions['outbound'][:2]
try:step([1000,1000,0],u,v)
except ValueError:pass
else:raise AssertionError('outside segment')
