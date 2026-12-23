"""Read-only static footprint comparison at saved poses. No Nav2 actions."""
import json
import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt
import return_dock as dock
from return_nav36 import Return, rclpy

def obstacles(grid):
    y,x=np.where(grid[::-1]<90)
    return dock.ox+(x+.5)*dock.res,dock.oy+(y+.5)*dock.res

def hits(p, cells):
    # Separating axes of the padded rectangle and each occupied grid square.
    x,y,t=p
    c,s=np.cos(t),np.sin(t)
    h=dock.res/2
    u,v=cells[0]-x+.0555*c,cells[1]-y+.0555*s
    a,b=.1515,.163
    pad=h*(abs(c)+abs(s))
    return np.count_nonzero((abs(u)<=a*abs(c)+b*abs(s)+h)&(abs(v)<=a*abs(s)+b*abs(c)+h)&
        (abs(u*c+v*s)<=a+pad)&(abs(v*c-u*s)<=b+pad))

def main():
    rclpy.init()
    app=Return(False)
    scans=[]
    for _ in range(3):
        cur=app.stationary()
        s=app.scan
        scans.append(dict(header=dict(frame_id=s.header.frame_id),ranges=s.ranges,angle_min=s.angle_min,
                          angle_increment=s.angle_increment,range_min=s.range_min,range_max=s.range_max))
    app.node.destroy_node()
    rclpy.shutdown()
    paths=json.loads((dock.ROOT/'outbound_trace/candidate.json').read_text())['legs']
    ref=None
    for name in ['soarm_map','waffle_final']:
        cfg=dock.read(name+'.yaml')
        if cfg['origin']!=[dock.ox,dock.oy,0] or cfg['resolution']!=dock.res:raise ValueError('grid mismatch')
        grid=np.array(Image.open(dock.ROOT/cfg['image']))
        dock.dist=distance_transform_edt(grid!=0)
        samples=[dock.locate(scan,dock.goal) for scan in scans]
        p=np.median([s[0] for s in samples],axis=0)
        cells=obstacles(grid)
        if ref is None:ref=p
        print(name,'scan',p,'quality',np.mean([s[1] for s in samples]),'occupied cells at scan pose',hits(p,cells),'at common pose',hits(ref,cells))
        for line in paths:
            blocked=[i for i,q in enumerate(line) if hits(q,cells)]
            print(len(blocked),'/',len(line),blocked[:20])
if __name__=='__main__':main()
