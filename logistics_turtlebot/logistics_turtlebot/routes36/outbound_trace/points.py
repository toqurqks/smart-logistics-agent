from pathlib import Path
import csv, math, yaml
ROOT=Path(__file__).resolve().parent
BASE=ROOT.parent
def history():
    with (ROOT/'history.csv').open() as f:
        rows=list(csv.DictReader(f))
    for row in rows:
        for k in ['x','y','yaw','epoch']:row[k]=float(row[k])
        if row['source']=='odom':
            # Approximate map alignment from the map->odom TF sampled before departure.
            x,y=row['x'],row['y']
            a=-.043
            row['x']=.482025+x*math.cos(a)-y*math.sin(a)
            row['y']=1.162999+x*math.sin(a)+y*math.cos(a)
            row['yaw']+=a
        row['yaw']=math.remainder(row['yaw'],math.tau)
    return rows

def route():
    d=yaml.safe_load((BASE/'soarm_outbound.yaml').read_text())
    return [[t[k] for k in ('x','y','yaw_rad')] for t in [d['start']]+d['waypoints']]

def legs():
    a,one,two,b=route()
    data=history()
    def via(i):
        return [data[i-1][k] for k in ('x','y','yaw')]
    return [[via(2),one],[via(7),via(8),two],[via(15),b]]
