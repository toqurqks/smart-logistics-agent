"""Read-only map localization near A, using the stationary laser and the saved 2.5 cm grid."""
import math,sys,yaml,json
from pathlib import Path
import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt,map_coordinates
from scipy.optimize import least_squares
root=Path(__file__).resolve().parent
cfg=yaml.safe_load((root/'soarm_map.yaml').read_text())
res=cfg['resolution'];ox,oy,_=cfg['origin']
dist=distance_transform_edt(np.array(Image.open(root/cfg['image']))!=0)
def fit(scan):
 r=np.array(scan['ranges']);a=np.arange(len(r))*scan['angle_increment']+scan['angle_min']
 good=(r>.15)&(r<3.8)
 a=a[good];r=r[good]
 def error(p):
  x,y,t=p
  return map_coordinates(dist,[(oy-y-r*np.sin(a+t))/res+len(dist)-.5,(x-ox+r*np.cos(a+t))/res-.5],order=1,cval=12)
 def solve(x):
  return least_squares(error,x,loss='cauchy',f_scale=1.5,max_nfev=60,diff_step=1e-5)
 candidates=[solve([x,1.16,t]) for x in (.405,.545,.69) for t in (-.085,.02)]
 m=min(candidates,key=lambda z:z.cost)
 x,y,t=m.x
 return np.array([x+.064*np.cos(t),y+.064*np.sin(t),t]),np.mean(m.fun<1.5)
if __name__=='__main__':
 poses=[]
 for file in sys.argv[1:]:
  p,frac=fit(yaml.safe_load(open(file)));poses.append(p)
  print(file,p.round(5),round(frac,3))
 if len(poses)==2:
  (x,y,t),p=poses;dx,dy,dt=p-poses[0]
  print('Forward mm, left mm, yaw deg:',round(1000*(math.cos(t)*dx+math.sin(t)*dy),1),round(1000*(-math.sin(t)*dx+math.cos(t)*dy),1),round(math.degrees(dt),2))
