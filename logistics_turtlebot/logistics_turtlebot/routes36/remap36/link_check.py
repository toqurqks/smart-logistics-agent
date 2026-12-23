"""Observe only. Report received rates, data age and gaps."""
import sys,time,rclpy,numpy as np
from sensor_msgs.msg import LaserScan,BatteryState
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from pathlib import Path
rclpy.init()
n=rclpy.create_node('link_check36')
samples={k:[] for k in ['scan','odom','position']}
def obs(k,t):
 if not samples[k] or samples[k][-1][2]!=t:samples[k].append((time.monotonic(),time.time()-t,t))
def cb(k,m):
 obs(k,m.header.stamp.sec+m.header.stamp.nanosec*1e-9)
for k,t in [('scan',LaserScan),('odom',Odometry)]:
 n.create_subscription(t,'/'+k,lambda m,k=k:cb(k,m),qos_profile_sensor_data)
battery=[]
n.create_subscription(BatteryState,'/battery_state',lambda m:battery.append(m.voltage),qos_profile_sensor_data)
start=time.monotonic()
while time.monotonic()-start<float(sys.argv[1]):
 rclpy.spin_once(n,timeout_sec=.05)
 try:obs('position',float(Path('live36.txt').read_text().split()[3]))
 except (IndexError,ValueError):pass
now=time.monotonic()
for k,s in samples.items():
 if len(s)<2:print(k,len(s));continue
 a,b,c=np.array(s).T
 print(k,len(s),'Hz',round((len(s)-1)/(a[-1]-a[0]),2),'age median/p95/max ms',np.round(np.percentile(b,[50,95,100])*1000),'max gap ms',round(max(np.diff(np.r_[a,now]))*1000),'last age ms',round((time.time()-c[-1])*1000))
if battery:print('battery',battery[-1])
n.destroy_node()
rclpy.shutdown()
