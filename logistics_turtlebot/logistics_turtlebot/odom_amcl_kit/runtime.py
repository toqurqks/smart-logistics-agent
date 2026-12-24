"""ROS 2 Humble. Odometry segment controller adapted from Waffle 6."""
import time,csv,math,sys,rclpy
from pathlib import Path
from math import atan2,cos,sin
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from tf2_ros import Buffer,TransformListener,TransformException
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions

def angle(x): return math.remainder(x,math.tau)
def age(msg):
    t=msg.header.stamp
    return time.time()-t.sec-t.nanosec*1e-9
def tf_pose(t):
    v=t.transform.translation
    q=t.transform.rotation
    return v.x,v.y,2*atan2(q.z,q.w)

class DriftInterruption(RuntimeError):
    """Recoverable drift/AMCL disagreement after stopping and settling."""
    def __init__(self,reason,settled_pose):
        super().__init__(reason)
        self.reason=reason
        self.settled_pose=list(settled_pose)

def rx_age(kind):
    t_rx=getattr(app,f'{kind}_rx',None)
    if t_rx is not None:return clock()-t_rx
    return age(getattr(app,kind))

class Sensors:
    def __init__(self):
        self.node=rclpy.create_node('odom_amcl_step')
        self.tf=Buffer()
        self.listener=TransformListener(self.tf,self.node)
        self.scan=self.odom=None
        self.odom_rx=self.scan_rx=None
        self.node.create_subscription(LaserScan,'/scan',self._on_scan,qos_profile_sensor_data)
        self.node.create_subscription(Odometry,'/odom',self._on_odom,qos_profile_sensor_data)

    def _on_scan(self,m):
        self.scan=m
        self.scan_rx=clock()

    def _on_odom(self,m):
        self.odom=m
        self.odom_rx=clock()

    def stationary(self):
        start=clock()
        since=None
        while clock()-start<12:
            spin(.05)
            if not self.scan or not self.odom:continue
            try:
                z,a,p,b=snapshot()
            except (RuntimeError,TransformException):
                since=None
                continue
            v=self.odom.twist.twist
            if abs(v.linear.x)>.005 or abs(v.angular.z)>.02:
                since=None
                continue
            if since is None:since=clock()
            if clock()-since>.4:return [p.real,p.imag,b]
        raise RuntimeError('No fresh stationary odometry, scan or map transform')

def init():
    global app,n
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    app=Sensors()
    n=app.node
pub=None
clock=time.monotonic
def spin(dt):
    until=clock()+dt
    while clock()<until:rclpy.spin_once(n,timeout_sec=max(0.,until-clock()))
def send(v=0.,w=0.):
    m=Twist();m.linear.x=float(v);m.angular.z=float(w);pub.publish(m)
def stop():
    if pub:
        for _ in range(12):send();spin(.05)
def snapshot():
    od=app.odom
    if not 0.<=rx_age('odom')<.32 or not 0.<=rx_age('scan')<.5:raise RuntimeError('stale data')
    p=od.pose.pose;q=p.orientation
    a=2*atan2(q.z,q.w)
    t=app.tf.lookup_transform('map','odom',rclpy.time.Time())
    if not -2.0<age(t)<1.5:raise RuntimeError('TF stale')
    x,y,b=tf_pose(t)
    z=complex(p.position.x,p.position.y)
    if not all(map(math.isfinite,(x,y,b,z.real,z.imag,a))):raise RuntimeError('nonfinite pose')
    return z,a,complex(x,y)+z*complex(cos(b),sin(b)),angle(a+b)
def move(label,length,delta,writer,*,recoverable_drift=False):
    spin(.15)
    z0,a0,m0,b0=snapshot()
    start=last=clock()
    direction=complex(cos(a0),sin(a0))
    print(label,'m',length,'rad',delta,'start',m0,b0,flush=True,file=sys.stderr)
    def handle_drift(reason):
        if not recoverable_drift:
            raise RuntimeError(reason)
        stop()
        settled=app.stationary()
        print('drift_replan',label,reason,'settled',settled,flush=True,file=sys.stderr)
        raise DriftInterruption(reason,settled)
    while True:
        spin(.045)
        if rx_age('odom')>.2 or rx_age('scan')>.35:
            send()
            until=clock()+1.5
            while (rx_age('odom')>.15 or rx_age('scan')>.3) and clock()<until:
                send();spin(.04)
        z,a,m,b=snapshot()
        elapsed=clock()-start
        if elapsed>15+abs(length)/.015+abs(delta)/.07:raise RuntimeError('timeout')
        if n.count_publishers('/cmd_vel')!=1 or pub.get_subscription_count()!=1:raise RuntimeError('graph changed')
        rel=(z-z0)/direction
        yaw=angle(a-a0)
        expected=m0+(z-z0)*complex(cos(b0-a0),sin(b0-a0))
        if abs(expected-m)>.075 or abs(angle(b-b0-yaw))>.13:
            handle_drift('localization disagreement')
        if length:
            sign=1 if length>0 else -1
            err=abs(length)-sign*rel.real
            if abs(rel.imag)>.025 or abs(yaw)>.09:
                handle_drift('heading')
            if err<.006:break
            v=sign*min(.023,.012+.05*elapsed,.014+.42*err)
            w=max(-.08,min(.08,-1.5*yaw-2*sign*rel.imag))
        else:
            err=angle(delta-yaw)
            if abs(err)<.012:break
            if abs(rel)>.035:
                handle_drift('rotation drift')
            v=0.;w=math.copysign(min(.16,.08+.24*elapsed,.068+.7*abs(err)),err)
        writer.writerow([time.time(),label,z.real,z.imag,a,m.real,m.imag,b,v,w])
        if clock()-last>4:print(label,round(err,3),m,round(b,3),flush=True,file=sys.stderr);last=clock()
        send(v,w)
    stop()
    print('stationary',app.stationary(),flush=True,file=sys.stderr)
def check():
    p=app.stationary()
    return dict(pose=p,cmd_publishers=n.count_publishers('/cmd_vel'),
                cmd_subscribers=n.count_subscribers('/cmd_vel'),odom_age=rx_age('odom'),scan_age=rx_age('scan'))
def open_driver():
    global pub
    if pub is not None:
        return pub
    if n.count_publishers('/cmd_vel') or n.count_subscribers('/cmd_vel')!=1:
        raise RuntimeError('Check /cmd_vel ownership')
    pub=n.create_publisher(Twist,'/cmd_vel',1)
    spin(.8)
    return pub
def execute_with_driver(label,length,delta,p0,*,recoverable_drift=True,pose_tol_xy=.02,pose_tol_yaw=.04):
    open_driver()
    fresh=app.stationary()
    if math.dist(p0[:2],fresh[:2])>pose_tol_xy or abs(angle(fresh[2]-p0[2]))>pose_tol_yaw:
        if recoverable_drift:
            return dict(status='replan_needed',reason='pose_shifted_before_start',pose=fresh,log=None)
        raise RuntimeError('pose changed')
    Path('logs').mkdir(exist_ok=True)
    path=Path('logs')/f'step_{time.time_ns()}.csv'
    try:
        with path.open('x',buffering=1) as f:
            out=csv.writer(f)
            out.writerow('time,phase,ox,oy,oa,x,y,yaw,v,w'.split(','))
            move(label,length,delta,out,recoverable_drift=recoverable_drift)
    except DriftInterruption as exc:
        return dict(status='replan_needed',reason=exc.reason,pose=exc.settled_pose,log=str(path))
    return dict(status='moved',pose=app.stationary(),log=str(path))
def execute(label,length,delta,p0):
    res=execute_with_driver(label,length,delta,p0,recoverable_drift=False,pose_tol_xy=.015,pose_tol_yaw=.03)
    return res['log']
def close():
    try:stop()
    finally:
        n.destroy_node()
        rclpy.shutdown()
