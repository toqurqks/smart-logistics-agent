"""Local kinematics only. Does not call rclpy.init or create ROS publishers."""
from types import SimpleNamespace
import csv,io,cmath
import runtime as rt

def simulate(length,turn):
    t=0.
    z=0j
    a=v=w=0.
    def spin(dt):
        nonlocal t,z,a
        z+=v*dt*cmath.exp(1j*a)
        a+=w*dt
        t+=dt
    def send(x=0.,y=0.):
        nonlocal v,w
        v,w=x,y
    rt.spin=spin
    rt.send=send
    rt.clock=lambda:t
    rt.age=lambda msg:0.
    rt.snapshot=lambda:(z,a,z,a)
    rt.n=SimpleNamespace(count_publishers=lambda topic:1)
    rt.pub=SimpleNamespace(get_subscription_count=lambda:1)
    rt.app=SimpleNamespace(odom=None,scan=None,stationary=lambda:(z,a))
    rt.move('test',length,turn,csv.writer(io.StringIO()))
    assert abs(z-length)<.007 and abs(a-turn)<.013 and v==w==0.
if __name__=='__main__':
    for case in [(0.14,0),(-0.14,0),(0,.35),(0,-.35)]:
        simulate(*case)
    print('motion model OK')
