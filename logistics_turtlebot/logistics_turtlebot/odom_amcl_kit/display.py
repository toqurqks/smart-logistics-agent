import yaml,rclpy,math
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker,MarkerArray
from builtin_interfaces.msg import Duration
from tf2_ros import Buffer,TransformListener,TransformException
rclpy.init()
n=rclpy.create_node('odom_amcl_display')
pub=n.create_publisher(MarkerArray,'/odom_amcl_route',2)
buf=Buffer()
listener=TransformListener(buf,n)
import sys
mission=sys.argv[1]
d=yaml.safe_load(open('routes.yaml'))['missions'][mission]
labels=[q['name'] for q in d]
pts=[tuple(q['pose'][:2]) for q in d]
def draw():
    out=MarkerArray()
    def add(kind,x,y,z,size,color):
        m=Marker(); m.header.frame_id='map';m.id=len(out.markers);m.type=kind
        m.pose.orientation.w=1.;m.pose.position=Point(x=float(x),y=float(y),z=z)
        m.scale.x,m.scale.y,m.scale.z=size
        m.color.r,m.color.g,m.color.b,m.color.a=color
        m.lifetime=Duration(sec=2)
        out.markers.append(m)
        return m
    blue=(.02,.31,.78,1.)
    add(4,0,0,.018,(.018,.01,.01),blue).points=[Point(x=x,y=y) for x,y in pts]
    for (x,y),label in zip(pts,labels):
        add(3,x,y,.025,(.055,.055,.01),blue)
        add(9,x,y+.104,.10,(.07,.07,.075),(.04,.11,.25,1.)).text=label
    try:
        tf=buf.lookup_transform('map','base_footprint',rclpy.time.Time())
        if abs(n.get_clock().now().nanoseconds-rclpy.time.Time.from_msg(tf.header.stamp).nanoseconds)<1500000000:
            t=tf.transform.translation;q=tf.transform.rotation;a=2*math.atan2(q.z,q.w)
            add(1,t.x-.0555*math.cos(a),t.y-.0555*math.sin(a),.045,(.283,.306,.02),(.04,.69,.47,.68)).pose.orientation=q
            add(0,t.x,t.y,.07,(.15,.032,.042),(.96,.28,.06,1.)).pose.orientation=q
    except TransformException: pass
    pub.publish(out)
n.create_timer(.15,draw)
rclpy.spin(n)
