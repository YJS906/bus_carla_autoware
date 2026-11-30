import json,subprocess,time,os
import rclpy
from rosgraph_msgs.msg import Clock
from visualization_msgs.msg import Marker,MarkerArray
out='/out/dynamic-probe-isolated-smoke.jsonl'
env=dict(os.environ,ROS_DOMAIN_ID='187')
p=subprocess.Popen(['python3','/work/tools/carla_bus_intersection_probe.py','--output',out,'--duration','8'],env=env)
rclpy.init();n=rclpy.create_node('isolated_diagnostic_fixture')
c=n.create_publisher(Clock,'/clock',10)
d=n.create_publisher(MarkerArray,'/test/dynamic_obstacle_stop/debug_markers',10)
start=time.monotonic();i=0
while time.monotonic()-start<7:
 i+=1;clock=Clock();clock.clock.sec=i;c.publish(clock)
 msg=MarkerArray()
 if time.monotonic()-start<5:
  m=Marker();m.ns='rear_collisions';m.id=0;m.type=Marker.TEXT_VIEW_FACING;m.action=Marker.ADD;m.text='abcde\navoiding\nlast detection = 0.0s\n';msg.markers=[m]
 d.publish(msg);rclpy.spin_once(n,timeout_sec=.05)
code=p.wait(timeout=5);n.destroy_node();rclpy.shutdown()
rows=[json.loads(x) for x in open(out)]
assert code==0 and any(x['markers'] for x in rows) and any(not x['markers'] for x in rows)
assert all(x['sim_time']>0 for x in rows)
print(json.dumps({'exit_code':code,'rows':len(rows),'populated':sum(bool(x['markers']) for x in rows),'cleared':sum(not x['markers'] for x in rows),'clock':'simulated','domain':187}))
