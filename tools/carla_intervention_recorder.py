"""Passive CARLA and ROS observer. Runs in a container separate from driving."""
from functools import partial
import gzip
import json
import math
from pathlib import Path
import signal
import time

import carla
import rclpy
from rosgraph_msgs.msg import Clock
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from rosidl_runtime_py.convert import message_to_ordereddict
from std_msgs.msg import String

from carla_intervention_store import EventStore

BASE='/planning/scenario_planning/lane_driving/'
TOPICS={'behavior':BASE+'behavior_planning/path','smooth':BASE+'motion_planning/path_smoother/path',
        'trajectory':'/planning/trajectory','odom':'/localization/kinematic_state',
        'actuation':'/control/command/actuation_cmd','control':'/control/command/control_cmd',
        'gear':'/vehicle/status/gear_status','hazard':'/system/emergency/hazard_status',
        'signals':'/perception/traffic_light_recognition/traffic_signals',
        'objects':'/perception/object_recognition/objects','mode':'/api/operation_mode/state'}
def xyz(p):
    return [p.x,p.y,p.z]

def stamp(m):
    s=getattr(getattr(m,'header',m),'stamp',None)
    return None if s is None else s.sec+s.nanosec*1e-9

def encode(key,m):
    if key in ('behavior','smooth','trajectory'):
        pts=[p.point if hasattr(p,'point') else p for p in m.points]
        return dict(points=[[*xyz(p.pose.position),p.longitudinal_velocity_mps] for p in pts],
                    left=[xyz(p) for p in getattr(m,'left_bound',[])],
                    right=[xyz(p) for p in getattr(m,'right_bound',[])])
    if key=='objects':
        return [dict(uuid=bytes(o.object_id.uuid).hex(),pose=message_to_ordereddict(
            o.kinematics.initial_pose_with_covariance.pose),shape=message_to_ordereddict(o.shape))
                for o in m.objects]
    return message_to_ordereddict(m)

class Observer(Node):
    def __init__(self, folder, meta):
        super().__init__('g29_intervention_recorder')
        self.store=EventStore(folder,meta)
        client=carla.Client('127.0.0.1',2000)
        client.set_timeout(2.)
        self.world=client.get_world()
        self.map=self.world.get_map()
        self.meta=meta
        self.meta['map']=self.map.name
        self.cache={}
        self.ros_clock=None
        self.create_subscription(Clock,'/clock',self.clock_update,QoSProfile(
            depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))
        self.bound={}
        self.actor_cache=[]
        self.next_refresh=0.
        self.last_frame=None
        self.sensor=None
        self.last_input = None
        self.ego_id=None
        self.status=self.create_publisher(String,'/g29/intervention/status',1)
        self.session_seen=False
        self.session_sub=self.create_subscription(String,'/g29/intervention/session',self.session,1)
        self.create_subscription(String,'/g29/intervention/input',self.driver,32)
        self.create_timer(2.,self.discover)
        self.create_timer(.2,self.sample)
        self.create_timer(1.,self.announce)
        self.discover()

    def session(self,msg):
        self.session_seen=True
        if msg.data.startswith('end '):
            self.store.finish(msg.data[4:])

    def clock_update(self,msg):
        self.ros_clock=(msg.clock.sec + msg.clock.nanosec*1e-9,time.monotonic())

    def announce(self):
        if self.session_seen and self.session_sub.get_publisher_count()==0 and self.store.stream:
            self.store.finish('service publisher disconnected')
        path=self.store.folder
        text = '기록 중 '+path.name if path else '최근 20초 대기'
        if self.last_input is None or time.monotonic()-self.last_input>2:
            text += ' · G29 입력 없음'
        self.status.publish(String(data=text))

    def discover(self):
        names=dict(self.get_topic_names_and_types())
        topics=dict(TOPICS)
        topics.update({name:name for name in names if name.startswith('/planning/planning_factors/')})
        for key,topic in topics.items():
            if topic in self.bound or not names.get(topic):
                continue
            typ=get_message(names[topic][0])
            qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
            if key=='mode':
                qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
            def update(k,t,raw):
                self.cache[k]=(time.monotonic(),t,raw)
                if k=='mode':
                    m=deserialize_message(raw,t)
                    self.store.add('mode',dict(mode=m.mode,transition=m.is_in_transition,
                                              enabled=m.is_autoware_control_enabled,sim=stamp(m)))
            self.bound[topic]=self.create_subscription(typ,topic,partial(update,key,typ),qos,raw=True)
            self.meta.setdefault('topic_types',{})[topic]=names[topic][0]

    def driver(self,msg):
        self.last_input=time.monotonic()
        data=json.loads(msg.data)
        self.store.add(data.pop('kind'),data)

    def sample(self):
        try:
            self.frame()
        except (OSError, RuntimeError, ValueError, TypeError) as exc:
            self.get_logger().warning(f'Frame incomplete: {exc}', throttle_duration_sec=5.)
            if self.store.stream:
                self.store.add('missing_frame',dict(reason=str(exc)))

    def frame(self):
        now=time.monotonic()
        if now>=self.next_refresh:
            self.actor_cache=[a for a in self.world.get_actors() if a.type_id.startswith(('vehicle.','walker.pedestrian.'))]
            self.next_refresh=now+1
        ego=next((a for a in self.actor_cache if a.attributes.get('role_name') in ('hero','ego_vehicle')),None)
        snap=self.world.get_snapshot()
        state=snap.find(ego.id) if ego else None
        if not state or snap.frame==self.last_frame:
            return
        self.last_frame=snap.frame
        if self.ego_id!=ego.id:
            if self.sensor and self.sensor.is_alive:
                self.sensor.destroy()
            self.sensor=self.world.spawn_actor(self.world.get_blueprint_library().find('sensor.other.collision'),
                                               carla.Transform(),attach_to=ego)
            self.ego_id=ego.id
            # CARLA sensor callbacks run outside the ROS executor.
            self.sensor.listen(lambda e:self.hits.put(dict(frame=e.frame,sim=e.timestamp,
                        other=e.other_actor.id,type=e.other_actor.type_id,impulse=xyz(e.normal_impulse))))
        pose=state.get_transform()
        actors=[]
        for a in self.actor_cache:
            obj=snap.find(a.id)
            if obj is None: continue
            t=obj.get_transform()
            if t.location.distance(pose.location)>70: continue
            wp=self.map.get_waypoint(t.location)
            actors.append(dict(id=a.id,type=a.type_id,role=a.attributes.get('role_name'),
                xyz=xyz(t.location),yaw=t.rotation.yaw,velocity=xyz(obj.get_velocity()),
                vertices=[xyz(p) for p in a.bounding_box.get_world_vertices(t)],
                road=wp.road_id,lane=wp.lane_id,s=wp.s))
        ros={}
        sim=snap.timestamp.elapsed_seconds
        for key,(recv,t,raw) in list(self.cache.items()):
            try:
                m=deserialize_message(raw,t)
            except (TypeError, RuntimeError, ValueError) as exc:
                self.get_logger().warning(f'{key} unavailable: {exc}', throttle_duration_sec=5.)
                continue
            ts=stamp(m)
            if key.startswith('/') and not m.factors:continue
            ros[key]=dict(stamp=ts,age_wall_s=now-recv,frame=getattr(getattr(m,'header',None),'frame_id',None),
                          value=encode(key,m))
        wp=self.map.get_waypoint(pose.location)
        ref=self.map.get_waypoint_xodr(37,-1,wp.s) if wp.road_id==37 else None
        lane=None
        if ref:
            lane=dict(center=xyz(ref.transform.location),right=xyz(ref.transform.get_right_vector()),
                      forward=xyz(ref.transform.get_forward_vector()),width=ref.lane_width)
        ctrl=ego.get_control()
        paired_clock=self.ros_clock
        if lane:
            outer=ref
            road_width=ref.lane_width
            while True:
                nxt=outer.get_right_lane()
                if not nxt or nxt.lane_type!=carla.LaneType.Driving or nxt.lane_id>=0:break
                road_width+=nxt.lane_width
                outer=nxt
            lane['same_direction_driving_width']=road_width
        sample=dict(sim=sim,ros_clock=paired_clock[0] if paired_clock else None,
                    clock_age_wall_s=now-paired_clock[1] if paired_clock else None,frame=snap.frame,ego=ego.id,actors=actors,lane1=lane,
            speed_mps=state.get_velocity().length(),ros=ros,missing=sorted(set(TOPICS)-ros.keys()),
            control=dict(throttle=ctrl.throttle,brake=ctrl.brake,steer=ctrl.steer,
                         gear=ctrl.gear,reverse=ctrl.reverse,read_after_frame=self.world.get_snapshot().frame))
        self.store.add('frame',sample)
        exit_capture = ('--shared-exit' in self.meta.get('args', ()) and
                        wp.road_id in (37, 2344, 2358, 27) and
                        (wp.road_id != 37 or wp.s >= 755))
        if self.study and (exit_capture or any(a['role']=='ring_incident' for a in actors)):
            self.study.write(json.dumps(sample,separators=(',',':'))+'\n')
            self.study.flush()
        while not self.hits.empty():
            self.store.add('collision',self.hits.get())

if __name__=='__main__':
    import queue
    import sys
    root=Path(sys.argv[1]);meta=json.loads(Path(sys.argv[2]).read_text())
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(args=[],signal_handler_options=SignalHandlerOptions.NO)
    node=Observer(root,meta)
    node.hits=queue.SimpleQueue()
    node.study=(gzip.open(Path(sys.argv[2]).with_name('approach.jsonl.gz'),'wt',compresslevel=1)
                if meta.get('ring_study') else None)
    stopping=False
    def stop(signum,frame):
        global stopping
        stopping=True
    for sig in (signal.SIGTERM,signal.SIGINT):
        signal.signal(sig,stop)
    try:
        while rclpy.ok() and not stopping:
            rclpy.spin_once(node,timeout_sec=.2)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):pass
    finally:
        end=Path(sys.argv[2]).with_name('end.txt')
        node.store.finish(end.read_text().strip() if end.exists() else 'recorder_shutdown')
        if node.sensor and node.sensor.is_alive:node.sensor.destroy()
        if node.study:node.study.close()
        node.destroy_node()
        rclpy.try_shutdown()
