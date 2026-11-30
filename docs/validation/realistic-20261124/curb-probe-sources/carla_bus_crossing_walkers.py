"""Owned walkers on surveyed crosswalks; never ticks or controls ego.

The current Town05 map has no pedestrian signal regulatory elements. This
fixture treats selected crossings as unsignalized yielding scenarios and records
that assumption. It is not a validation of a pedestrian signal controller.
"""
import math
import random
import time

import carla
from shapely.geometry import LineString, Point, Polygon
from carla_bus_native_walker import NativeCrossingMotion, NativeWalkerPump
from carla_bus_crossing_policy import VehicleApproach, safe_to_enter, release_due, missing_crossings


def footprint(actor):
    vertices=actor.bounding_box.get_world_vertices(actor.get_transform())
    return Polygon([(p.x,p.y) for p in vertices]).convex_hull


def sidewalk_approach(world, curb, opposite):
    """Survey a short sidewalk approach, including static obstruction rays.

    These are pedestrian staging points, never vehicle route modifications.
    Fail before driving if no surveyed approach exists.
    """
    dx,dy=curb.x-opposite.x,curb.y-opposite.y
    length=math.hypot(dx,dy);dx,dy=dx/length,dy/length
    for sideways in (0.,.8,-.8,1.6,-1.6):
        start=carla.Location(curb.x+2*dx-sideways*dy,curb.y+2*dy+sideways*dx,curb.z)
        valid=True
        for i in range(13):
            f=i/12
            point=carla.Location(start.x*(1-f)+curb.x*f,start.y*(1-f)+curb.y*f,curb.z)
            hits=world.cast_ray(point+carla.Location(z=3),point-carla.Location(z=2))
            ground=next((h.location.z for h in hits if str(h.label)=='Sidewalks'),None)
            if ground is None or any(str(h.label) not in ('Sidewalks','NONE') and
                                     ground+.1<h.location.z<ground+2.2 for h in hits):
                valid=False;break
            if i==0:start.z=ground
        if valid:
            # A vertical ray alone can miss a thin post between samples.
            for height in (.5,1.,1.6):
                if world.cast_ray(start+carla.Location(z=height),curb+carla.Location(z=height)):
                    valid=False;break
        if valid:return start
    raise ValueError('No clear, surveyed sidewalk approach to crossing')


class CrossingWalkers:
    cases=((46,'approaching',1),(55,'before_arrival',1),(61,'group',3))
    def __init__(self,node,inventory,seed):
        self.node=node;self.world=node.world;self.rows=[];self.last=-math.inf
        self.client=getattr(node,'carla',None);self.nav_pump=None
        self.enabled=False;self.token=str(time.time_ns());self.first={}
        self.report={'seed':seed,'signal_policy':'unsignalized yielding; no pedestrian signal in current map',
                     'walkers':[],'events':[],'samples':[],'collisions':[]}
        node.result['crossing_walkers']=self.report
        self.inventory=inventory;self.rng=random.Random(seed)

    def event(self,event,**kw):
        row={'event':event,'sim_time':self.world.get_snapshot().timestamp.elapsed_seconds,**kw}
        self.report['events'].append(row);self.node.event('crossing_'+event,**kw)

    def spawn(self):
        # The bus client's normal ROS loop only reads snapshots. Native walker
        # navigation needs its own observing client, pumped once per world frame.
        self.client=carla.Client(self.node.args.host,self.node.args.port)
        self.client.set_timeout(10.)
        self.world=self.client.get_world()
        self.world.wait_for_tick(5.)
        if self.inventory['map']!=self.world.get_map().name:
            raise ValueError('Crosswalk survey map mismatch')
        cases=self.cases
        by_id={c['native_index']:c for c in self.inventory['crossings']}
        from carla_bus_crosswalk_inventory import closed_polygons
        native=list(closed_polygons(self.world.get_map().get_crosswalks()))
        planned=[]
        self.world.set_pedestrians_seed(self.report['seed'])
        self.world.set_pedestrians_cross_factor(0.)
        self.report.update(locomotion='physical approach; native crossing except physical road crossing at55; native curb exit',
                           blueprint_policy='validated adult walker.pedestrian.0044',cross_factor=0.)
        try:
            for index,mode,count in cases:
                c=by_id[index]
                if not c['both_sidewalks_verified']:raise ValueError('Unverified crossing sidewalk')
                expected=c['polygon'];actual=native[index]
                if len(expected)!=len(actual) or any(
                    math.dist(p,(q.x,q.y,q.z))>.01 for p,q in zip(expected,actual)):
                    raise ValueError('Native crossing geometry changed since survey')
                ends=[carla.Location(p['x'],p['y'],p['z']) for p in c['sidewalk_ends']]
                if self.rng.randrange(2):ends.reverse()
                dx,dy=ends[1].x-ends[0].x,ends[1].y-ends[0].y
                length=math.hypot(dx,dy);dx/=length;dy/=length
                staging=[sidewalk_approach(self.world,ends[0],ends[1]),
                         sidewalk_approach(self.world,ends[1],ends[0])]
                goals=[staging[0],staging[1]]
                if count>1:
                    goals=[staging[0]-carla.Location(x=dx,y=dy),
                           staging[1]+carla.Location(x=dx,y=dy)]
                    # Survey both departure sidewalks before creating actors.
                    for origin,ux,uy in ((ends[1],dx,dy),(ends[0],-dx,-dy)):
                        sign=1 if ux>0 else -1
                        for lateral in [i*.6 for i in range(-1,16)]:
                            for depth in (1.2,1.5,1.8):
                                point=origin+carla.Location(x=ux*depth-uy*lateral*sign,y=uy*depth+ux*lateral*sign)
                                if not self.is_sidewalk(point):raise ValueError('Departure strip is not sidewalk')
                for end,goal in zip(ends,goals):self.survey_segment(end,goal)
                for ordinal in range(count):
                    offset=(0.,1.2,-1.2)[ordinal]
                    shifted=[p+carla.Location(x=-dy*offset,y=dx*offset) for p in ends]
                    start=sidewalk_approach(self.world,shifted[0],shifted[1])
                    self.survey_segment(start,ends[0]-carla.Location(x=dx*.5,y=dy*.5))
                    planned.append(dict(crossing=c,mode=mode,ordinal=ordinal,count=count,path=ends[:],
                        blueprint='walker.pedestrian.0044',staging=[start,goals[1]],goals=goals[:],
                        cycle=0,state='staging',started=None,speed=1.3))
            for row in planned:
                index=row['crossing']['native_index'];ordinal=row['ordinal'];path=row['path']
                bp=self.world.get_blueprint_library().find(row['blueprint'])
                bp.set_attribute('role_name',f'bus_crossing_{self.token}_{index}_{ordinal}')
                if bp.has_attribute('is_invincible'):bp.set_attribute('is_invincible','false')
                yaw=math.degrees(math.atan2(path[1].y-path[0].y,path[1].x-path[0].x))
                actor=self.world.try_spawn_actor(bp,carla.Transform(row['staging'][0]+carla.Location(z=1.),carla.Rotation(yaw=yaw)))
                if actor is None:raise RuntimeError(f'Crossing pedestrian spawn rejected: {index}/{ordinal}')
                row['actor']=actor;self.rows.append(row)
                self.send_control(actor,carla.WalkerControl(speed=0.))
                self.report['walkers'].append(dict(id=actor.id,crosswalk=index,mode=row['mode'],ordinal=ordinal,
                    blueprint=row['blueprint'],physical_road=index==55,path=[[p.x,p.y,p.z] for p in path],
                    sidewalk_staging=[[p.x,p.y,p.z] for p in row['staging']],speed_mps=row['speed']))
            self.world.wait_for_tick(5)
            for row in self.rows:
                row['controller']=self.world.spawn_actor(self.world.get_blueprint_library().find('controller.ai.walker'),carla.Transform(),attach_to=row['actor'])
                self.new_motion(row)
            self.world.wait_for_tick(5)
            self.report['navigation_pump']={'observed_frames':0}
            self.nav_pump=NativeWalkerPump(self.world,self.report['navigation_pump'])
            self.nav_pump.start()
            self.enabled=True
        except BaseException:
            self.cleanup();raise

    def is_sidewalk(self,point):
        hits=self.world.cast_ray(point+carla.Location(z=3),point-carla.Location(z=3))
        return next((str(h.label) for h in hits if str(h.label) in ('Roads','RoadLines','Sidewalks')),None)=='Sidewalks'

    def survey_segment(self,start,end):
        for i in range(31):
            point=start*(1-i/30)+end*(i/30)
            if not self.is_sidewalk(point):raise ValueError('Approach/exit is not sidewalk')

    def send_control(self,actor,control):
        responses=self.client.apply_batch_sync([carla.command.ApplyWalkerControl(actor.id,control)],False)
        if len(responses)!=1 or responses[0].error:raise RuntimeError('Pedestrian control RPC failed')

    def rank(self,row):
        return row['ordinal'] if row['cycle']%2==0 else row['count']-1-row['ordinal']

    def new_motion(self,row):
        dx=row['path'][1].x-row['path'][0].x
        dy=row['path'][1].y-row['path'][0].y
        length=math.hypot(dx,dy)
        departure_anchor=row['path'][1]+carla.Location(x=1.5*dx/length,y=1.5*dy/length)
        row['motion']=NativeCrossingMotion(row['actor'],row['controller'],row['path'],row['goals'][1],
            Polygon([(p[0],p[1]) for p in row['crossing']['polygon']]),row['speed'],
            apply_control=lambda control:self.send_control(row['actor'],control),
            departure_distance=8.4-2.4*self.rank(row) if row['count']>1 else 0.,
            departure_sign=1 if dx>0 else -1,is_sidewalk=self.is_sidewalk,
            physical_road=row['crossing']['native_index']==55,departure_anchor=departure_anchor)

    def approaches(self,c,vehicles):
        area=Polygon([(p[0],p[1]) for p in c['polygon']])
        result=[]
        for actor in vehicles:
            box=footprint(actor);distance=box.distance(area)
            if distance>100:continue
            loc=actor.get_location();f=actor.get_transform().get_forward_vector()
            ray=LineString([(loc.x,loc.y),(loc.x+f.x*100,loc.y+f.y*100)])
            approaching=ray.intersects(area.buffer(actor.bounding_box.extent.y))
            result.append(VehicleApproach(distance,actor.get_velocity().length(),approaching))
        return result

    def sample(self):
        if not self.enabled:return
        self.nav_pump.check()
        now=self.world.get_snapshot().timestamp.elapsed_seconds
        if now-self.last<.05:return
        self.last=now;vehicles=list(self.world.get_actors().filter('vehicle.*'))
        for row in sorted(self.rows,key=lambda r:(r['crossing']['native_index'],self.rank(r))):
            actor=row['actor'];c=row['crossing'];cycle=row['cycle'];motion=row['motion']
            if not actor.is_alive:raise RuntimeError('Crossing walker disappeared')
            location=actor.get_location();key=(c['native_index'],cycle)
            gap=cycle*self.node.length+c['route_distance_m']-self.node.progress_m
            peers=[r for r in self.rows if r['crossing']['native_index']==c['native_index']]
            rank=self.rank(row)
            predecessor=next((r for r in peers if self.rank(r)==rank-1),None)
            queued=predecessor is None or (predecessor['started'] is not None and now-predecessor['started']>=2.)
            if motion.state=='staging' and queued and 0<gap<=(115 if row['mode']=='before_arrival' else 80):
                self.survey_segment(location,row['path'][0]-(row['path'][1]-row['path'][0])*(.5/motion.length))
                motion.start_approach(now)
                self.event('sidewalk_approach_started',id=actor.id,crosswalk=c['native_index'],cycle=cycle)
            previous=motion.state
            first=self.first.get(key)
            due=release_due(row['mode'],gap,now-first if first is not None else -math.inf,rank)
            release=due and safe_to_enter(self.approaches(c,vehicles)) if motion.state in ('preparing','ready') else False
            try:state=motion.update(now,release=release)
            except Exception as error:
                self.event('motion_failure',id=actor.id,crosswalk=c['native_index'],cycle=cycle,
                    state=motion.state,xyz=[location.x,location.y,location.z],error=str(error))
                raise
            row['state']=state
            if previous=='approaching' and state=='preparing':
                self.event('sidewalk_approach_finished',id=actor.id,crosswalk=c['native_index'],cycle=cycle)
            if state=='crossing' and previous!='crossing':
                row['started']=now;self.first.setdefault(key,now)
                self.event('started',id=actor.id,crosswalk=c['native_index'],cycle=cycle,route_gap_m=gap,
                    xyz=[location.x,location.y,location.z],goal=[motion.goal.x,motion.goal.y,motion.goal.z])
            if previous=='crossing' and state in ('leaving','finished'):
                self.assert_sidewalk_body(actor)
                self.event('finished',id=actor.id,crosswalk=c['native_index'],cycle=cycle,duration_s=now-row['started'],
                    body_vertices=[[p.x,p.y,p.z] for p in actor.bounding_box.get_world_vertices(actor.get_transform())],
                    departure_goal=[motion.departure_goal.x,motion.departure_goal.y,motion.departure_goal.z] if state=='leaving' else None)
            if state=='finished' and previous!='finished':
                self.assert_sidewalk_body(actor)
                self.event('sidewalk_exit_finished',id=actor.id,crosswalk=c['native_index'],cycle=cycle,
                    body_vertices=[[p.x,p.y,p.z] for p in actor.bounding_box.get_world_vertices(actor.get_transform())])
            box=footprint(actor)
            for other in vehicles+[r['actor'] for r in self.rows if r is not row]:
                if other.get_location().distance(location)>20:continue
                if box.distance(footprint(other))<.01:
                    self.report['collisions'].append(dict(frame=self.world.get_snapshot().frame,walker=actor.id,other=other.id))
                    raise RuntimeError('Crossing walker footprint overlap')
            self.report['samples'].append(dict(t=now,id=actor.id,state=state,cycle=cycle,
                xyz=[location.x,location.y,location.z],native_active=motion.active,ego_speed_mps=self.node.ego.get_velocity().length(),
                ego_clearance_m=box.distance(footprint(self.node.ego)),route_gap_m=gap))
        for index in {r['crossing']['native_index'] for r in self.rows}:
            peers=[r for r in self.rows if r['crossing']['native_index']==index]
            first=peers[0]
            gap=first['cycle']*self.node.length+first['crossing']['route_distance_m']-self.node.progress_m
            if gap < -20 and all(r['state']=='finished' for r in peers):
                for row in peers:
                    row['path'].reverse();row['goals'].reverse();row['cycle']+=1
                    row['state']='staging';row['started']=None;self.new_motion(row)

    def assert_sidewalk_body(self,actor):
        if not all(self.is_sidewalk(p) for p in actor.bounding_box.get_world_vertices(actor.get_transform())):
            raise RuntimeError('Crossing completion body not fully on sidewalk')

    def cleanup(self):
        self.enabled=False
        if self.nav_pump:
            self.nav_pump.stop()
            self.nav_pump=None
        if not self.rows:return
        owned=[];stop_errors=[]
        for row in self.rows:
            if 'controller' in row:
                if 'motion' in row:
                    try:row['motion'].stop()
                    except Exception as error:stop_errors.append(dict(actor_id=row['actor'].id,error=str(error)))
                owned.append(row['controller'].id)
            owned.append(row['actor'].id)
        responses=self.client.apply_batch_sync([carla.command.DestroyActor(i) for i in owned],False)
        failures=stop_errors+[dict(actor_id=i,error=r.error) for i,r in zip(owned,responses) if r.error]
        if len(responses)!=len(owned):failures.append(dict(error='Incomplete cleanup responses'))
        if failures:
            self.report.setdefault('cleanup_errors',[]).extend(failures)
            raise RuntimeError('Crossing actor cleanup failed')
        self.rows=[]

    def validate_completion(self,laps):
        missing=missing_crossings([row['actor'].id for row in self.rows],self.report['events'],laps)
        self.report['missing_crossings']=missing
        self.report['physical_crossings_complete']=not missing
        exits={(e['id'],e['cycle']) for e in self.report['events'] if e['event']=='sidewalk_exit_finished'}
        missing_exits=[(r['actor'].id,cycle) for r in self.rows for cycle in range(laps) if (r['actor'].id,cycle) not in exits]
        self.report['missing_sidewalk_exits']=missing_exits
        if missing_exits:self.report['physical_crossings_complete']=False
        if missing or missing_exits:
            raise RuntimeError(f'Pedestrian scenario incomplete: crossings={missing}, exits={missing_exits}')
