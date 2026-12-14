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
from carla_bus_crossing_policy import (
    VehicleApproach, safe_to_enter, release_due, missing_crossings, moving_approach_window,
    midblock_approach_window)


def footprint(actor):
    vertices=actor.bounding_box.get_world_vertices(actor.get_transform())
    return Polygon([(p.x,p.y) for p in vertices]).convex_hull


def sidewalk_approach(world, curb, opposite, *, depth=2.):
    """Survey a short sidewalk approach, including static obstruction rays.

    These are pedestrian staging points, never vehicle route modifications.
    Fail before driving if no surveyed approach exists.
    """
    dx,dy=curb.x-opposite.x,curb.y-opposite.y
    length=math.hypot(dx,dy);dx,dy=dx/length,dy/length
    for sideways in (0.,.8,-.8,1.6,-1.6):
        start=carla.Location(curb.x+depth*dx-sideways*dy,curb.y+depth*dy+sideways*dx,curb.z)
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
    # Crosswalk 46 borders a signal queue. Give its walker an earlier opportunity
    # while keeping the approaching-bus case at the next surveyed crossing.
    cases=((46,'before_arrival',1),(55,'approaching',1),(61,'group',3))
    # Negative site ID distinguishes the unmarked crossing from native crosswalks.
    midblock = -1
    # Retain the seeded direction draw at the empty first crossing.
    presentation_cases = ((46,'before_arrival',0),(55,'approaching',1),
                          (7,'approaching',1),(53,'before_arrival',1),
                          (3,'before_arrival',1),(midblock,'jaywalking',1))
    physical_crossings = {46, 55, 48, 23, 62, 43, 7, 53, 3, midblock}
    def __init__(self,node,inventory,seed):
        self.node=node;self.world=node.world;self.rows=[];self.last=-math.inf
        args = getattr(node, 'args', None)
        self.use_presentation_crossings = getattr(args, 'presentation', False) or getattr(args, 'presentation_traffic', False)
        self.client=getattr(node,'carla',None);self.nav_pump=None
        self.enabled=False;self.token=str(time.time_ns());self.first={}
        self.departure_order={}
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
        if self.use_presentation_crossings:
            cases=self.presentation_cases
            if getattr(self.node.args, 'midblock_only', False):
                cases = tuple(case for case in cases if case[0] == self.midblock)
            # This straight after S04 gives the bus room to pick up speed before
            # the pedestrian steps off the near curb. Both sidewalks are surveyed.
            # The westbound signal queue can cover x=-14 during the release window.
            # Retain the same unmarked straight and both surveyed sidewalks.
            site_x=-6. if getattr(self.node.args, 'midblock_only', False) else -14.
            ends=[{'x':site_x,'y':y,'z':.15} for y in (8.65,-7.1)]
            strip=[(site_x+dx,y,.15) for dx,y in ((-.6,8.65),(-.6,-7.1),
                                                   (.6,-7.1),(.6,8.65))]
            area=Polygon([p[:2] for p in strip])
            if any(area.intersects(Polygon([(p.x,p.y) for p in ring])) for ring in native):
                raise ValueError('Midblock fixture overlaps a marked crossing')
            route_point=min(self.node.reference,key=lambda p:math.hypot(
                p['carla']['x']-site_x,p['carla']['y']-3.2))
            by_id[self.midblock]=dict(native_index=self.midblock,polygon=strip,sidewalk_ends=ends,
                both_sidewalks_verified=all(self.is_sidewalk(carla.Location(**p)) for p in ends),
                route_distance_m=route_point['route_distance_m'])
            self.report['midblock_corridor']=strip
        planned=[]
        self.world.set_pedestrians_seed(self.report['seed'])
        self.world.set_pedestrians_cross_factor(0.)
        self.report.update(locomotion='physical sidewalk approach and queue advance; physical road crossing on the individual walker routes; native61 navigation activated only at release; physical surveyed two-leg group sidewalk departure',
                           blueprint_policy='validated adult walker.pedestrian.0044',cross_factor=0.)
        try:
            for index,mode,count in cases:
                c=by_id[index]
                if not c['both_sidewalks_verified']:raise ValueError('Unverified crossing sidewalk')
                if index != self.midblock:
                    expected=c['polygon'];actual=native[index]
                    if len(expected)!=len(actual) or any(
                        math.dist(p,(q.x,q.y,q.z))>.01 for p,q in zip(expected,actual)):
                        raise ValueError('Native crossing geometry changed since survey')
                ends=[carla.Location(p['x'],p['y'],p['z']) for p in c['sidewalk_ends']]
                if index != self.midblock and self.rng.randrange(2):ends.reverse()
                if count == 0:
                    continue
                dx,dy=ends[1].x-ends[0].x,ends[1].y-ends[0].y
                length=math.hypot(dx,dy);dx/=length;dy/=length
                # The building collider starts less than 2 m behind the near
                # curb on road 0. Keep the pedestrian capsule on open sidewalk.
                depth=1.2 if index == self.midblock else 2.
                staging=[sidewalk_approach(self.world,ends[0],ends[1],depth=depth),
                         sidewalk_approach(self.world,ends[1],ends[0],depth=depth)]
                goals=[staging[0],staging[1]]
                if count>1:
                    goals=[staging[0]-carla.Location(x=dx,y=dy),
                           staging[1]+carla.Location(x=dx,y=dy)]
                    # Survey both departure sidewalks before creating actors.
                    for origin,ux,uy in ((ends[1],dx,dy),(ends[0],-dx,-dy)):
                        sign=1 if ux>0 else -1
                        for lateral in [i*.6 for i in range(-1,16)]:
                            for depth in (1.2,1.5,1.8,2.3,2.6,2.9):
                                point=origin+carla.Location(x=ux*depth-uy*lateral*sign,y=uy*depth+ux*lateral*sign)
                                if not self.is_sidewalk(point):raise ValueError('Departure strip is not sidewalk')
                for end,goal in zip(ends,goals):self.survey_segment(end,goal)
                for ordinal in range(count):
                    # Prepare a single-file queue entirely on the sidewalk.
                    # Lateral curb offsets made native avoidance leave this
                    # narrow crossing. Road endpoints and goals stay centred.
                    shifted=ends[:]
                    shifted_goals=goals[:]
                    target=ends[0]-carla.Location(x=dx*.8*ordinal,y=dy*.8*ordinal)
                    start=sidewalk_approach(self.world,target,ends[1],depth=depth)
                    self.survey_segment(start,target-carla.Location(x=dx*.5,y=dy*.5))
                    for end,goal in zip(shifted,shifted_goals):self.survey_segment(end,goal)
                    speed = 2.0 if mode == 'jaywalking' else 1.3
                    if mode == 'jaywalking' and getattr(self.node.args, 'midblock_only', False):
                        speed = 1.7
                    if self.use_presentation_crossings and index == 7:
                        # A slower pedestrian exercises waiting for the last person
                        # at the marked crossing while retaining the normal gap check.
                        speed = 0.9
                    road_speed = 3.2 if mode == 'jaywalking' and getattr(self.node.args, 'midblock_only', False) else speed
                    planned.append(dict(road_speed=road_speed,crossing=c,mode=mode,ordinal=ordinal,count=count,path=shifted,
                        blueprint='walker.pedestrian.0044',staging=[start,shifted_goals[1]],goals=shifted_goals,
                        cycle=0,state='staging',started=None,speed=speed))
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
                    blueprint=row['blueprint'],physical_road=index in self.physical_crossings,path=[[p.x,p.y,p.z] for p in path],
                    sidewalk_staging=[[p.x,p.y,p.z] for p in row['staging']],speed_mps=row['road_speed'],sidewalk_speed_mps=row['speed']))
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

    def select_sidewalk_exit(self, pos, direction, crossing):
        # Some Town05 kerbs face a facade. Find a pavement route along the kerb
        # from the observed exit position before sending any walking command.
        heading = math.atan2(direction[1], direction[0])
        for degrees in (90, -90, 70, -70, 45, -45, 25, -25, 0, 105, -105):
            angle = heading + math.radians(degrees)
            dx, dy = math.cos(angle), math.sin(angle)
            goal = pos + carla.Location(x=3.0*dx, y=3.0*dy)
            if Point(goal.x, goal.y).distance(crossing) < 0.9:
                continue
            clear = True
            for offset in (-0.24, 0.0, 0.24):
                lateral = carla.Location(x=-dy*offset, y=dx*offset)
                if not all(self.is_sidewalk(pos + lateral + (goal-pos)*i/12)
                           for i in range(1, 13)):
                    clear = False
                    break
            if clear:
                return goal
        raise RuntimeError('No clear sidewalk route away from the painted crossing')

    def send_control(self,actor,control):
        responses=self.client.apply_batch_sync([carla.command.ApplyWalkerControl(actor.id,control)],False)
        if len(responses)!=1 or responses[0].error:raise RuntimeError('Pedestrian control RPC failed')

    def rank(self,row):
        return row['ordinal'] if row['cycle']%2==0 else row['count']-1-row['ordinal']

    @staticmethod
    def predecessor_has_space(row, snapshot):
        if row is None or row['state'] in ('leaving', 'finished'):
            return True
        if row['state'] != 'crossing':
            return False
        # Native walkers can take different times to cover the same road.
        # Wait for the preceding person to reach its midpoint before entry.
        state = snapshot.find(row['actor'].id)
        if state is None:
            return False
        pos = state.get_transform().location
        start, end = row['path']
        dx, dy = end.x - start.x, end.y - start.y
        return (pos.x-start.x)*dx + (pos.y-start.y)*dy >= (dx*dx+dy*dy)/2

    def departure_distance(self,row):
        key=(row['crossing']['native_index'],row['cycle'])
        order=self.departure_order.setdefault(key,[])
        actor_id=row['actor'].id
        if actor_id not in order:order.append(actor_id)
        return 8.4-2.4*order.index(actor_id)

    def new_motion(self,row):
        dx=row['path'][1].x-row['path'][0].x
        dy=row['path'][1].y-row['path'][0].y
        length=math.hypot(dx,dy)
        # Native crossing61 has a pole in the western1.5m departure strip.
        # The eastern sidewalk narrows at its corner: retain its original strip.
        departure_depth=2.6 if dx<0 else 1.5
        departure_anchor=row['path'][1]+carla.Location(
            x=departure_depth*dx/length,y=departure_depth*dy/length)
        approach_target=row['path'][0]-carla.Location(
            x=.8*self.rank(row)*dx/length,y=.8*self.rank(row)*dy/length)
        approach_waypoints=[]
        if row['crossing']['native_index']==61 and dx>0 and row['cycle']>0:
            # Return along the western departure strip before approaching the
            # curb. A diagonal from the group exit crosses the existing pole
            # near (19.2, 12.0). Keep physical collision enabled on both legs.
            location=row['actor'].get_location()
            approach_waypoints=[carla.Location(x=location.x,y=row['path'][0].y,z=location.z)]
        # At 46 a person parked on the first sidewalk-labelled curb points
        # kept generating a crosswalk stop after finishing. Follow the surveyed
        # sidewalk east, beyond the crossing, with the same physical walker.
        leave_east = self.use_presentation_crossings and row['crossing']['native_index'] == 46
        if leave_east:
            departure_anchor = None
        row['motion']=NativeCrossingMotion(row['actor'],row['controller'],row['path'],row['goals'][1],
            Polygon([(p[0],p[1]) for p in row['crossing']['polygon']]),row['speed'],
            apply_control=lambda control:self.send_control(row['actor'],control), road_speed=row.get('road_speed'),
            departure_distance=8.4-2.4*self.rank(row) if row['count']>1 or leave_east else 0.,
            departure_sign=(1 if dy<0 else -1) if leave_east else (1 if dx>0 else -1),is_sidewalk=self.is_sidewalk,
            physical_road=row['crossing']['native_index'] in self.physical_crossings,departure_anchor=departure_anchor,
            approach_target=approach_target,approach_waypoints=approach_waypoints,
            departure_distance_provider=lambda:self.departure_distance(row),
            departure_clearance=1.2, turn_on_sidewalk_entry=leave_east,
            select_sidewalk_exit=self.select_sidewalk_exit,
            clear_marked_exit=(self.use_presentation_crossings and
                               row['crossing']['native_index'] != self.midblock and
                               row['count'] == 1 and not leave_east),
            curb_arrival_distance=.1 if row['crossing']['native_index']==61 else .5)

    def approaches(self,c,vehicles,ego_route_gap_m=None):
        area=Polygon([(p[0],p[1]) for p in c['polygon']])
        result=[]
        for actor in vehicles:
            box=footprint(actor);distance=box.distance(area)
            if distance>100:continue
            loc=actor.get_location();f=actor.get_transform().get_forward_vector()
            ray=LineString([(loc.x,loc.y),(loc.x+f.x*100,loc.y+f.y*100)])
            approaching=ray.intersects(area.buffer(actor.bounding_box.extent.y))
            if ego_route_gap_m is not None and actor.id == self.node.ego.id:
                # The route can turn into the crossing although the current
                # straight heading ray misses it. Do not omit that bus risk.
                approaching = approaching or 0 < ego_route_gap_m <= 100
            result.append(VehicleApproach(distance,actor.get_velocity().length(),approaching))
        return result

    def record_midblock_stop_cause(self, actor, location, frame):
        if self.report.get('midblock_stop_cause'):
            return
        objects = self.node.last.get('objects')
        if objects is None:
            return
        now = self.node.get_clock().now().nanoseconds / 1e9
        def fresh(header):
            return 0 <= now - header.stamp.sec - header.stamp.nanosec / 1e9 <= .5
        if not fresh(objects.header):
            return
        nearby = []
        for obj in objects.objects:
            p = obj.kinematics.initial_pose_with_covariance.pose.position
            classification = max(obj.classification, key=lambda c: c.probability, default=None)
            if (classification and classification.label == classification.PEDESTRIAN and
                    math.hypot(p.x - location.x, p.y + location.y) < 1.):
                nearby.append(bytes(obj.object_id.uuid))
        if len(nearby) != 1:
            return
        for module in ('road_user_stop', 'obstacle_stop', 'run_out'):
            factors = self.node.latest_factors.get(module)
            if factors is None or not fresh(factors.header):
                continue
            for factor in factors.factors:
                if factor.behavior != factor.STOP:
                    continue
                if any(bytes(h.object_id.uuid) == nearby[0] and not h.is_safe
                       for h in factor.safety_factors.factors):
                    self.report['midblock_stop_cause'] = dict(
                        module=module, object_uuid=nearby[0].hex(), native_frame=frame,
                        actor_id=actor.id, ros_time=now)
                    return

    def sample(self):
        if not self.enabled:return
        self.nav_pump.check()
        snapshot=self.world.get_snapshot()
        now=snapshot.timestamp.elapsed_seconds
        if now-self.last<.05:return
        self.last=now;vehicles=list(self.world.get_actors().filter('vehicle.*'))
        for row in sorted(self.rows,key=lambda r:(r['crossing']['native_index'],self.rank(r))):
            actor=row['actor'];c=row['crossing'];cycle=row['cycle'];motion=row['motion']
            if not actor.is_alive:raise RuntimeError('Crossing walker disappeared')
            actor_state=snapshot.find(actor.id)
            if actor_state is None:raise RuntimeError('Crossing walker missing from snapshot')
            observed_transform=actor_state.get_transform()
            location=observed_transform.location;key=(c['native_index'],cycle)
            gap=cycle*self.node.length+c['route_distance_m']-self.node.progress_m
            rank=self.rank(row)
            predecessor=next((r for r in self.rows if
                r['crossing']['native_index']==c['native_index'] and self.rank(r)==rank-1),None)
            if motion.state=='staging' and 0<gap<=(115 if row['mode'] in ('before_arrival', 'group') else 80):
                approach_points=[location,*motion.approach_waypoints,
                    motion.approach_target-(row['path'][1]-row['path'][0])*(.5/motion.length)]
                for start,end in zip(approach_points,approach_points[1:]):
                    self.survey_segment(start,end)
                motion.start_approach(now)
                self.event('sidewalk_approach_started',id=actor.id,crosswalk=c['native_index'],cycle=cycle)
            if (motion.state=='ready' and not motion.active and predecessor is not None and
                    predecessor['started'] is not None and motion.approach_target.distance(row['path'][0]) > 1e-6):
                self.survey_segment(location,row['path'][0]-(row['path'][1]-row['path'][0])*(.5/motion.length))
                motion.start_curb_approach(now)
                self.event('sidewalk_queue_advance_started',id=actor.id,crosswalk=c['native_index'],cycle=cycle)
            previous=motion.state
            first=self.first.get(key)
            due=row['mode'] != 'jaywalking' and release_due(row['mode'],gap,now-first if first is not None else -math.inf,rank,
                            group_started=first is not None)
            if row['mode'] in ('approaching','group') and rank == 0:
                area=Polygon([(p[0],p[1]) for p in c['polygon']])
                due=0 < gap <= 80 and moving_approach_window(
                    footprint(self.node.ego).distance(area), self.node.ego.get_velocity().length(),
                    release_lead_s=(row['count']-1)*motion.length/(2.*row['speed'])
                    if row['mode']=='group' else 0.)
                # Crosswalk 55 covers yielding during approach. A group may also
                # start in an earlier natural gap, with the same curb clearance
                # and independent vehicle checks for each walker.
                if row['mode'] == 'group' and release_due('before_arrival', gap):
                    due = True
            jaywalking = row['mode'] == 'jaywalking'
            if jaywalking and motion.state in ('ready', 'preparing'):
                # This staged pedestrian alone takes a shorter gap. All other
                # vehicles still pass the ordinary gap check before release.
                speed=self.node.ego.get_velocity().length()
                distance=footprint(self.node.ego).distance(motion.corridor)
                due = midblock_approach_window(gap, distance, speed)
            if due and predecessor is not None:
                due = self.predecessor_has_space(predecessor, snapshot)
            release_eligible = motion.state in ('preparing','ready')
            release_approaches = None
            if release_eligible and due:
                release_vehicles = [v for v in vehicles if v.id != self.node.ego.id] if jaywalking else vehicles
                release_approaches = self.approaches(c, release_vehicles, gap)
            release_safe = safe_to_enter(release_approaches) if release_approaches is not None else None
            release = bool(release_eligible and due and release_safe)
            try:state=motion.update(now,release=release,snapshot_state=actor_state)
            except Exception as error:
                self.event('motion_failure',id=actor.id,crosswalk=c['native_index'],cycle=cycle,
                    state=motion.state,xyz=[location.x,location.y,location.z],error=str(error))
                raise
            row['state']=state
            if jaywalking and state == 'crossing':
                self.record_midblock_stop_cause(actor, location, snapshot.frame)
            if previous=='approaching' and state=='preparing':
                self.event('sidewalk_approach_finished',id=actor.id,crosswalk=c['native_index'],cycle=cycle)
            if state=='crossing' and previous!='crossing':
                row['started']=now;self.first.setdefault(key,now)
                self.event('started',id=actor.id,crosswalk=c['native_index'],cycle=cycle,route_gap_m=gap,
                    xyz=[location.x,location.y,location.z],goal=[motion.goal.x,motion.goal.y,motion.goal.z])
            if previous=='crossing' and state in ('leaving','finished'):
                self.assert_sidewalk_body(actor,observed_transform)
                self.event('finished',id=actor.id,crosswalk=c['native_index'],cycle=cycle,duration_s=now-row['started'],
                    body_vertices=[[p.x,p.y,p.z] for p in actor.bounding_box.get_world_vertices(observed_transform)],
                    departure_goal=[motion.departure_goal.x,motion.departure_goal.y,motion.departure_goal.z] if state=='leaving' else None)
            if state=='finished' and previous!='finished':
                self.assert_sidewalk_body(actor,observed_transform)
                self.event('sidewalk_exit_finished',id=actor.id,crosswalk=c['native_index'],cycle=cycle,
                    body_vertices=[[p.x,p.y,p.z] for p in actor.bounding_box.get_world_vertices(observed_transform)])
            box=footprint(actor)
            for other in vehicles+[r['actor'] for r in self.rows if r is not row]:
                if other.get_location().distance(location)>20:continue
                if box.distance(footprint(other))<.01:
                    self.report['collisions'].append(dict(frame=self.world.get_snapshot().frame,walker=actor.id,other=other.id))
                    if other.id != self.node.ego.id or not getattr(self.node.args, 'g29_manual', False):
                        raise RuntimeError('Crossing walker footprint overlap')
                    self.node.result['collision_free'] = False
            self.report['samples'].append(dict(t=now,native_frame=snapshot.frame,id=actor.id,state=state,cycle=cycle,
                xyz=[location.x,location.y,location.z],native_active=motion.active,ego_speed_mps=self.node.ego.get_velocity().length(),
                ego_clearance_m=box.distance(footprint(self.node.ego)),route_gap_m=gap,
                brake=self.node.ego.get_control().brake if row['mode']=='jaywalking' else None,
                release_eligible=release_eligible,release_due=due,release_safe=release_safe,
                release_vehicle_approaches=[dict(distance_to_crossing_m=v.distance_to_crossing_m,
                    speed_mps=v.speed_mps,approaching=v.approaching) for v in release_approaches]
                    if release_approaches is not None else None))
        for index in {r['crossing']['native_index'] for r in self.rows}:
            peers=[r for r in self.rows if r['crossing']['native_index']==index]
            first=peers[0]
            gap=first['cycle']*self.node.length+first['crossing']['route_distance_m']-self.node.progress_m
            if gap < -20 and all(r['state']=='finished' for r in peers):
                for row in peers:
                    row['path'].reverse();row['goals'].reverse();row['cycle']+=1
                    row['state']='staging';row['started']=None;self.new_motion(row)

    def assert_sidewalk_body(self,actor,observed_transform=None):
        observed_transform=observed_transform or actor.get_transform()
        if not all(self.is_sidewalk(p) for p in actor.bounding_box.get_world_vertices(observed_transform)):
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
        if 'midblock_corridor' in self.report:
            rows=[s for s in self.report['samples'] if s.get('brake') is not None and s['cycle']==0]
            crossing=[s for s in rows if s['state']=='crossing']
            if not crossing:
                raise RuntimeError('No moving-bus midblock pedestrian encounter')
            stops=[s for s in crossing if s['ego_speed_mps']<.2 and s['route_gap_m']>0 and s['brake']>.05]
            resumed=bool(stops and any(s['t']>stops[-1]['t'] and s['ego_speed_mps']>1.
                                        for s in rows))
            self.report['midblock_response']=dict(entry_kmh=crossing[0]['ego_speed_mps']*3.6,
                minimum_clearance_m=min(s['ego_clearance_m'] for s in crossing),
                stopped_before_site=bool(stops),resumed=resumed)
            if not resumed:
                raise RuntimeError('Midblock pedestrian stop and restart were not observed')
            if not self.report.get('midblock_stop_cause'):
                raise RuntimeError('No fresh Autoware stop factor identified the midblock pedestrian')
        missing=missing_crossings([row['actor'].id for row in self.rows],self.report['events'],laps)
        self.report['missing_crossings']=missing
        self.report['physical_crossings_complete']=not missing
        exits={(e['id'],e['cycle']) for e in self.report['events'] if e['event']=='sidewalk_exit_finished'}
        missing_exits=[(r['actor'].id,cycle) for r in self.rows for cycle in range(laps) if (r['actor'].id,cycle) not in exits]
        self.report['missing_sidewalk_exits']=missing_exits
        if missing_exits:self.report['physical_crossings_complete']=False
        if missing or missing_exits:
            raise RuntimeError(f'Pedestrian scenario incomplete: crossings={missing}, exits={missing_exits}')
