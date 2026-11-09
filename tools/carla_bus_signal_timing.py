"""Reversible CARLA signal scenarios; bridge remains the sole tick owner."""
import math
import threading

from carla_bus_signal_audit import crosses_segment


def route_signal_visits(lines, reference):
    lights, visits = {}, {}
    for _, actor, start, end, directions in lines:
        group_actors = actor.get_group_traffic_lights()
        key = tuple(sorted(a.id for a in group_actors))
        for a, b in zip(reference, reference[1:]):
            p, q = a['carla'], b['carla']
            dx, dy = q['x']-p['x'], q['y']-p['y']
            norm = math.hypot(dx, dy)
            if (norm < 1e-6 or b['route_distance_m'] <= a['route_distance_m'] or
                    abs(p['z']-(start[2]+end[2])/2) > 2 or
                    not any((dx*x+dy*y)/norm > .5 for x,y in directions) or
                    not crosses_segment((p['x'],p['y']), (q['x'],q['y']), start, end)):
                continue
            s = (a['route_distance_m']+b['route_distance_m'])/2
            rows = visits.setdefault(key, [])
            if not any(i==actor.id and abs(v-s)<2 for v,i in rows):
                rows.append((s, actor.id))
            lights.update({light.id:light for light in group_actors})
    if not visits:
        raise ValueError('No route signal crossings found')
    for rows in visits.values():
        rows.sort()
    return lights, visits


class RouteSignalTimingProfile:
    """Demo: green25/yellow3/red8, all competing approaches red.

    A separate observer thread follows simulation frames so ROS planning waits
    cannot prolong the red timer. Never advances the simulator clock itself.
    """
    def __init__(self, world, lines, reference, length, report, *, event):
        import carla
        self.state = carla.TrafficLightState
        self.world, self.length, self.report, self.event = world, length, report, event
        self.lights, self.visits = route_signal_visits(lines, reference)
        # CARLA 0.9.16 TrafficLight.freeze freezes ALL lights, not just its group.
        self.all_lights = list(world.get_actors().filter('traffic.traffic_light'))
        if any(light.is_frozen() for light in self.all_lights):
            raise RuntimeError('Demo cannot replace an existing frozen-signal scenario')
        self.original = {a.id:(a.get_green_time(),a.get_yellow_time(),a.get_red_time())
                         for a in self.all_lights}
        self.progress, self.error, self.active = 0., None, False
        self.stop_event = threading.Event()
        self.thread = None
        self.groups = {}
        self.expected = {a.id:self.state.Red for a in self.all_lights}
        report.update(green_s=25.,yellow_s=3.,red_s=8.,other_directions='Red',
                      time_base='CARLA simulation seconds',applied=False,restored=False,
                      native_tick_s=world.get_settings().fixed_delta_seconds,
                      visits=[dict(group=list(k),crossings=[dict(distance_m=s,actor_id=i)
                              for s,i in rows]) for k,rows in self.visits.items()],
                      original=[dict(actor_id=i,green_s=v[0],yellow_s=v[1],red_s=v[2])
                                for i,v in self.original.items()])

    def selected(self, group):
        progress = self.progress % self.length
        rows = self.visits[group]
        return next((i for s,i in rows if s+12>=progress),rows[0][1])

    def update(self, progress):
        self.progress = progress
        self.check()

    def check(self):
        if self.error:
            raise RuntimeError('Demo signal controller failed: '+self.error)

    def start(self, progress=0.):
        self.progress = progress
        self.active = True  # Cleanup owns even a partially completed startup.
        try:
            self.all_lights[0].freeze(True)
            for light in self.all_lights:
                light.set_state(self.state.Red)
            snap = self.world.wait_for_tick(5)
            now = snap.timestamp.elapsed_seconds
            for group in self.visits:
                self.groups[group] = dict(phase='Red',since=now,deadline=now+8.,
                                         selected=self.selected(group))
            self.report['applied'] = True
            self.thread = threading.Thread(target=self._run,name='bus-demo-red8',daemon=False)
            self.thread.start()
        except BaseException:
            self.restore()
            raise

    def _run(self):
        try:
            while not self.stop_event.is_set():
                snap = self.world.wait_for_tick(3)
                if self.stop_event.is_set():break
                now = snap.timestamp.elapsed_seconds
                for light in self.all_lights:
                    if not light.is_frozen() or light.get_state()!=self.expected[light.id]:
                        raise RuntimeError('Native signal changed outside demo controller')
                for group, row in self.groups.items():
                    if now+1e-6 < row['deadline']:continue
                    previous = row['phase']
                    phase = {'Red':'Green','Green':'Yellow','Yellow':'Red'}[previous]
                    if phase=='Green':row['selected']=self.selected(group)
                    light = self.lights[row['selected']]
                    light.set_state(getattr(self.state,phase))
                    self.expected[light.id]=getattr(self.state,phase)
                    duration = {'Green':25.,'Yellow':3.,'Red':8.}[phase]
                    self.event('demo_signal_phase',group=list(group),actor_id=light.id,
                               phase=phase,previous=previous,previous_duration_s=now-row['since'],
                               transition_sim_time=now,configured_duration_s=duration)
                    row.update(phase=phase,since=now,deadline=now+duration)
        except BaseException as exc:
            self.error=repr(exc);self.report['controller_error']=self.error
            for light in self.all_lights:
                try:light.set_state(self.state.Red)
                except RuntimeError:pass

    def restore(self):
        if not self.active:return
        self.stop_event.set()
        if self.thread:
            self.thread.join(timeout=5)
            if self.thread.is_alive():raise RuntimeError('Demo controller did not stop')
        # Start the ordinary controller from a consistent group state rather
        # than resuming its stale internal stage after custom state changes.
        for light in self.all_lights:light.set_state(self.state.Red)
        seen=set()
        for light in self.all_lights:
            key=tuple(sorted(a.id for a in light.get_group_traffic_lights()))
            if key not in seen:
                light.reset_group();seen.add(key)
        self.all_lights[0].freeze(False)
        self.world.wait_for_tick(5)
        if any(a.is_frozen() or
               (a.get_green_time(),a.get_yellow_time(),a.get_red_time())!=self.original[a.id]
               for a in self.all_lights):
            raise RuntimeError('Native signal restoration not verified')
        self.active=False;self.report['restored']=True


class SignalTimingProfile:
    def __init__(self, lights, green_seconds, report, *, refresh):
        if not math.isfinite(green_seconds) or green_seconds <= 0:
            raise ValueError('Expected a finite positive green duration')
        self.lights = list(lights)
        self.report = report
        self.refresh = refresh
        self.original = []
        self.changed = []
        for light in self.lights:
            values = (light.get_green_time(), light.get_yellow_time(), light.get_red_time())
            if light.is_frozen() or not all(math.isfinite(v) and v > 0 for v in values):
                raise RuntimeError('Expected running signals with positive phase durations')
            if green_seconds < values[0]:
                raise ValueError('This scenario profile must not shorten a green phase')
            self.original.append((light, values))
        if not self.original:
            raise ValueError('No mapped traffic lights selected')
        self.green_seconds = green_seconds
        report.update(green_seconds=green_seconds, applied=False, restored=False,
                      signals=[dict(id=a.id, opendrive_id=str(a.get_opendrive_id()),
                                    original_green_s=v[0], yellow_s=v[1], red_s=v[2])
                               for a,v in self.original])

    def apply(self):
        try:
            for light, values in self.original:
                # Record ownership before the RPC, including a partial failure.
                self.changed.append((light, values))
                light.set_green_time(self.green_seconds)
            self.refresh()
            for light, values in self.original:
                if (abs(light.get_green_time()-self.green_seconds) > 1e-5 or
                        light.get_yellow_time() != values[1] or
                        light.get_red_time() != values[2] or light.is_frozen()):
                    raise RuntimeError('Signal timing application was not verified')
            self.report['applied'] = True
        except BaseException:
            self.restore()
            raise

    def restore(self):
        errors = []
        self.refresh()
        restored = []
        for light, values in reversed(self.changed):
            try:
                # Never override an unrelated later change to the same signal.
                current = light.get_green_time()
                if abs(current-self.green_seconds) > 1e-5 and abs(current-values[0]) > 1e-5:
                    raise RuntimeError(f'Signal {light.id} duration changed externally')
                light.set_green_time(values[0])
                restored.append((light, values))
            except RuntimeError as exc:
                errors.append(str(exc))
        self.refresh()
        for light, values in restored:
            if abs(light.get_green_time()-values[0]) > 1e-5:
                errors.append(f'Signal {light.id} restoration not observed')
        self.report['restored'] = not errors
        self.report['restore_errors'] = errors
        if errors:
            raise RuntimeError('; '.join(errors))
        self.changed.clear()
