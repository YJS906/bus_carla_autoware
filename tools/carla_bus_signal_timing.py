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
    def __init__(self, lights, green_seconds, report, *, refresh, allow_shorter=False):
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
            if green_seconds < values[0] and not allow_shorter:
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


class GreenRequest:
    """Insert one bus phase in the native all-red interval of one junction."""

    def __init__(self, world, target, group, group_id, record):
        import carla
        self.state = carla.TrafficLightState
        self.world, self.target, self.group = world, target, group
        self.group_id = group_id
        self.record = record
        self.cancel = threading.Event()
        self.thread = threading.Thread(target=self.run, name=f'green-{group_id}')
        self.error = None
        self.status = '녹색 요청 접수'

    def now(self):
        return self.world.get_snapshot().timestamp.elapsed_seconds

    def wait(self, seconds):
        end = self.now() + seconds
        while not self.cancel.is_set() and self.now() < end:
            self.world.wait_for_tick(3)

    def close(self):
        self.cancel.set()
        self.thread.join()

    def display_phase(self, state, duration, key, active):
        # set_state changes the lamp, but CARLA keeps advancing the original
        # pole's red clock. Match the deadline read by the ROS signal bridge.
        target = self.target
        set_duration = (target.set_green_time if state == self.state.Green
                        else target.set_yellow_time)
        set_duration(target.get_elapsed_time() + duration)
        target.set_state(state)
        self.world.wait_for_tick(3)
        start = self.now()
        self.record[key] = start
        if active:
            self.wait(duration)
            return
        while not self.cancel.is_set():
            remaining = duration - (self.now() - start)
            if remaining <= 0:
                break
            # Inactive poles report zero elapsed time.
            set_duration(max(.01, remaining))
            self.wait(min(.2, remaining))

    def run(self):
        try:
            self.transition()
        except Exception as exc:
            self.error = repr(exc)
            self.record['error'] = self.error
            self.status = '신호 전환 오류'

    def transition(self):
        state, target = self.state, self.target
        group = sorted(self.group, key=lambda light: light.get_pole_index())
        original = [(a, a.get_red_time(), a.get_green_time()) for a in group]
        yellow = target.get_yellow_time()
        if target.get_state() != state.Red or self.cancel.is_set():
            self.status = '적색이 아니어서 요청 생략'
            return
        start = self.now()
        self.record['requested_s'] = start
        forced = False
        shortened = None
        try:
            # freeze() stops the whole town. Instead hold this controller at
            # its next all-red stage and let CARLA run the normal yellow.
            for a in group:
                a.set_red_time(3600.)
            self.world.wait_for_tick(3)
            if target.get_state() != state.Red:
                self.status = '기존 신호 주기 유지'
                return
            for a, _, green in original:
                if a.get_state() == state.Green:
                    shortened = (a, green)
                    a.set_green_time(.01)
                    break
            clear_since = None
            while not self.cancel.is_set():
                self.world.wait_for_tick(3)
                now = self.now()
                if now - start > 10:
                    raise RuntimeError('No confirmed all-red interval')
                if shortened and shortened[0].get_state() != state.Green:
                    shortened[0].set_green_time(shortened[1])
                    shortened = None
                if all(a.get_state() == state.Red for a in group):
                    if clear_since is None:
                        clear_since = now
                    if now >= start + 5 and now >= clear_since + 2:
                        break
                else:
                    clear_since = None
            if self.cancel.is_set():
                return
            # Only the active pole's red timer advances. If the bus is next
            # in native order, releasing that timer gives a normal 20 s green.
            active = max(range(len(group)), key=lambda i: group[i].get_elapsed_time())
            if group[active].get_elapsed_time() < 1.9:
                raise RuntimeError('Cannot identify active red phase')
            if group[(active + 1) % len(group)].id == target.id:
                self.status = '기존 주기로 녹색 전환'
                self.record['native'] = True
                return
            forced = True
            self.record['native'] = False
            running = group[active].id == target.id
            self.status = '녹색 진행 중'
            self.display_phase(state.Green, 20., 'green_s', running)
            if self.cancel.is_set():
                return
            self.status = '황색 전환'
            self.display_phase(state.Yellow, 3., 'yellow_s', running)
            target.set_state(state.Red)
            self.world.wait_for_tick(3)
            self.record['red_s'] = self.now()
            self.wait(2.)
            self.status = '기존 주기 복귀'
        finally:
            if forced:
                target.set_state(state.Red)
                target.set_yellow_time(yellow)
                target.set_green_time(next(green for a, _, green in original if a.id == target.id))
            if shortened:
                shortened[0].set_green_time(shortened[1])
            for a, red, _ in original:
                a.set_red_time(red)
            self.world.wait_for_tick(3)
            self.world.wait_for_tick(3)
            if self.record.get('native'):
                deadline = self.now() + 1.
                while target.get_state() != state.Green:
                    if self.now() > deadline:
                        raise RuntimeError('Native bus phase did not start')
                    self.world.wait_for_tick(3)
                self.record['green_s'] = self.now()
                self.status = '녹색 전환 완료'
            self.record['released_s'] = self.now()
