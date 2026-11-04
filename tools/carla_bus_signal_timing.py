"""Reversible fixed signal durations for an explicitly selected CARLA scenario."""
import math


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
