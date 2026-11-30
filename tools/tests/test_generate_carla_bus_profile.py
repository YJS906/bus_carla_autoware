"""Geometry changes must reach the planner, axle frame and sensor mounts together."""
import contextlib
import copy
import io
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np
import yaml

from generate_carla_bus_profile import ROOT, generate


class ProfileMeasurementTests(unittest.TestCase):
    def test_new_measured_size_propagates_to_geometry_and_sensors(self):
        # Synthetic fixture, not a proposed vehicle size or a driving proof.
        geometry = json.loads((ROOT / 'docs/validation/carla-bus-route-20261022/bus-geometry.json').read_text())
        physics = json.loads((ROOT / 'docs/validation/carla-bus-envelope-20261022/physics-asset.json').read_text())
        original = yaml.safe_load((ROOT / 'config/carla/vehicle_profiles/fusorosa/vehicle_info.param.yaml').read_text())['/**']['ros__parameters']
        original_mounts = yaml.safe_load((ROOT / 'config/carla/vehicle_profiles/fusorosa/sensors/sensor_kit_calibration.yaml').read_text())['sensor_kit_base_link']
        inverse = np.array(geometry['actor_inverse_transform'])
        scale = .7
        transformed = copy.deepcopy(geometry)
        transformed['actor_inverse_transform'] = np.eye(4).tolist()
        for wheel, old in zip(transformed['wheels'], geometry['wheels']):
            local = (inverse @ np.array([*(np.array(old['position_cm']) / 100), 1]))[:3]
            wheel['position_cm'] = (local * 100 * scale).tolist()
            wheel['radius_cm'] *= scale
        for key in ('location', 'extent'):
            transformed['bounding_box'][key] = [v * scale for v in geometry['bounding_box'][key]]
        for body in physics['bodies']:
            for prop in body['properties']:
                if prop['name'] == 'Radius':
                    prop['value'] *= scale
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            source, collision = root / 'geometry.json', root / 'physics.json'
            source.write_text(json.dumps(transformed))
            collision.write_text(json.dumps(physics))
            with contextlib.redirect_stdout(io.StringIO()):
                generate(source, collision, root / 'profile')
            result = yaml.safe_load((root / 'profile/vehicle_info.param.yaml').read_text())['/**']['ros__parameters']
            for key in ('wheel_radius', 'wheel_base', 'wheel_tread', 'front_overhang',
                        'rear_overhang', 'left_overhang', 'right_overhang', 'vehicle_height'):
                self.assertAlmostEqual(result[key], original[key] * scale, places=8, msg=key)
            mounts = yaml.safe_load((root / 'profile/sensors/sensor_kit_calibration.yaml').read_text())['sensor_kit_base_link']
            self.assertAlmostEqual(mounts['velodyne_top_base_link']['x'],
                                   original_mounts['velodyne_top_base_link']['x'] * scale)
            self.assertAlmostEqual(mounts['velodyne_top_base_link']['z'],
                                   original['vehicle_height'] * scale + .2)
            self.assertTrue((root / 'profile/profile.json').exists())

    def test_missing_wheel_collision_evidence_rejects_profile(self):
        physics = {'bodies': []}
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            source = ROOT / 'docs/validation/carla-bus-route-20261022/bus-geometry.json'
            collision = root / 'physics.json'
            collision.write_text(json.dumps(physics))
            with self.assertRaisesRegex(ValueError, 'collision spheres'):
                generate(source, collision, root / 'profile')
            self.assertFalse((root / 'profile/vehicle_info.param.yaml').exists())


if __name__ == '__main__':
    unittest.main()
