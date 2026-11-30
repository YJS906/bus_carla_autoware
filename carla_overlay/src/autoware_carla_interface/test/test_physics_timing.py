"""Pure numerical guard tests; no simulator or ROS dependencies."""
import importlib.util
from pathlib import Path
import unittest

source = Path(__file__).parents[1] / "src/autoware_carla_interface/modules/physics_timing.py"
spec = importlib.util.spec_from_file_location("physics_timing", source)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class PhysicsTimingTest(unittest.TestCase):
    def test_gt_keeps_20hz_on_fine_ticks_and_resumes_after_clock_reset(self):
        gate = module.GroundTruthSampling(.05)
        ticks = [i for i in range(101) if gate.due(i * .009999999776)]
        self.assertEqual(ticks, list(range(0, 101, 5)))
        self.assertTrue(gate.due(0.))
        self.assertFalse(gate.due(.01))
        with self.assertRaises(ValueError):
            module.GroundTruthSampling(.051)

    def test_default_and_convergence_candidate_cover_same_world_tick(self):
        self.assertEqual(module.rosa_substeps(0.05, 0.005), 10)
        self.assertEqual(module.rosa_substeps(0.05, 0.003125), 16)
        self.assertEqual(module.rosa_substeps(0.025, 0.003125), 8)
        self.assertEqual(module.rosa_substeps(0.025, 0.0015625), 16)
        self.assertEqual(module.rosa_substeps(0.01, 0.001), 10)
        self.assertEqual(module.rosa_substeps(0.01, 0.000625), 16)

    def test_partial_substep_rounds_up(self):
        self.assertEqual(module.rosa_substeps(0.05, 0.004), 13)

    def test_invalid_or_unsupported_timing_fails(self):
        for world, step in [(0.05, 0.01), (0.05, 0.003), (0.05, 0),
                            (0.05, -1), (0.05, float("nan")),
                            (0.05, float("inf")), (0, 0.005),
                            (-1, 0.005), (float("nan"), 0.005),
                            (float("inf"), 0.005)]:
            with self.subTest(world=world, step=step), self.assertRaises(ValueError):
                module.rosa_substeps(world, step)


if __name__ == "__main__":
    unittest.main()
