"""Integration test with the external Z01 runtimes. No network or ROS graph."""
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "motion"))
from policy import KICK, LOCKED, RISE, WALK, Policies, header, vector


class PolicyTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        profile = yaml.safe_load((root / "config/humanoid/robot_joints_sim.yaml").read_text())
        names = [j["name"] for j in profile["robot_joints"]["joints"] if j["name"] not in LOCKED]
        cls.runtime = Policies(root, names)

    def setUp(self):
        self.runtime.reset()
        self.sensor = {name: (0., 0.) for name in self.runtime.names}
        self.control = SimpleNamespace(reset=False, prepare=False, move=True, kick=True, recover=True,
                                       action="-", velocity=(0., 0., 0.), head=(.15, -.12),
                                       ball=None, destination=None, normal=None)

    def sample(self, tick, tilted=False):
        quat = [.8, 0., .6, 0.] if tilted else [1., 0., 0., 0.]
        out = self.runtime.step(tick, self.sensor, quat, [0., 0., 0.], [0., 0., 9.81], self.control)
        self.assertEqual(np.shape(out[0]), (29, 5))
        self.assertTrue(np.isfinite(out[0]).all())
        return out

    def test_feedback(self):
        p = self.runtime
        self.assertEqual(len(p.feedback(0., self.sensor, False).states), 29)
        series = p.feedback(0., self.sensor, True).states
        self.assertEqual({s.joint_name for s in series if s.joint_name not in self.sensor}, LOCKED)
        self.assertTrue(all(s.position == s.velocity == 0 for s in series if s.joint_name in LOCKED))
        self.sensor.pop("left_knee")
        with self.assertRaises(ValueError):
            p.feedback(0., self.sensor, True)

    def test_ankles(self):
        p = self.runtime
        commands = p.policies[WALK].build_prepare_commands("stand").commands
        before = np.asarray(p.motors(commands))
        p.convert(commands, from_series=False, to_series=True)
        self.assertGreater(np.max(np.abs(before[:, 0]-np.asarray(p.motors(commands))[:, 0])), .1)
        p.convert(commands, from_series=True, to_series=False)
        after = np.asarray(p.motors(commands))
        np.testing.assert_allclose(after[:, 0], before[:, 0], atol=1e-5)
        np.testing.assert_allclose(after[:, 2:4], before[:, 2:4], rtol=.01)

    def test_inference(self):
        p, c = self.runtime, self.control
        self.assertEqual([p.registry.get(k).transition_frames for k in (WALK, KICK, RISE)], [10, 1, 10])
        c.prepare = True
        self.assertIsNone(self.sample(1)[3])
        c.prepare = False
        c.reset = True
        self.assertIsNone(self.sample(2)[3])
        c.reset = False
        for tick in range(3, 20):
            values, model, _, odom, _ = self.sample(tick)
            self.assertEqual(model, WALK)
            self.assertTrue(np.isfinite(odom).all())
            self.assertEqual(values[p.names.index("head_yaw")][0], c.head[0])
        c.action = KICK
        c.kick = False
        last, model, *_ = self.sample(20)
        self.assertEqual(model, WALK)
        c.kick = True
        c.destination, c.normal = vector(3., .1, 0.), vector(1., 0., 0.)
        for tick in range(21, 31):
            c.ball = SimpleNamespace(header=header(tick/50.), x=.3, y=.1, confidence=1.)
            values, model, *_ = self.sample(tick)
            self.assertEqual(model, KICK)
            if tick == 21:
                np.testing.assert_allclose(np.asarray(values)[:, [0,2,3]], np.asarray(last)[:, [0,2,3]])
            c.action = "-"
        self.assertNotEqual(values[p.names.index("head_yaw")][0], c.head[0])
        c.action = WALK
        for tick in range(31, 41):
            self.assertEqual(self.sample(tick)[1], WALK)
            self.assertEqual(p.transition is None, tick == 40)
        c.action = "-"
        seen = []
        for tick in range(41, 100):
            _, model, recovery, odom, _ = self.sample(tick, tilted=tick<60)
            if not seen or model != seen[-1]:
                seen.append(model)
            if model == RISE:
                self.assertEqual(recovery, 3)
                self.assertIsNone(odom)
        self.assertEqual(seen, [WALK, RISE, WALK])
        self.assertIsNotNone(odom)


if __name__ == "__main__":
    root = Path(sys.argv.pop(1)).resolve()
    unittest.main()
