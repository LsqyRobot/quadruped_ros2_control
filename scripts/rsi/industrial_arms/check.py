"""Independent model agreement, limits, preemption and input regression checks."""

import tempfile
import unittest
from pathlib import Path
from xml.etree import ElementTree as ET
from zipfile import ZipFile

import numpy as np

from assets import LAB, fetch_one
from motion import Arm, HOME, N, axis_angle, curve, distance, joint_plan, relative_plan
from scene import ARMATURE, ABB_SIM_EFFORT


class AssetTests(unittest.TestCase):
    def test_reject_modified_source(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/'asset'
            path.write_bytes(b'local modification')
            with self.assertRaises(ValueError):
                fetch_one((path, '', '0'*64, True))
            self.assertEqual(path.read_bytes(), b'local modification')
            with self.assertRaises(FileNotFoundError):
                fetch_one((path.with_suffix('.missing'), '', '0'*64, True))

    def test_portable_models(self):
        for robot in HOME:
            with ZipFile(LAB / 'models' / (robot + '.zip')) as z:
                self.assertIsNone(z.testzip())
                urdf = ET.fromstring(z.read(robot+'/'+robot+'.urdf'))
                self.assertIsNone(urdf.find('ros2_control'))
                self.assertEqual(len(urdf.findall("joint[@type='revolute']")), 6)
                for mesh in urdf.iter('mesh'):
                    self.assertIn(robot+'/'+mesh.get('filename'), z.namelist())
                for scene in ('scene.xml', 'view.xml'):
                    for mesh in ET.fromstring(z.read(robot+'/'+scene)).iter('mesh'):
                        self.assertIn(robot+'/'+mesh.get('file'), z.namelist())


class ArmTests:
    def setUp(self):
        self.a = Arm(self.robot)

    def test_fk_and_jacobian(self):
        a = self.a
        rng = np.random.default_rng(1205)
        for q in rng.uniform(a.model.lower+.05, a.model.upper-.05, (128, 6)):
            fk = a.model.fk(q)
            dp, dr = distance(fk, a.plant.probe(q).tcp)
            self.assertLess(dp, .0001)
            self.assertLess(np.rad2deg(dr), .01)
            dq = rng.normal(size=6)
            moved = a.model.fk(q+1.e-7*dq)
            numerical = np.r_[moved.p-fk.p, axis_angle(moved.r @ fk.r.T)]/1.e-7
            np.testing.assert_allclose(a.model.jacobian(q) @ dq, numerical, atol=2.e-6)
        np.testing.assert_array_equal(a.plant.read().q, a.home)

    def test_mass_and_effort(self):
        a = self.a
        expected = [150.]*3+[28.]*3 if self.robot == 'ur5' else ABB_SIM_EFFORT
        np.testing.assert_allclose(a.plant.effort, expected)
        a.start(curve(a.state, a.robot))
        for _ in range(80):
            s = a.advance()
            kdl = a.model.dynamics(s.q, s.v)
            mj = a.plant.dynamics()
            np.testing.assert_allclose(mj.mass, kdl.mass+np.diag(ARMATURE), atol=2.e-6)
            np.testing.assert_allclose(mj.bias, kdl.bias, atol=2.e-6)

    def test_invalid_does_not_replace(self):
        a = self.a
        a.start(curve(a.state, self.robot))
        original = a.plan
        for goal in (a.model.upper+.1, np.zeros(4), np.full(6, np.nan), np.full(6, 1.e200)):
            with self.assertRaises(ValueError):
                a.start(joint_plan(a.state, goal))
        for goal in ([401, 0, 0, 0, 0, 0], [0, 0, 0, 0, 0, 92], [0, 0, 0, np.inf, 0, 0]):
            with self.assertRaises(ValueError):
                a.start(relative_plan(a.state, goal))
        with self.assertRaises(ValueError):
            a.mpc.solve(0., a.state.q, np.zeros((N, 12)))
        with self.assertRaises(ValueError):
            a.plant.step(a.model.velocity+1.)
        self.assertIs(a.plan, original)
        self.assertEqual(a.solves, 0)
        np.testing.assert_array_equal(a.plant.read().q, a.home)

    def test_jog_preempt_stop_home(self):
        a = self.a
        a.start(curve(a.state, self.robot))
        for _ in range(100):
            a.advance()
        self.assertGreater(np.linalg.norm(a.state.v), .04)
        a.stop()
        q = a.state.q.copy()
        for _ in range(35):
            a.advance()
        self.assertEqual(a.solves, 100)
        self.assertLess(np.max(np.abs(a.state.v)), 1.e-5)
        self.assertLess(np.max(np.abs(a.state.q-q)), .001)
        a.start(joint_plan(a.state, a.home))
        for _ in range(10):
            a.advance()
        goal = relative_plan(a.state, [5, 0, -12, 0, 3, 0])
        a.start(goal)
        while a.busy:
            a.advance()
        p, r = goal.pose(a.model, goal.end)
        self.assertLess(np.linalg.norm(p-a.state.tcp.p), .001)
        self.assertLess(np.linalg.norm(axis_angle(r @ a.state.tcp.r.T)), .005)
        a.start(joint_plan(a.state, a.home))
        while a.busy:
            a.advance()
        np.testing.assert_allclose(a.state.q, a.home, atol=1.e-4)


class Ur5(ArmTests, unittest.TestCase):
    robot = 'ur5'


class Irb120(ArmTests, unittest.TestCase):
    robot = 'irb120'


if __name__ == '__main__':
    unittest.main(verbosity=2)
